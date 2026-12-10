#!/usr/bin/env python3
"""Summarize shadow V2V JSONL logs and generate paper-friendly CSV/SVG outputs."""
import argparse
import csv
import html
import json
import math
from pathlib import Path
import statistics

from state import fixed_margin_timing


def percentile(values, fraction):
    ordered = sorted(values)
    if not ordered:
        return None
    position = (len(ordered) - 1) * fraction
    lower = math.floor(position)
    upper = math.ceil(position)
    if lower == upper:
        return ordered[lower]
    return ordered[lower] * (upper - position) + ordered[upper] * (position - lower)


def summarize(values):
    values = [value for value in values if value is not None and math.isfinite(value)]
    if not values:
        return None
    return {
        'count': len(values),
        'mean': statistics.fmean(values),
        'median': statistics.median(values),
        'p95': percentile(values, .95),
        'min': min(values),
        'max': max(values),
    }


def load_records(path):
    records = []
    with path.open(encoding='utf-8') as stream:
        for line_number, line in enumerate(stream, 1):
            if not line.strip():
                continue
            try:
                record = json.loads(line)
                state = record['state']
                record['received_at_ns']
                record['received_monotonic_ns']
                state['sequence']
                state['generated_at_ns']
            except (json.JSONDecodeError, KeyError, TypeError) as exc:
                raise ValueError(f'{path}:{line_number}: invalid receiver log row') from exc
            records.append(record)
    if not records:
        raise ValueError(f'no receiver records in {path}')
    return records


def prepare_samples(records, fixed_margin_s, clocks_synced, stale_ms,
                    sender_minus_receiver_offset_ms=0.):
    samples = []
    previous = {}
    for record in records:
        state = record['state']
        session = state['session_id']
        sequence = state['sequence']
        generated = state['generated_at_ns']
        received = record['received_at_ns']
        monotonic = record['received_monotonic_ns']
        prior = previous.get(session)
        sequence_gap = max(0, sequence - prior['sequence'] - 1) if prior else 0
        tx_interval_ms = None
        receive_gap_ms = None
        if prior and sequence > prior['sequence']:
            tx_interval_ms = (generated - prior['generated_at_ns']) / (
                (sequence - prior['sequence']) * 1_000_000)
            receive_gap_ms = (monotonic - prior['received_monotonic_ns']) / 1_000_000
        previous[session] = {
            'sequence': sequence,
            'generated_at_ns': generated,
            'received_monotonic_ns': monotonic,
        }
        baseline = record.get('fixed_margin_baseline')
        if baseline is None:
            baseline = fixed_margin_timing(state, fixed_margin_s)
        baseline = baseline or {}
        receiver_deadline = baseline.get('receiver_hypothetical_due_at_ns')
        simulated_deadline = baseline.get('simulated_deadline_at_sender_ns')
        actual_margin_ns = baseline.get('fixed_margin_ns')
        simulated_latency = state.get('simulated_latency_ns')
        receiver_state = record.get('receiver_state') or {}
        peer_pose_age_ms = (
            (received - state['pose_at_ns']) / 1_000_000 +
            sender_minus_receiver_offset_ms if clocks_synced else None)
        receiver_pose_age_ms = None
        if receiver_state.get('pose_at_ns') is not None:
            receiver_pose_age_ms = (received - receiver_state['pose_at_ns']) / 1_000_000
        distance = record.get('inter_vehicle_distance_m')
        same_map = (
            receiver_state.get('frame_id') == state.get('frame_id') == 'map')
        distance_is_fresh = (
            clocks_synced and same_map and isinstance(distance, (int, float)) and
            math.isfinite(distance) and peer_pose_age_ms is not None and
            receiver_pose_age_ms is not None and
            -50 <= peer_pose_age_ms <= stale_ms and
            -50 <= receiver_pose_age_ms <= stale_ms)
        samples.append({
            'session_id': session,
            'sequence': sequence,
            'sequence_gap': sequence_gap,
            'generated_at_ns': generated,
            'received_at_ns': received,
            'received_monotonic_ns': monotonic,
            'x_m': state.get('x'),
            'y_m': state.get('y'),
            'yaw_rad': state.get('yaw'),
            'speed_mps': state.get('speed_mps'),
            'receiver_x_m': receiver_state.get('x'),
            'receiver_y_m': receiver_state.get('y'),
            'receiver_speed_mps': receiver_state.get('speed_mps'),
            'inter_vehicle_distance_m': record.get('inter_vehicle_distance_m'),
            'peer_pose_age_ms': peer_pose_age_ms,
            'receiver_pose_age_ms': receiver_pose_age_ms,
            'fresh_inter_vehicle_distance_m': distance if distance_is_fresh else None,
            'simulated_latency_ms': (
                simulated_latency / 1_000_000 if simulated_latency is not None else None),
            'simulated_arrival_at_ns': state.get('simulated_arrival_at_ns'),
            'tx_interval_ms': tx_interval_ms,
            'receive_gap_ms': receive_gap_ms,
            'measured_message_age_ms': (
                (received - generated) / 1_000_000 +
                sender_minus_receiver_offset_ms if clocks_synced else None),
            'message_to_due_ms': (
                ((received - generated) / 1_000_000 +
                 sender_minus_receiver_offset_ms +
                 actual_margin_ns / 1_000_000)
                if clocks_synced and type(actual_margin_ns) is int else None),
            'pose_measurement_to_due_ms': (
                ((received - state['pose_at_ns']) / 1_000_000 +
                 sender_minus_receiver_offset_ms +
                 actual_margin_ns / 1_000_000)
                if clocks_synced and type(actual_margin_ns) is int else None),
            'receiver_wait_to_due_ms': (
                (receiver_deadline - record['received_at_ns']) / 1_000_000
                if type(receiver_deadline) is int else None),
            'simulated_message_to_deadline_ms': (
                (simulated_deadline - generated) / 1_000_000
                if type(simulated_deadline) is int else
                baseline['message_to_due_ns'] / 1_000_000 if baseline else None),
            'simulated_pose_to_deadline_ms': (
                (simulated_deadline - state['pose_at_ns']) / 1_000_000
                if type(simulated_deadline) is int else
                baseline['pose_measurement_to_due_ns'] / 1_000_000 if baseline else None),
        })
    return samples


def shadow_would_enter_metrics(events, fixed_margin_s):
    expected_margin_ns = round(fixed_margin_s * 1_000_000_000)
    rows = []
    for event in events:
        if event['event'] != 'shadow_would_enter':
            continue
        if event['fixed_margin_ns'] != expected_margin_ns:
            raise ValueError(
                f"trial {event['trial_id']}: logged fixed margin differs from --fixed-margin-s")
        mark_ns = event['entrance_passed_monotonic_ns']
        received_ns = event['receiver_log_received_monotonic_ns']
        virtual_received_ns = event['virtual_received_monotonic_ns']
        due_ns = event['would_enter_monotonic_ns']
        recorded_ns = event['recorded_monotonic_ns']
        mark_uncertainty_ms = event['entrance_mark_uncertainty_ms']
        mark_to_due_ms = (due_ns - mark_ns) / 1_000_000
        rows.append({
            'trial_id': event['trial_id'],
            'session_id': event['session_id'],
            'sequence': event['sequence'],
            'entrance_passed_at_ns': event['entrance_passed_at_ns'],
            'first_message_received_at_ns': event['receiver_log_received_at_ns'],
            'virtual_received_at_ns': event['virtual_received_at_ns'],
            'would_enter_at_ns': event['would_enter_at_ns'],
            'shadow_notice_at_ns': event['recorded_at_ns'],
            'simulated_latency_ms': event['simulated_latency_ns'] / 1_000_000,
            'pass_to_first_message_ms': (received_ns - mark_ns) / 1_000_000,
            'pass_to_virtual_receive_ms': (virtual_received_ns - mark_ns) / 1_000_000,
            'pass_to_would_enter_ms': mark_to_due_ms,
            'pass_to_would_enter_low_ms': mark_to_due_ms - mark_uncertainty_ms,
            'pass_to_would_enter_high_ms': mark_to_due_ms + mark_uncertainty_ms,
            'virtual_latency_ms': (virtual_received_ns - received_ns) / 1_000_000,
            'notice_lateness_ms': (recorded_ns - due_ns) / 1_000_000,
            'fixed_margin_ms': event['fixed_margin_ns'] / 1_000_000,
            'observer_mark_uncertainty_ms': mark_uncertainty_ms,
            'note': event.get('note', ''),
        })
    rows.sort(key=lambda row: row['entrance_passed_at_ns'])
    stats = {
        'pass_count': len(rows),
        'pass_to_first_message_ms': summarize(
            [row['pass_to_first_message_ms'] for row in rows]),
        'simulated_latency_ms': summarize([row['simulated_latency_ms'] for row in rows]),
        'pass_to_virtual_receive_ms': summarize(
            [row['pass_to_virtual_receive_ms'] for row in rows]),
        'pass_to_would_enter_ms': summarize(
            [row['pass_to_would_enter_ms'] for row in rows]),
        'notice_lateness_ms': summarize([row['notice_lateness_ms'] for row in rows]),
        'latency_note': (
            'The message is delivered over the network normally. The shadow marker '
            'uses simulated_latency_ms as a virtual receive delay, then adds the fixed '
            'margin. SHADOW WOULD ENTER is a console/log advisory, not a vehicle command.'
        ),
    }
    return stats, rows


def ground_truth_metrics(events, clocks_synced, fixed_margin_s,
                         sender_minus_receiver_offset_ms=0.,
                         clock_uncertainty_ms=None):
    trials = {}
    for event in events:
        if event['event'] == 'shadow_would_enter':
            continue
        trial_id = event['trial_id']
        trial = trials.setdefault(trial_id, {'trial_id': trial_id, 'events': []})
        trial['events'].append(event)

    rows = []
    for trial_id, trial in sorted(trials.items()):
        by_name = {}
        for event in trial['events']:
            by_name.setdefault(event['event'], []).append(event)
        for event_name in ('safe_to_enter', 'clear_trigger_received',
                           'entry_started', 'entry_complete', 'trial_end',
                           'shadow_would_enter'):
            if len(by_name.get(event_name, [])) > 1:
                raise ValueError(
                    f'trial {trial_id}: duplicate {event_name}; use one trial ID per pass')
        safe = by_name.get('safe_to_enter', [None])[0]
        trigger = by_name.get('clear_trigger_received', [None])[0]
        start = by_name.get('entry_started', [None])[0]
        complete = by_name.get('entry_complete', [None])[0]
        safe_ns = safe.get('recorded_at_ns') if safe else None
        trigger_ns = trigger.get('recorded_at_ns') if trigger else None
        receiver_due_ns = trigger.get('receiver_hypothetical_due_at_ns') if trigger else None
        simulated_due_ns = trigger.get('simulated_deadline_at_sender_ns') if trigger else None
        if (trigger is not None and type(trigger.get('fixed_margin_ns')) is int and
                trigger['fixed_margin_ns'] != round(fixed_margin_s * 1_000_000_000)):
            raise ValueError(
                f"trial {trial_id}: logged fixed margin differs from --fixed-margin-s")
        due_safe_ms = None
        due_safe_uncertainty_ms = None
        if safe_ns is not None and receiver_due_ns is not None:
            due_safe_ms = (receiver_due_ns - safe_ns) / 1_000_000
            due_safe_uncertainty_ms = safe.get('timing_uncertainty_ms', 0.)
        simulated_due_safe_ms = None
        simulated_due_uncertainty_ms = None
        if safe_ns is not None and simulated_due_ns is not None and clocks_synced:
            simulated_due_receiver_ns = (
                simulated_due_ns - round(sender_minus_receiver_offset_ms * 1_000_000))
            simulated_due_safe_ms = (simulated_due_receiver_ns - safe_ns) / 1_000_000
            if clock_uncertainty_ms is not None:
                simulated_due_uncertainty_ms = (
                    safe.get('timing_uncertainty_ms', 0.) + clock_uncertainty_ms)

        def seconds_between(later, earlier):
            if later is None or earlier is None:
                return None
            delta = later['recorded_monotonic_ns'] - earlier['recorded_monotonic_ns']
            return delta / 1_000_000_000 if delta >= 0 else None

        def pair_uncertainty_s(first, second):
            if first is None or second is None:
                return None
            return (first.get('timing_uncertainty_ms', 0.) +
                    second.get('timing_uncertainty_ms', 0.)) / 1000

        entry_start_after_safe_s = seconds_between(start, safe)
        entry_duration_s = seconds_between(complete, start)
        entry_complete_after_safe_s = seconds_between(complete, safe)
        safe_to_start_uncertainty = pair_uncertainty_s(safe, start)
        entry_duration_uncertainty = pair_uncertainty_s(start, complete)
        safe_to_complete_uncertainty = pair_uncertainty_s(safe, complete)
        due_to_entry_start_s = None
        if start is not None and receiver_due_ns is not None:
            due_to_entry_start_s = (
                start['recorded_at_ns'] - receiver_due_ns) / 1_000_000_000
        due_after_trigger_s = None
        due_trigger_uncertainty_s = None
        due_entry_uncertainty_s = None
        if receiver_due_ns is not None and trigger is not None:
            due_after_trigger_s = (
                receiver_due_ns - trigger['receiver_log_received_at_ns']) / 1_000_000_000
            due_trigger_uncertainty_s = 0.
        if receiver_due_ns is not None and start is not None:
            due_entry_uncertainty_s = (
                start.get('timing_uncertainty_ms', 0.) / 1000)
        if simulated_due_ns is not None and start is not None and clocks_synced:
            simulated_due_receiver_ns = (
                simulated_due_ns - round(sender_minus_receiver_offset_ms * 1_000_000))
            simulated_due_to_entry_start_s = (
                start['recorded_at_ns'] - simulated_due_receiver_ns) / 1_000_000_000
            if clock_uncertainty_ms is not None:
                simulated_due_entry_uncertainty_s = (
                    start.get('timing_uncertainty_ms', 0.) +
                    clock_uncertainty_ms) / 1000
            else:
                simulated_due_entry_uncertainty_s = None
        else:
            simulated_due_to_entry_start_s = None
            simulated_due_entry_uncertainty_s = None

        rows.append({
            'trial_id': trial_id,
            'safe_to_enter_recorded': safe is not None,
            'clear_trigger_recorded': trigger is not None,
            'entry_started_recorded': start is not None,
            'entry_complete_recorded': complete is not None,
            'conflicts_observed': len(by_name.get('conflict_observed', [])),
            'near_misses_observed': len(by_name.get('near_miss_observed', [])),
            'safe_to_enter_at_ns': safe_ns,
            'clear_trigger_at_ns': trigger_ns,
            'trigger_session_id': trigger.get('session_id') if trigger else None,
            'trigger_sequence': trigger.get('sequence') if trigger else None,
            'receiver_hypothetical_due_at_ns': receiver_due_ns,
            'simulated_deadline_at_sender_ns': simulated_due_ns,
            'hypothetical_due_after_trigger_s': due_after_trigger_s,
            'hypothetical_due_minus_safe_ms': due_safe_ms,
            'hypothetical_due_minus_safe_low_ms': (
                due_safe_ms - due_safe_uncertainty_ms
                if due_safe_ms is not None and due_safe_uncertainty_ms is not None else None),
            'hypothetical_due_minus_safe_high_ms': (
                due_safe_ms + due_safe_uncertainty_ms
                if due_safe_ms is not None and due_safe_uncertainty_ms is not None else None),
            'simulated_deadline_minus_safe_ms': simulated_due_safe_ms,
            'simulated_deadline_minus_safe_low_ms': (
                simulated_due_safe_ms - simulated_due_uncertainty_ms
                if simulated_due_safe_ms is not None and simulated_due_uncertainty_ms is not None else None),
            'simulated_deadline_minus_safe_high_ms': (
                simulated_due_safe_ms + simulated_due_uncertainty_ms
                if simulated_due_safe_ms is not None and simulated_due_uncertainty_ms is not None else None),
            'entry_start_after_safe_s': entry_start_after_safe_s,
            'entry_start_after_safe_low_s': (
                entry_start_after_safe_s - safe_to_start_uncertainty
                if entry_start_after_safe_s is not None and safe_to_start_uncertainty is not None else None),
            'entry_start_after_safe_high_s': (
                entry_start_after_safe_s + safe_to_start_uncertainty
                if entry_start_after_safe_s is not None and safe_to_start_uncertainty is not None else None),
            'entry_duration_s': entry_duration_s,
            'entry_duration_low_s': (
                max(0., entry_duration_s - entry_duration_uncertainty)
                if entry_duration_s is not None and entry_duration_uncertainty is not None else None),
            'entry_duration_high_s': (
                entry_duration_s + entry_duration_uncertainty
                if entry_duration_s is not None and entry_duration_uncertainty is not None else None),
            'entry_complete_after_safe_s': entry_complete_after_safe_s,
            'entry_complete_after_safe_low_s': (
                entry_complete_after_safe_s - safe_to_complete_uncertainty
                if entry_complete_after_safe_s is not None and safe_to_complete_uncertainty is not None else None),
            'entry_complete_after_safe_high_s': (
                entry_complete_after_safe_s + safe_to_complete_uncertainty
                if entry_complete_after_safe_s is not None and safe_to_complete_uncertainty is not None else None),
            'entry_start_after_hypothetical_due_s': due_to_entry_start_s,
            'entry_start_after_hypothetical_due_low_s': (
                due_to_entry_start_s - due_entry_uncertainty_s
                if due_to_entry_start_s is not None and due_entry_uncertainty_s is not None else None),
            'entry_start_after_hypothetical_due_high_s': (
                due_to_entry_start_s + due_entry_uncertainty_s
                if due_to_entry_start_s is not None and due_entry_uncertainty_s is not None else None),
            'entry_start_after_simulated_deadline_s': simulated_due_to_entry_start_s,
            'entry_start_after_simulated_deadline_low_s': (
                simulated_due_to_entry_start_s - simulated_due_entry_uncertainty_s
                if simulated_due_to_entry_start_s is not None and simulated_due_entry_uncertainty_s is not None else None),
            'entry_start_after_simulated_deadline_high_s': (
                simulated_due_to_entry_start_s + simulated_due_entry_uncertainty_s
                if simulated_due_to_entry_start_s is not None and simulated_due_entry_uncertainty_s is not None else None),
            'hypothetical_due_after_trigger_low_s': (
                due_after_trigger_s - due_trigger_uncertainty_s
                if due_after_trigger_s is not None and due_trigger_uncertainty_s is not None else None),
            'hypothetical_due_after_trigger_high_s': (
                due_after_trigger_s + due_trigger_uncertainty_s
                if due_after_trigger_s is not None and due_trigger_uncertainty_s is not None else None),
            'timing_uncertainty_ms': safe.get('timing_uncertainty_ms') if safe else None,
            'notes': ' | '.join(
                f"{e['event']}: {e.get('note', '')}".strip()
                for e in trial['events'] if e.get('note')),
        })

    classifiable = [r for r in rows if r['hypothetical_due_minus_safe_low_ms'] is not None]
    simulated_classifiable = [
        r for r in rows if r['simulated_deadline_minus_safe_low_ms'] is not None]
    stats = {
        'trial_count': len(rows),
        'safe_to_enter_count': sum(r['safe_to_enter_recorded'] for r in rows),
        'clear_trigger_count': sum(r['clear_trigger_recorded'] for r in rows),
        'entry_started_count': sum(r['entry_started_recorded'] for r in rows),
        'entry_complete_count': sum(r['entry_complete_recorded'] for r in rows),
        'conflicts_observed': sum(r['conflicts_observed'] for r in rows),
        'near_misses_observed': sum(r['near_misses_observed'] for r in rows),
        'deadline_certainly_after_safe_count': sum(
            r['hypothetical_due_minus_safe_low_ms'] > 0 for r in classifiable),
        'deadline_certainly_before_safe_count': sum(
            r['hypothetical_due_minus_safe_high_ms'] < 0 for r in classifiable),
        'deadline_uncertainty_overlaps_safe_time_count': sum(
            r['hypothetical_due_minus_safe_low_ms'] <= 0 <=
            r['hypothetical_due_minus_safe_high_ms'] for r in classifiable),
        'simulated_deadline_certainly_after_safe_count': sum(
            r['simulated_deadline_minus_safe_low_ms'] > 0 for r in simulated_classifiable),
        'simulated_deadline_certainly_before_safe_count': sum(
            r['simulated_deadline_minus_safe_high_ms'] < 0 for r in simulated_classifiable),
        'simulated_deadline_uncertainty_overlaps_safe_time_count': sum(
            r['simulated_deadline_minus_safe_low_ms'] <= 0 <=
            r['simulated_deadline_minus_safe_high_ms'] for r in simulated_classifiable),
        'hypothetical_due_minus_safe_ms': summarize(
            [r['hypothetical_due_minus_safe_ms'] for r in rows]),
        'simulated_deadline_minus_safe_ms': summarize(
            [r['simulated_deadline_minus_safe_ms'] for r in rows]),
        'entry_start_after_safe_s': summarize(
            [r['entry_start_after_safe_s'] for r in rows]),
        'entry_start_after_safe_low_s': summarize(
            [r['entry_start_after_safe_low_s'] for r in rows]),
        'entry_start_after_safe_high_s': summarize(
            [r['entry_start_after_safe_high_s'] for r in rows]),
        'entry_duration_s': summarize([r['entry_duration_s'] for r in rows]),
        'entry_duration_low_s': summarize([r['entry_duration_low_s'] for r in rows]),
        'entry_duration_high_s': summarize([r['entry_duration_high_s'] for r in rows]),
        'entry_complete_after_safe_s': summarize(
            [r['entry_complete_after_safe_s'] for r in rows]),
        'entry_complete_after_safe_low_s': summarize(
            [r['entry_complete_after_safe_low_s'] for r in rows]),
        'entry_complete_after_safe_high_s': summarize(
            [r['entry_complete_after_safe_high_s'] for r in rows]),
        'entry_start_after_hypothetical_due_s': summarize(
            [r['entry_start_after_hypothetical_due_s'] for r in rows]),
        'entry_start_after_hypothetical_due_low_s': summarize(
            [r['entry_start_after_hypothetical_due_low_s'] for r in rows]),
        'entry_start_after_hypothetical_due_high_s': summarize(
            [r['entry_start_after_hypothetical_due_high_s'] for r in rows]),
        'hypothetical_due_after_trigger_s': summarize(
            [r['hypothetical_due_after_trigger_s'] for r in rows]),
        'timing_note': (
            'Receiver deadline is actual logged receipt time plus the configured fixed '
            'margin, but remains a hypothetical advisory deadline. Simulated deadline '
            'uses sender generation time plus sampled latency metadata plus the margin; '
            'the metadata does not delay network delivery. Positive deadline-minus-safe '
            'means after the independent safe-to-enter mark; negative means before it. '
            'Entry timing and conflict counts are observer-marked.'
        ),
    }
    return stats, rows


def load_ground_truth(path):
    events = []
    with path.open(encoding='utf-8') as stream:
        for line_number, line in enumerate(stream, 1):
            if not line.strip():
                continue
            try:
                event = json.loads(line)
                if (not isinstance(event, dict) or event.get('schema_version') != 1 or
                        not event.get('trial_id') or
                        event.get('event') not in {
                            'safe_to_enter', 'clear_trigger_received', 'entry_started',
                            'entry_complete', 'conflict_observed', 'near_miss_observed',
                            'trial_end', 'approach_sample', 'shadow_would_enter'}):
                    raise ValueError('unsupported event')
                if type(event.get('recorded_at_ns')) is not int:
                    raise ValueError('missing timestamp')
                if type(event.get('recorded_monotonic_ns')) is not int:
                    raise ValueError('missing monotonic timestamp')
                uncertainty = event.get('timing_uncertainty_ms')
                if (uncertainty is not None and
                        (not isinstance(uncertainty, (int, float)) or
                         not math.isfinite(uncertainty) or uncertainty < 0)):
                    raise ValueError('invalid timing uncertainty')
                if event['event'] == 'clear_trigger_received':
                    if any(type(event.get(key)) is not int for key in (
                            'sequence', 'receiver_hypothetical_due_at_ns',
                            'simulated_deadline_at_sender_ns', 'fixed_margin_ns',
                            'receiver_log_received_at_ns')):
                        raise ValueError('missing trigger-message timing')
                    if (event['receiver_hypothetical_due_at_ns'] -
                            event['receiver_log_received_at_ns'] != event['fixed_margin_ns']):
                        raise ValueError('receiver deadline does not match fixed margin')
                if event['event'] == 'shadow_would_enter':
                    if any(type(event.get(key)) is not int for key in (
                            'entrance_passed_at_ns', 'entrance_passed_monotonic_ns',
                            'sequence', 'simulated_latency_ns',
                            'receiver_log_received_at_ns',
                            'receiver_log_received_monotonic_ns',
                            'actual_receiver_hypothetical_due_at_ns',
                            'virtual_received_at_ns', 'virtual_received_monotonic_ns',
                            'would_enter_at_ns',
                            'would_enter_monotonic_ns', 'simulated_deadline_at_sender_ns',
                            'fixed_margin_ns')):
                        raise ValueError('missing shadow-entry timing fields')
                    if not isinstance(event.get('session_id'), str):
                        raise ValueError('missing shadow-entry session ID')
                    mark_uncertainty = event.get('entrance_mark_uncertainty_ms')
                    if (not isinstance(mark_uncertainty, (int, float)) or
                            not math.isfinite(mark_uncertainty) or mark_uncertainty < 0):
                        raise ValueError('invalid entrance-mark uncertainty')
                    if (event['receiver_log_received_monotonic_ns'] <
                            event['entrance_passed_monotonic_ns']):
                        raise ValueError('selected message predates the entrance-pass mark')
                    if (event['virtual_received_at_ns'] -
                            event['receiver_log_received_at_ns'] !=
                            event['simulated_latency_ns'] or
                            event['virtual_received_monotonic_ns'] -
                            event['receiver_log_received_monotonic_ns'] !=
                            event['simulated_latency_ns'] or
                            event['actual_receiver_hypothetical_due_at_ns'] -
                            event['receiver_log_received_at_ns'] !=
                            event['fixed_margin_ns'] or
                            event['would_enter_at_ns'] -
                            event['virtual_received_at_ns'] != event['fixed_margin_ns'] or
                            event['would_enter_monotonic_ns'] -
                            event['virtual_received_monotonic_ns'] !=
                            event['fixed_margin_ns']):
                        raise ValueError('shadow-entry virtual timing fields are inconsistent')
                    if (event['recorded_monotonic_ns'] <
                            event['would_enter_monotonic_ns']):
                        raise ValueError('shadow notice was recorded before its deadline')
                events.append(event)
            except (json.JSONDecodeError, TypeError, ValueError) as exc:
                raise ValueError(f'{path}:{line_number}: invalid ground-truth event') from exc
    return events


def write_csv(path, samples):
    columns = list(samples[0])
    with path.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        writer.writerows(samples)


def write_line_svg(path, title, y_label, samples, series,
                   x_axis_label='Received sample index'):
    width, height = 1000, 480
    left, right, top, bottom = 82, 25, 55, 62
    plot_width, plot_height = width - left - right, height - top - bottom
    values = [sample[key] for sample in samples for key, _ in series
              if sample[key] is not None and math.isfinite(sample[key])]
    if not values:
        svg = [
            f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
            '<rect width="100%" height="100%" fill="white"/>',
            f'<text x="{width/2}" y="28" text-anchor="middle" font-size="19">{html.escape(title)}</text>',
            f'<text x="{width/2}" y="{height/2}" text-anchor="middle" font-size="15">No eligible samples</text>',
            '</svg>',
        ]
        path.write_text('\n'.join(svg), encoding='utf-8')
        return True
    low, high = min(values), max(values)
    if low == high:
        pad = max(abs(low) * .05, 1.0)
        low, high = low - pad, high + pad
    colors = ['#1769aa', '#d1495b', '#2a9d8f']
    lines = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="white"/>',
        f'<text x="{width/2}" y="28" text-anchor="middle" font-size="19">{html.escape(title)}</text>',
        f'<text x="20" y="{height/2}" transform="rotate(-90 20 {height/2})" text-anchor="middle" font-size="13">{html.escape(y_label)}</text>',
        f'<path d="M {left} {top} V {height-bottom} H {width-right}" fill="none" stroke="#333"/>',
    ]
    for tick in range(5):
        value = low + (high - low) * tick / 4
        y = top + plot_height * (1 - tick / 4)
        lines.append(f'<path d="M {left} {y:.1f} H {width-right}" stroke="#ddd"/>')
        lines.append(f'<text x="{left-8}" y="{y+4:.1f}" text-anchor="end" font-size="11">{value:.1f}</text>')
    for series_index, (key, label) in enumerate(series):
        points = [(index, sample[key]) for index, sample in enumerate(samples)
                  if sample[key] is not None and math.isfinite(sample[key])]
        if not points:
            continue
        coordinates = []
        for index, value in points:
            x = left + plot_width * index / max(len(samples) - 1, 1)
            y = top + plot_height * (high - value) / (high - low)
            coordinates.append(f'{x:.1f},{y:.1f}')
        color = colors[series_index % len(colors)]
        lines.append(f'<polyline points="{" ".join(coordinates)}" fill="none" stroke="{color}" stroke-width="1.7"/>')
        legend_x = left + series_index * 220
        lines.append(f'<path d="M {legend_x} 43 h 22" stroke="{color}" stroke-width="2"/>')
        lines.append(f'<text x="{legend_x+28}" y="47" font-size="12">{html.escape(label)}</text>')
    lines.append(f'<text x="{left + plot_width/2}" y="{height-18}" text-anchor="middle" font-size="13">{html.escape(x_axis_label)}</text>')
    lines.append('</svg>')
    path.write_text('\n'.join(lines), encoding='utf-8')
    return True


def write_trajectory_svg(path, samples):
    points = [(sample['x_m'], sample['y_m']) for sample in samples
              if sample['x_m'] is not None and sample['y_m'] is not None]
    if not points:
        return False
    width, height = 700, 700
    padding = 55
    min_x, max_x = min(x for x, _ in points), max(x for x, _ in points)
    min_y, max_y = min(y for _, y in points), max(y for _, y in points)
    span_x, span_y = max(max_x - min_x, 1e-6), max(max_y - min_y, 1e-6)
    scale = min((width - 2*padding) / span_x, (height - 2*padding) / span_y)
    offset_x = (width - span_x * scale) / 2
    offset_y = (height - span_y * scale) / 2
    coords = [(offset_x + (x-min_x)*scale, height-offset_y-(y-min_y)*scale) for x, y in points]
    polyline = ' '.join(f'{x:.1f},{y:.1f}' for x, y in coords)
    svg = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="white"/>',
        f'<text x="{width/2}" y="28" text-anchor="middle" font-size="19">Transmitted map-frame trajectory</text>',
        f'<polyline points="{polyline}" fill="none" stroke="#1769aa" stroke-width="2"/>',
        f'<circle cx="{coords[0][0]:.1f}" cy="{coords[0][1]:.1f}" r="5" fill="#2a9d8f"/>',
        f'<circle cx="{coords[-1][0]:.1f}" cy="{coords[-1][1]:.1f}" r="5" fill="#d1495b"/>',
        '<text x="15" y="20" font-size="12">Start: green; end: red. Equal map-axis scale.</text>',
        '</svg>',
    ]
    path.write_text('\n'.join(svg), encoding='utf-8')
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log', type=Path, help='receiver JSONL log')
    parser.add_argument('--ground-truth-log', type=Path,
                        help='observer-marked safe/entry/conflict events JSONL')
    parser.add_argument('--output-dir', type=Path, default=Path('v2v_report'))
    parser.add_argument('--fixed-margin-s', type=float, default=0.3)
    parser.add_argument('--stale-ms', type=float, default=500.,
                        help='maximum position age for a separation sample')
    parser.add_argument('--clocks-synced', action='store_true',
                        help='compute cross-robot ages/deadline comparisons only after clock verification')
    parser.add_argument('--sender-minus-receiver-offset-ms', type=float,
                        help='measured sender clock minus receiver clock; required with --clocks-synced')
    parser.add_argument('--clock-uncertainty-ms', type=float,
                        help='relative clock-offset uncertainty bound for deadline comparison')
    args = parser.parse_args()
    if not math.isfinite(args.fixed_margin_s) or args.fixed_margin_s < 0:
        parser.error('fixed margin must be finite and nonnegative')
    if not math.isfinite(args.stale_ms) or args.stale_ms <= 0:
        parser.error('--stale-ms must be finite and positive')
    if (args.clock_uncertainty_ms is not None and
            (not math.isfinite(args.clock_uncertainty_ms) or args.clock_uncertainty_ms < 0)):
        parser.error('--clock-uncertainty-ms must be finite and nonnegative')
    if args.clock_uncertainty_ms is not None and not args.clocks_synced:
        parser.error('--clock-uncertainty-ms requires --clocks-synced')
    if args.clocks_synced and args.sender_minus_receiver_offset_ms is None:
        parser.error('--clocks-synced requires --sender-minus-receiver-offset-ms')
    if (args.sender_minus_receiver_offset_ms is not None and
            not math.isfinite(args.sender_minus_receiver_offset_ms)):
        parser.error('--sender-minus-receiver-offset-ms must be finite')
    records = load_records(args.log)
    sender_offset_ms = args.sender_minus_receiver_offset_ms or 0.
    samples = prepare_samples(records, args.fixed_margin_s, args.clocks_synced,
                              args.stale_ms, sender_offset_ms)
    args.output_dir.mkdir(parents=True, exist_ok=True)
    write_csv(args.output_dir / 'samples.csv', samples)
    metrics = ('simulated_latency_ms', 'tx_interval_ms', 'receive_gap_ms',
               'message_to_due_ms', 'pose_measurement_to_due_ms',
               'receiver_wait_to_due_ms', 'simulated_message_to_deadline_ms',
               'simulated_pose_to_deadline_ms', 'fresh_inter_vehicle_distance_m')
    if args.clocks_synced:
        metrics += ('measured_message_age_ms',)
    summary = {
        'input': str(args.log),
        'sample_count': len(samples),
        'session_count': len({sample['session_id'] for sample in samples}),
        'sequence_gaps_total': sum(sample['sequence_gap'] for sample in samples),
        'fixed_margin_s': args.fixed_margin_s,
        'clock_sync_assumed': args.clocks_synced,
        'sender_minus_receiver_offset_ms': sender_offset_ms if args.clocks_synced else None,
        'clock_uncertainty_ms': args.clock_uncertainty_ms,
        'statistics': {key: summarize([sample[key] for sample in samples]) for key in metrics},
    }
    shadow_entry_rows = []
    if args.ground_truth_log:
        events = load_ground_truth(args.ground_truth_log)
        ground_truth, trial_rows = ground_truth_metrics(
            events, args.clocks_synced, args.fixed_margin_s,
            sender_offset_ms, args.clock_uncertainty_ms)
        shadow_entry_stats, shadow_entry_rows = shadow_would_enter_metrics(
            events, args.fixed_margin_s)
        summary['ground_truth'] = ground_truth
        summary['shadow_would_enter'] = shadow_entry_stats
        summary['ground_truth_log'] = str(args.ground_truth_log)
        summary['clock_uncertainty_ms'] = args.clock_uncertainty_ms
        with (args.output_dir / 'ground_truth_trials.csv').open(
                'w', newline='', encoding='utf-8') as stream:
            columns = list(trial_rows[0]) if trial_rows else ['trial_id']
            writer = csv.DictWriter(stream, fieldnames=columns)
            writer.writeheader()
            writer.writerows(trial_rows)
        with (args.output_dir / 'ground_truth_events.csv').open(
                'w', newline='', encoding='utf-8') as stream:
            columns = list(dict.fromkeys(
                key for event in events for key in event)) if events else ['trial_id', 'event']
            writer = csv.DictWriter(stream, fieldnames=columns, extrasaction='ignore')
            writer.writeheader()
            writer.writerows(events)
        if shadow_entry_rows:
            write_csv(args.output_dir / 'shadow_would_enter.csv', shadow_entry_rows)
    (args.output_dir / 'summary.json').write_text(
        json.dumps(summary, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    charts = {
        'simulated_latency.svg': write_line_svg(
            args.output_dir / 'simulated_latency.svg', 'Synthetic latency by received message',
            'Latency (ms)', samples, [('simulated_latency_ms', 'Simulated latency')]),
        'fixed_margin.svg': write_line_svg(
            args.output_dir / 'fixed_margin.svg', 'Fixed wait after actual message receipt',
            'Time (ms)', samples, [
                ('receiver_wait_to_due_ms', 'Receiver receipt -> due'),
                ('message_to_due_ms', 'Message generated -> due (clock-corrected)'),
                ('pose_measurement_to_due_ms', 'Peer pose measured -> due (clock-corrected)'),
                ('simulated_message_to_deadline_ms', 'Simulated arrival -> modeled deadline'),
            ]),
        'trajectory.svg': write_trajectory_svg(args.output_dir / 'trajectory.svg', samples),
        'inter_vehicle_distance.svg': write_line_svg(
            args.output_dir / 'inter_vehicle_distance.svg',
            'Fresh, time-checked map-frame separation estimate',
            'Distance (m)', samples,
            [('fresh_inter_vehicle_distance_m', 'Euclidean separation estimate')]),
    }
    if args.ground_truth_log:
        charts['ground_truth_timing.svg'] = write_line_svg(
            args.output_dir / 'ground_truth_timing.svg',
            'Fixed-margin deadlines vs independent safe-to-enter mark',
            'Deadline minus safe-to-enter (ms)', trial_rows,
            [('hypothetical_due_minus_safe_ms', 'Receiver receipt + fixed wait'),
             ('simulated_deadline_minus_safe_ms', 'Simulated arrival + fixed wait')])
    if shadow_entry_rows:
        charts['shadow_would_enter.svg'] = write_line_svg(
            args.output_dir / 'shadow_would_enter.svg',
            'Shadow would-enter time after each marked entrance pass',
            'Time after observer pass mark (ms)', shadow_entry_rows,
            [('pass_to_first_message_ms', 'Pass mark -> first received message'),
             ('pass_to_virtual_receive_ms', 'Pass mark -> virtual receive'),
             ('pass_to_would_enter_ms', 'Pass mark -> WOULD ENTER')],
            x_axis_label='Marked lap pass index')
    print(f"Analyzed {len(samples)} messages; outputs: {args.output_dir}")
    print('Charts: ' + ', '.join(name for name, created in charts.items() if created))


if __name__ == '__main__':
    main()
