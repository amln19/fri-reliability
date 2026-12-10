#!/usr/bin/env python3
"""Append observer-marked experiment events; never interacts with robot control."""
import argparse
import json
import math
from pathlib import Path
import time


EVENTS = (
    'approach_sample',
    'entrance_passed',
    'safe_to_enter',
    'clear_trigger_received',
    'entry_started',
    'entry_complete',
    'conflict_observed',
    'near_miss_observed',
    'trial_end',
)


def is_valid_receiver_record(row, require_monotonic=False):
    try:
        state = row['state']
        baseline = row['fixed_margin_baseline']
        return (
            isinstance(state, dict) and isinstance(baseline, dict) and
            isinstance(state.get('session_id'), str) and
            type(row.get('received_at_ns')) is int and
            all(type(state.get(k)) is int for k in (
                'sequence', 'generated_at_ns', 'pose_at_ns',
                'simulated_latency_ns', 'simulated_arrival_at_ns')) and
            all(type(baseline.get(k)) is int for k in (
                'receiver_hypothetical_due_at_ns',
                'simulated_deadline_at_sender_ns',
                'receiver_received_at_ns', 'fixed_margin_ns')) and
            (not require_monotonic or
             type(row.get('received_monotonic_ns')) is int))
    except (KeyError, TypeError):
        return False


def latest_receiver_record(path):
    with path.open('rb') as stream:
        stream.seek(0, 2)
        size = stream.tell()
        stream.seek(max(0, size - 1_048_576))
        tail = stream.read().decode('utf-8', errors='replace')
    lines = tail.splitlines()
    if size > 1_048_576 and lines:
        lines = lines[1:]
    for line in reversed(lines):
        if line.strip():
            try:
                row = json.loads(line)
            except json.JSONDecodeError:
                continue
            if is_valid_receiver_record(row):
                return row
    raise ValueError(f'no receiver record with a fixed-margin deadline in {path}')


def first_receiver_record_after(path, monotonic_ns, timeout_s=3.):
    deadline = time.monotonic() + timeout_s
    while True:
        with path.open('rb') as stream:
            stream.seek(0, 2)
            size = stream.tell()
            start = max(0, size - 1_048_576)
            stream.seek(start)
            tail = stream.read().decode('utf-8', errors='replace')
        lines = tail.splitlines()
        if start > 0 and lines:
            lines = lines[1:]
        candidates = []
        for line in lines:
            try:
                row = json.loads(line)
            except json.JSONDecodeError:
                continue
            if (is_valid_receiver_record(row, require_monotonic=True) and
                    row['received_monotonic_ns'] >= monotonic_ns):
                candidates.append(row)
        if candidates:
            return min(candidates, key=lambda row: row['received_monotonic_ns'])
        if time.monotonic() >= deadline:
            raise TimeoutError(
                f'no receiver message arrived within {timeout_s:g}s after the pass mark')
        time.sleep(0.01)


def append_event(path, row):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('a', encoding='utf-8', buffering=1) as stream:
        stream.write(json.dumps(row, allow_nan=False, separators=(',', ':')) + '\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--log', type=Path, required=True,
                        help='ground_truth.jsonl output file')
    parser.add_argument('--trial-id', required=True,
                        help='unique ID shared by all event marks for one pass/trial')
    parser.add_argument('--event', choices=EVENTS, required=True)
    parser.add_argument('--operator', required=True, help='observer identifier')
    parser.add_argument('--uncertainty-ms', type=float, default=500.,
                        help='estimated observer timestamp uncertainty (default: 500 ms)')
    parser.add_argument('--note', default='')
    parser.add_argument('--receiver-log', type=Path,
                        help='receiver JSONL log used to select the trigger message')
    args = parser.parse_args()
    if not args.trial_id.strip() or not args.operator.strip():
        parser.error('--trial-id and --operator must not be blank')
    if not math.isfinite(args.uncertainty_ms) or args.uncertainty_ms < 0:
        parser.error('--uncertainty-ms must be finite and nonnegative')
    if (args.event in ('clear_trigger_received', 'approach_sample', 'entrance_passed') and
            args.receiver_log is None):
        parser.error('--receiver-log is required to select a received message')
    if args.event in ('safe_to_enter', 'conflict_observed', 'near_miss_observed') and not args.note.strip():
        parser.error('--note is required to document the independent observation')

    if args.event == 'entrance_passed':
        pass_marked_at_ns = time.time_ns()
        pass_marked_monotonic_ns = time.monotonic_ns()
        print('Entrance pass marked; waiting for the next receiver message...',
              flush=True)
        try:
            receiver_row = first_receiver_record_after(
                args.receiver_log, pass_marked_monotonic_ns)
        except TimeoutError as exc:
            parser.error(str(exc))
        state = receiver_row['state']
        baseline = receiver_row['fixed_margin_baseline']
        receiver_received_at_ns = baseline['receiver_received_at_ns']
        receiver_received_monotonic_ns = receiver_row['received_monotonic_ns']
        simulated_latency_ns = state['simulated_latency_ns']
        fixed_margin_ns = baseline['fixed_margin_ns']
        virtual_received_at_ns = receiver_received_at_ns + simulated_latency_ns
        virtual_received_monotonic_ns = (
            receiver_received_monotonic_ns + simulated_latency_ns)
        due_at_ns = virtual_received_at_ns + fixed_margin_ns
        due_monotonic_ns = virtual_received_monotonic_ns + fixed_margin_ns
        while True:
            remaining_ns = due_monotonic_ns - time.monotonic_ns()
            if remaining_ns <= 0:
                break
            time.sleep(min(remaining_ns / 1_000_000_000, 0.02))
        signal_at_ns = time.time_ns()
        signal_monotonic_ns = time.monotonic_ns()
        row = {
            'schema_version': 1,
            'trial_id': args.trial_id,
            'event': 'shadow_would_enter',
            'operator': args.operator.strip(),
            'entrance_passed_at_ns': pass_marked_at_ns,
            'entrance_passed_monotonic_ns': pass_marked_monotonic_ns,
            'entrance_mark_uncertainty_ms': args.uncertainty_ms,
            'session_id': state['session_id'],
            'sequence': state['sequence'],
            'generated_at_ns': state['generated_at_ns'],
            'simulated_latency_ns': simulated_latency_ns,
            'receiver_log_received_at_ns': receiver_received_at_ns,
            'receiver_log_received_monotonic_ns': receiver_received_monotonic_ns,
            'actual_receiver_hypothetical_due_at_ns': (
                baseline['receiver_hypothetical_due_at_ns']),
            'virtual_received_at_ns': virtual_received_at_ns,
            'virtual_received_monotonic_ns': virtual_received_monotonic_ns,
            'would_enter_at_ns': due_at_ns,
            'would_enter_monotonic_ns': due_monotonic_ns,
            'simulated_deadline_at_sender_ns': (
                baseline['simulated_deadline_at_sender_ns']),
            'fixed_margin_ns': fixed_margin_ns,
            'recorded_at_ns': signal_at_ns,
            'recorded_monotonic_ns': signal_monotonic_ns,
            'timing_uncertainty_ms': 0.,
            'note': args.note.strip(),
        }
        append_event(args.log, row)
        simulated_latency_ms = simulated_latency_ns / 1_000_000
        fixed_margin_ms = fixed_margin_ns / 1_000_000
        print(
            'SHADOW WOULD ENTER NOW '
            f'(virtual latency {simulated_latency_ms:.0f} ms + '
            f'fixed margin {fixed_margin_ms:.0f} ms; advisory only, '
            'no vehicle command sent)',
            flush=True)
        print(json.dumps(row, indent=2))
        return

    row = {
        'schema_version': 1,
        'trial_id': args.trial_id,
        'event': args.event,
        'operator': args.operator.strip(),
        'timing_uncertainty_ms': args.uncertainty_ms,
        'note': args.note.strip(),
    }
    if args.event in ('clear_trigger_received', 'approach_sample'):
        receiver_row = latest_receiver_record(args.receiver_log)
        state = receiver_row['state']
        row.update(
            session_id=state['session_id'],
            sequence=state['sequence'],
            generated_at_ns=state['generated_at_ns'],
            pose_at_ns=state['pose_at_ns'],
            simulated_latency_ns=state['simulated_latency_ns'],
            simulated_arrival_at_ns=state['simulated_arrival_at_ns'],
            receiver_hypothetical_due_at_ns=(
                receiver_row['fixed_margin_baseline']['receiver_hypothetical_due_at_ns']),
            simulated_deadline_at_sender_ns=(
                receiver_row['fixed_margin_baseline']['simulated_deadline_at_sender_ns']),
            fixed_margin_ns=receiver_row['fixed_margin_baseline']['fixed_margin_ns'],
            receiver_log_received_at_ns=(
                receiver_row['fixed_margin_baseline']['receiver_received_at_ns']),
        )
    row['recorded_at_ns'] = time.time_ns()
    row['recorded_monotonic_ns'] = time.monotonic_ns()
    if args.event == 'approach_sample':
        row['selected_state'] = state

    append_event(args.log, row)
    print(json.dumps(row, indent=2))


if __name__ == '__main__':
    main()
