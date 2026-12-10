"""Replay the shadow baseline with a calibrated post-receipt timing margin."""

import argparse
import csv
import json
import math
from pathlib import Path
from statistics import mean

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from analyze_v2v import load_ground_truth, load_records, shadow_would_enter_metrics
from conformal_clearance import age_group, age_groups, calibrate, calibrate_by_age


def packet_age_ms(event, packets):
    packet = packets[event['session_id'], event['sequence']]
    state = packet['state']
    capture_age_ns = state['generated_at_ns'] - state['pose_at_ns']
    if (packet['received_at_ns'] != event['first_message_received_at_ns']
            or capture_age_ns < 0 or state['simulated_latency_ns'] < 0
            or state['simulated_latency_ns'] / 1e6 != event['simulated_latency_ms']):
        raise ValueError(f"{event['trial_id']}: packet timing does not match the pass log")
    return (capture_age_ns + state['simulated_latency_ns']) / 1e6


def read_runs(paths, fixed_margin_s, occupancy_ms, receiver_log_dir=None):
    rows = []
    for path in paths:
        marks = load_ground_truth(path)
        _, events = shadow_would_enter_metrics(marks, fixed_margin_s)
        if not events or len({event['session_id'] for event in events}) != 1:
            raise ValueError(f'{path} must contain one nonempty transmitter session')
        mark_times = {mark['trial_id']: mark['entrance_passed_monotonic_ns']
                      for mark in marks if mark['event'] == 'shadow_would_enter'}
        run = path.stem.removeprefix('shadow_trial_')
        packets = {}
        if receiver_log_dir is not None:
            for packet in load_records(receiver_log_dir / f'trial_{run}.jsonl'):
                state = packet['state']
                key = state['session_id'], state['sequence']
                if key in packets:
                    raise ValueError(f'run {run}: duplicate receiver packet {key}')
                packets[key] = packet
        for event in events:
            rows.append({
                'run': run,
                'trial_id': event['trial_id'],
                'session_id': event['session_id'],
                'entrance_passed_monotonic_ns': mark_times[event['trial_id']],
                'wifi_ms': event['pass_to_first_message_ms'],
                'simulated_latency_ms': event['virtual_latency_ms'],
                'virtual_receive_ms': event['pass_to_virtual_receive_ms'],
                'age_ms': packet_age_ms(event, packets) if receiver_log_dir is not None else None,
                'fixed_deadline_ms': event['pass_to_would_enter_ms'],
                'modeled_clearance_ms': occupancy_ms,
                'modeled_clearance_upper_ms': occupancy_ms + event['observer_mark_uncertainty_ms'],
            })
    return rows


def summarize(rows, deadline):
    if not rows:
        return None
    waits = [row[deadline] for row in rows]
    before_nominal = sum(row[deadline] < row['modeled_clearance_ms'] for row in rows)
    before_upper = sum(row[deadline] < row['modeled_clearance_upper_ms'] for row in rows)
    return {
        'mean_pass_to_deadline_ms': mean(waits),
        'before_modeled_clearance': before_nominal,
        'before_modeled_clearance_upper': before_upper,
        'coverage_of_modeled_clearance_upper': 1 - before_upper / len(rows),
        'mean_delay_on_covered_passes_ms': (
            mean(row[deadline] - row['modeled_clearance_upper_ms'] for row in rows
                 if row[deadline] >= row['modeled_clearance_upper_ms'])
            if before_upper < len(rows) else None
        ),
    }


def pass_intervals(rows):
    intervals = []
    for previous, current in zip(rows, rows[1:]):
        if previous['session_id'] == current['session_id']:
            intervals.append((current['entrance_passed_monotonic_ns']
                              - previous['entrance_passed_monotonic_ns']) / 1e9)
    return intervals


def save_plots(rows, output, fixed_ms, margin_ms, occupancy_ms, intervals, age_report, alpha):
    blue, orange, gray, green = '#2677c9', '#e97034', '#aeb3ba', '#278668'
    groups = list(dict.fromkeys(row['run'] for row in rows))
    positions = [i + groups.index(row['run']) for i, row in enumerate(rows)]
    labels = [f'Run {group}' for group in groups]
    ticks = [mean(pos for pos, row in zip(positions, rows) if row['run'] == group)
             for group in groups]
    upper = [row['modeled_clearance_upper_ms'] for row in rows]
    wifi = [row['wifi_ms'] for row in rows]
    virtual = [row['virtual_receive_ms'] for row in rows]

    panels = [
        ('Fixed baseline', fixed_ms, gray, f'Margin ({fixed_ms:.0f} ms)'),
        ('Pooled conformal', margin_ms, green, f'Margin ({margin_ms:.0f} ms)'),
    ]
    if age_report and age_report['metrics'] is not None:
        bins = age_report['groups']
        fresh, older = (bins[name]['margin_ms'] for name in ('fresh', 'older'))
        panels.append((
            'Age-aware conformal', [row['age_aware_margin_ms'] for row in rows], '#7556a8',
            f'Margin (fresh {fresh:.0f} ms, older {older:.0f} ms)',
        ))
    fig, axes = plt.subplots(len(panels), 1, sharex=True, sharey=True,
                             figsize=(10.6, 3.1 * len(panels)))
    largest_deadline = max(max(upper), max(row['fixed_deadline_ms'] for row in rows),
                           max(row['conformal_deadline_ms'] for row in rows))
    if len(panels) == 3:
        largest_deadline = max(largest_deadline, max(row['age_aware_deadline_ms'] for row in rows))
    for ax, (heading, margin, color, label) in zip(axes, panels):
        ax.bar(positions, wifi, color=blue, label='Pass mark to first received message')
        ax.bar(positions, [row['simulated_latency_ms'] for row in rows], bottom=wifi,
               color=orange, label='Simulated latency')
        ax.bar(positions, margin, bottom=virtual, color=color, label=label)
        if min(upper) == max(upper):
            ax.axhline(upper[0], color='#242a31', linestyle='--', linewidth=1.2,
                       label=f'Modeled clearance upper bound ({upper[0]:.0f} ms)')
        else:
            ax.scatter(positions, upper, marker='_', color='#242a31',
                       label='Modeled clearance upper bound', zorder=3)
        ax.set_title(heading, loc='left', fontweight='bold')
        ax.set_ylabel('Wait (ms)')
        ax.grid(axis='y', alpha=.2)
        ax.set_axisbelow(True)
        ax.legend(loc='upper left', ncol=2, fontsize=8, frameon=False)
        ax.set_ylim(0, largest_deadline * 1.25)
    axes[-1].set_xticks(ticks, labels)
    fig.suptitle(f'Pass-to-entry wait on held-out laps ({1-alpha:.0%} nominal calibration)',
                 fontweight='bold')
    caption = (f'Offline replay. Clearance model includes {occupancy_ms:g} ms occupancy '
               'and observer timing uncertainty.')
    if len(panels) == 3:
        caption += (f'\nAge split at {age_report["threshold_ms"]:g} ms using pose age '
                    'at transmission plus simulated latency.')
    fig.text(.5, .018, caption, ha='center', fontsize=9)
    fig.tight_layout(rect=(0, .048, 1, .95))
    for ext in ('png', 'pdf'):
        fig.savefig(output / f'fig_wait_decomposition.{ext}', dpi=190)
    plt.close(fig)

    uncertainties = [row['modeled_clearance_upper_ms'] - occupancy_ms for row in rows]
    nominal = occupancy_ms
    representative_uncertainty = mean(uncertainties)
    representative_upper = nominal + representative_uncertainty
    fig, (lap, ax) = plt.subplots(1, 2, figsize=(12, 3.9), gridspec_kw={'width_ratios': [1, 1.65]})
    nominal_s = nominal / 1000
    lap.barh(1, nominal_s, color=blue, height=.25)
    if intervals:
        next_pass = mean(intervals)
        lap.barh(1, nominal_s, left=next_pass, color=blue, height=.25)
        lap.errorbar(next_pass, 1.28,
                     xerr=[[next_pass - min(intervals)], [max(intervals) - next_pass]],
                     fmt='D', color='#242a31', markersize=4, capsize=3)
        lap.text(next_pass, 1.53, f'Next pass mean {next_pass:.2f} s\n{len(intervals)} intervals',
                 fontsize=8, ha='center')
        lap.set_xlim(-.15, max(intervals) + 1.2)
    for y, key, color in ((.5, 'fixed_deadline_ms', gray), (0, 'conformal_deadline_ms', green)):
        deadline_s = mean(row[key] for row in rows) / 1000
        lap.barh(y, deadline_s, color=color, height=.25)
    lap.set_ylim(-.36, 1.9)
    lap.set_yticks([0, .5, 1], ['Conformal wait', 'Fixed wait', 'Circulating car'])
    lap.set_xlabel('Time from entrance-pass mark (s)')
    lap.set_title('One lap cycle', loc='left', fontweight='bold')
    ax.axvspan(-representative_uncertainty, representative_uncertainty,
               color='#f2f2f2', label='Representative pass-marker uncertainty')
    ax.barh(2, nominal, color=blue, height=.4, label='Modeled circulating-car occupancy')
    ax.axvline(representative_upper, linestyle='--', color='#242a31',
               label='Representative clearance upper bound')
    for y, key, color in ((1, 'fixed_deadline_ms', gray), (0, 'conformal_deadline_ms', green)):
        values = [row[key] for row in rows]
        ax.scatter(values, [y] * len(values), color=color, s=22, alpha=.72, zorder=3)
        avg = mean(values)
        ax.plot(avg, y, marker='D', color='#17202b', markersize=6, zorder=4)
        ax.annotate(f'Mean {avg:.0f} ms', xy=(avg, y), xytext=(5, 12),
                    textcoords='offset points', fontsize=9)
    ax.set_yticks([0, 1, 2], ['Conformal deadline', 'Fixed deadline', 'Circulating car'])
    ax.set_ylim(-.48, 2.55)
    ax.set_xlabel('Time from recorded entrance-pass mark (ms)')
    ax.set_title('Modeled clearance and held-out deadlines', loc='left', fontweight='bold')
    ax.legend(loc='upper left', bbox_to_anchor=(0, -.21), ncol=2, fontsize=8, frameon=False)
    fig.tight_layout()
    for ext in ('png', 'pdf'):
        fig.savefig(output / f'fig_conflict_timing_model.{ext}', dpi=190, bbox_inches='tight')
    plt.close(fig)


def conformal_examples(rows):
    return [{'prediction_s': row['virtual_receive_ms'] / 1000,
             'observed_clear_upper_s': row['modeled_clearance_upper_ms'] / 1000,
             'age_ms': row['age_ms']} for row in rows]


def age_report(calibration, test, alpha, threshold_ms):
    fitted = calibrate_by_age(calibration, alpha, threshold_ms)
    for row in test:
        name = age_group(row['age_ms'], threshold_ms)
        margin_s = fitted[name]['margin_s']
        row['age_group'] = name
        row['age_aware_margin_ms'] = None if margin_s is None else margin_s * 1000
        row['age_aware_deadline_ms'] = (
            None if margin_s is None else row['virtual_receive_ms'] + margin_s * 1000)
    groups = {}
    for name, group in age_groups(test, threshold_ms).items():
        margin_s = fitted[name]['margin_s']
        groups[name] = dict(calibration_count=fitted[name]['calibration_count'],
                            test_count=len(group),
                            margin_ms=None if margin_s is None else margin_s * 1000,
                            fixed=summarize(group, 'fixed_deadline_ms'),
                            pooled=summarize(group, 'conformal_deadline_ms'),
                            age_aware=None if margin_s is None else summarize(group, 'age_aware_deadline_ms'))
    complete = all(group['margin_ms'] is not None for group in groups.values())
    return dict(threshold_ms=threshold_ms,
                age_source='Sender pose age at transmission plus simulated latency',
                groups=groups, metrics=summarize(test, 'age_aware_deadline_ms') if complete else None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--calibration', nargs='+', type=Path, required=True)
    parser.add_argument('--test', nargs='+', type=Path, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--alpha', type=float, default=.05)
    parser.add_argument('--fixed-margin-ms', type=float, default=300)
    parser.add_argument('--occupancy-ms', type=float, default=250)
    parser.add_argument('--receiver-log-dir', type=Path,
                        help='also fit age-aware margins using matching trial_NN.jsonl files')
    parser.add_argument('--age-threshold-ms', type=float, default=180)
    args = parser.parse_args()
    if (not 0 < args.alpha < 1 or not math.isfinite(args.fixed_margin_ms)
            or not math.isfinite(args.occupancy_ms)
            or not math.isfinite(args.age_threshold_ms) or args.age_threshold_ms <= 0
            or min(args.fixed_margin_ms, args.occupancy_ms) < 0):
        parser.error('invalid alpha, margin, occupancy, or age threshold')
    calibration = read_runs(args.calibration, args.fixed_margin_ms / 1000,
                            args.occupancy_ms, args.receiver_log_dir)
    held_out = read_runs(args.test, args.fixed_margin_ms / 1000,
                         args.occupancy_ms, args.receiver_log_dir)
    if {row['session_id'] for row in calibration} & {row['session_id'] for row in held_out}:
        parser.error('calibration and test must use different transmitter sessions')
    if len({row['trial_id'] for row in calibration + held_out}) != len(calibration) + len(held_out):
        parser.error('duplicate pass ID')
    examples = conformal_examples(calibration)
    margin_s = calibrate(examples, args.alpha)
    if margin_s is None:
        parser.error('insufficient calibration passes for a finite quantile')
    margin_ms = margin_s * 1000
    for row in held_out:
        row['conformal_deadline_ms'] = row['virtual_receive_ms'] + margin_ms

    intervals = pass_intervals(calibration + held_out)
    summary = {
        'method': 'Offline shadow replay with modeled clearance and a split by transmitter run',
        'reference': 'Recorded entrance pass + assumed occupancy + logged observer timestamp uncertainty',
        'limitation': 'No independently observed rear clearance or physical merge outcomes. Repeated laps may be dependent.',
        'alpha': args.alpha,
        'modeled_occupancy_ms': args.occupancy_ms,
        'calibration_runs': [path.name for path in args.calibration],
        'test_runs': [path.name for path in args.test],
        'calibration_passes': len(calibration),
        'held_out_passes': len(held_out),
        'observed_inter_pass_intervals': len(intervals),
        'mean_inter_pass_s': mean(intervals) if intervals else None,
        'fixed_margin_ms': args.fixed_margin_ms,
        'conformal_margin_ms': margin_ms,
        'fixed': summarize(held_out, 'fixed_deadline_ms'),
        'conformal': summarize(held_out, 'conformal_deadline_ms'),
    }
    by_age = None
    if args.receiver_log_dir is not None:
        by_age = age_report(examples, held_out, args.alpha, args.age_threshold_ms)
        summary['age_aware'] = by_age
    args.output_dir.mkdir(parents=True, exist_ok=True)
    report = json.dumps(summary, indent=2, allow_nan=False)
    (args.output_dir / 'summary.json').write_text(report + '\n')
    with (args.output_dir / 'held_out_passes.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(held_out[0]))
        writer.writeheader()
        writer.writerows(held_out)
    save_plots(held_out, args.output_dir, args.fixed_margin_ms, margin_ms,
               args.occupancy_ms, intervals, by_age, args.alpha)
    print(report)


if __name__ == '__main__':
    main()
