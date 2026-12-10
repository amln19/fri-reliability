"""Offline comparison of fixed, pooled, and age-aware clearance time bounds."""
import argparse
import json
import math
from pathlib import Path
from statistics import mean

from analyze_v2v import load_ground_truth
from pass_gate import LoopRoute
from state import decode


def examples(path, config_path, sender_offset_ms, clock_uncertainty_ms):
    config = json.loads(config_path.read_text())
    route = LoopRoute(json.loads((config_path.parent / config['route_file']).read_text())['points'])
    _, approach, _, _ = route.project(*config['approach_xy'])
    _, clear, _, _ = route.project(*config['clear_xy'])
    span = (clear - approach) % route.length
    if not 0 < span < route.length / 2:
        raise ValueError('invalid approach-to-clear interval')
    trials = {}
    for mark in load_ground_truth(path):
        event = mark['event']
        if event not in ('approach_sample', 'safe_to_enter'):
            continue
        trial = trials.setdefault(mark['trial_id'], {})
        if event in trial:
            raise ValueError(f"{mark['trial_id']}: duplicate {event}")
        trial[event] = mark

    rows, skipped = [], {}
    for trial_id, trial in trials.items():
        try:
            entry, observed = trial['approach_sample'], trial['safe_to_enter']
            state = decode(json.dumps(entry['selected_state']), config['vehicle_id'], config['map_id'])
            if state.get('pose_source') != 'map_correction_composed_with_odometry':
                raise ValueError('requires timestamp-matched map odometry')
            if state['route_id'] != config['route_id']:
                raise ValueError('unexpected route')
            distance, progress, ux, uy = route.project(state['x'], state['y'], state['yaw'])
            relative = (progress-approach+route.length/2) % route.length-route.length/2
            forward = math.cos(state['yaw'])*ux+math.sin(state['yaw'])*uy
            speed = state['speed_mps']
            if (distance > config['corridor_half_width_m'] or forward < .5
                    or not .02 <= speed <= config['max_speed_mps']
                    or not -.5 <= relative <= 0):
                raise ValueError('sample must be on the upstream portion of the loop at test speed')
            offset_ns = round(sender_offset_ms*1e6)
            pose_on_receiver = state['pose_at_ns']-offset_ns
            anchor = entry['recorded_at_ns']
            receipt = entry['receiver_log_received_at_ns']
            age_ms = (anchor-pose_on_receiver)/1e6
            if not receipt <= anchor < observed['recorded_at_ns']:
                raise ValueError('require receipt, prediction mark, then observed clearance')
            stale_ms = config.get('stale_s', .5)*1000
            if not -clock_uncertainty_ms <= age_ms <= stale_ms-clock_uncertainty_ms:
                raise ValueError('pose age outside the supported range')
            if observed.get('timing_uncertainty_ms') is None:
                raise ValueError('observer timing uncertainty is required')
            prediction = (span-relative)/speed-age_ms/1000
            observed_s = ((observed['recorded_at_ns']-anchor)/1e9
                          + observed['timing_uncertainty_ms']/1000)
            rows.append(dict(trial_id=trial_id, session=state['session_id'],
                             sequence=state['sequence'], age_ms=age_ms, prediction_s=prediction,
                             observed_clear_upper_s=observed_s))
        except (ValueError, KeyError, TypeError) as exc:
            skipped[trial_id] = str(exc)
    return rows, skipped


def calibrate(rows, alpha):
    scores = sorted(row['observed_clear_upper_s']-row['prediction_s'] for row in rows)
    rank = math.ceil((len(scores)+1)*(1-alpha))
    return None if rank > len(scores) else max(0., scores[rank-1])


def evaluate(rows, margin):
    if margin is None or not rows:
        return None
    buffers = [max(0., row['prediction_s']+margin)-row['observed_clear_upper_s']
               for row in rows]
    return dict(held_out_coverage=mean(value>=0 for value in buffers),
                mean_positive_delay_vs_observed_upper_s=mean(max(0., value) for value in buffers),
                before_observed_upper_bound=sum(value<0 for value in buffers))


def age_group(age_ms, threshold_ms):
    return 'fresh' if age_ms < threshold_ms else 'older'


def age_groups(rows, threshold_ms):
    groups = {'fresh': [], 'older': []}
    for row in rows:
        groups[age_group(row['age_ms'], threshold_ms)].append(row)
    return groups


def calibrate_by_age(rows, alpha, threshold_ms):
    return {name: {'calibration_count': len(group), 'margin_s': calibrate(group, alpha)}
            for name, group in age_groups(rows, threshold_ms).items()}


def evaluate_by_age(rows, calibration, threshold_ms):
    groups = age_groups(rows, threshold_ms)
    report = {}
    early, delay, count = 0, 0., 0
    for name, group in groups.items():
        margin = calibration[name]['margin_s']
        metrics = evaluate(group, margin)
        report[name] = {**calibration[name], 'test_count': len(group), 'metrics': metrics}
        if metrics is not None:
            count += len(group)
            early += metrics['before_observed_upper_bound']
            delay += metrics['mean_positive_delay_vs_observed_upper_s'] * len(group)
    complete = all(group['margin_s'] is not None for group in calibration.values())
    return {
        'threshold_ms': threshold_ms,
        'groups': report,
        'metrics': dict(held_out_coverage=1 - early/count,
                        mean_positive_delay_vs_observed_upper_s=delay/count,
                        before_observed_upper_bound=early) if complete and count else None,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('calibration', type=Path)
    parser.add_argument('test', type=Path)
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--alpha', type=float, default=.05)
    parser.add_argument('--fixed-margin-s', type=float, default=.30)
    parser.add_argument('--age-threshold-ms', type=float,
                        help='also calibrate separate buffers below and at/above this age')
    parser.add_argument('--calibration-offset-ms', type=float, required=True)
    parser.add_argument('--test-offset-ms', type=float, required=True)
    parser.add_argument('--clock-uncertainty-ms', type=float, required=True,
                        help='bound covering both runs, measured with the timing probe')
    args = parser.parse_args()
    if (not 0 < args.alpha < 1 or not math.isfinite(args.fixed_margin_s)
            or args.fixed_margin_s < 0
            or not 0 <= args.clock_uncertainty_ms < 500
            or not all(map(math.isfinite, (args.calibration_offset_ms, args.test_offset_ms)))):
        parser.error('invalid alpha, margin, or clock values')
    if args.calibration.samefile(args.test):
        parser.error('use separate calibration and test recordings')
    if args.age_threshold_ms is not None and (
            not math.isfinite(args.age_threshold_ms) or args.age_threshold_ms <= 0):
        parser.error('age threshold must be positive and finite')
    calibration, skipped_cal = examples(args.calibration, args.config,
                                        args.calibration_offset_ms, args.clock_uncertainty_ms)
    test, skipped_test = examples(args.test, args.config, args.test_offset_ms,
                                  args.clock_uncertainty_ms)
    if {row['session'] for row in calibration} & {row['session'] for row in test}:
        parser.error('calibration and test must come from separate recording sessions')
    for rows in (calibration, test):
        if len({(row['session'], row['sequence']) for row in rows}) != len(rows):
            parser.error('a receiver sample was reused across trials')
    margin = calibrate(calibration, args.alpha)
    report = dict(calibration_count=len(calibration), test_count=len(test),
                  skipped_calibration=skipped_cal, skipped_test=skipped_test,
                  fixed_margin_s=args.fixed_margin_s, conformal_margin_s=margin,
                  fixed=evaluate(test, args.fixed_margin_s), conformal=evaluate(test, margin))
    if args.age_threshold_ms is not None:
        by_age = calibrate_by_age(calibration, args.alpha, args.age_threshold_ms)
        report['age_aware'] = evaluate_by_age(test, by_age, args.age_threshold_ms)
    print(json.dumps(report, indent=2, allow_nan=False))
    if margin is None or not test:
        parser.exit(1, 'Need enough valid calibration passes for a finite margin and separate test passes.\n')


if __name__ == '__main__':
    main()
