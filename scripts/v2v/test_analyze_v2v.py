import json
import tempfile
import unittest
from pathlib import Path

from analyze_v2v import (
    ground_truth_metrics,
    load_ground_truth,
    prepare_samples,
    shadow_would_enter_metrics,
    summarize,
)
from mark_ground_truth import first_receiver_record_after, latest_receiver_record


class AnalysisTests(unittest.TestCase):
    def test_summary_handles_empty_and_finite_values(self):
        self.assertIsNone(summarize([None]))
        self.assertEqual(summarize([1., 2., 3.]), {
            'count': 3, 'mean': 2., 'median': 2., 'p95': 2.9, 'min': 1., 'max': 3.,
        })

    def test_distance_is_excluded_without_synced_fresh_map_poses(self):
        now = 2_000_000_000
        state = {
            'session_id': 's', 'sequence': 1, 'generated_at_ns': now - 20_000_000,
            'pose_at_ns': now - 30_000_000, 'velocity_at_ns': now - 25_000_000,
            'simulated_latency_ns': 100_000_000,
            'simulated_arrival_at_ns': now + 80_000_000,
            'x': 1., 'y': 2., 'yaw': 0., 'speed_mps': .2, 'frame_id': 'map',
        }
        record = {
            'received_at_ns': now, 'received_monotonic_ns': 500_000_000,
            'state': state, 'inter_vehicle_distance_m': 1.5,
            'receiver_state': {'frame_id': 'map', 'pose_at_ns': now - 40_000_000,
                               'x': 2., 'y': 2., 'speed_mps': 0.},
        }
        unsynced = prepare_samples([record], .3, False, 500)[0]
        synced = prepare_samples([record], .3, True, 500)[0]
        self.assertIsNone(unsynced['fresh_inter_vehicle_distance_m'])
        self.assertEqual(synced['fresh_inter_vehicle_distance_m'], 1.5)
        self.assertAlmostEqual(synced['message_to_due_ms'], 320.)

    def test_ground_truth_metrics_distinguish_excess_wait_and_entry_timing(self):
        def event(name, wall, mono, **extra):
            return dict(schema_version=1, trial_id='trial-1', event=name,
                        recorded_at_ns=wall, recorded_monotonic_ns=mono,
                        timing_uncertainty_ms=40., **extra)

        events = [
            event('safe_to_enter', 2_300_000_000, 1_300_000_000,
                  note='independent observer confirmed clear'),
            event('clear_trigger_received', 2_200_000_000, 1_200_000_000,
                  receiver_hypothetical_due_at_ns=2_500_000_000,
                  receiver_log_received_at_ns=2_200_000_000,
                  simulated_deadline_at_sender_ns=2_400_000_000,
                  fixed_margin_ns=300_000_000,
                  session_id='session', sequence=17),
            event('entry_started', 2_500_000_000, 1_500_000_000),
            event('entry_complete', 4_000_000_000, 3_000_000_000),
            event('near_miss_observed', 3_000_000_000, 2_000_000_000),
        ]
        stats, rows = ground_truth_metrics(
            events, True, .3, sender_minus_receiver_offset_ms=25.,
            clock_uncertainty_ms=25.)
        trial = rows[0]
        self.assertEqual(trial['hypothetical_due_minus_safe_ms'], 200.)
        self.assertEqual(trial['hypothetical_due_minus_safe_low_ms'], 160.)
        self.assertEqual(trial['hypothetical_due_minus_safe_high_ms'], 240.)
        self.assertEqual(trial['simulated_deadline_minus_safe_ms'], 75.)
        self.assertEqual(trial['simulated_deadline_minus_safe_low_ms'], 10.)
        self.assertEqual(trial['simulated_deadline_minus_safe_high_ms'], 140.)
        self.assertAlmostEqual(trial['entry_start_after_safe_s'], .2)
        self.assertAlmostEqual(trial['entry_start_after_safe_low_s'], .12)
        self.assertAlmostEqual(trial['entry_duration_s'], 1.5)
        self.assertAlmostEqual(trial['entry_duration_low_s'], 1.42)
        self.assertAlmostEqual(trial['entry_duration_high_s'], 1.58)
        self.assertEqual(trial['near_misses_observed'], 1)
        self.assertEqual(stats['near_misses_observed'], 1)
        self.assertEqual(stats['deadline_certainly_after_safe_count'], 1)

    def test_ground_truth_deadline_comparison_requires_clock_sync(self):
        events = [
            {'trial_id': 't', 'event': 'safe_to_enter', 'recorded_at_ns': 100,
             'recorded_monotonic_ns': 100, 'timing_uncertainty_ms': 10.},
            {'trial_id': 't', 'event': 'clear_trigger_received', 'recorded_at_ns': 90,
             'recorded_monotonic_ns': 90,
             'receiver_hypothetical_due_at_ns': 300_000_090,
             'receiver_log_received_at_ns': 90,
             'simulated_deadline_at_sender_ns': 300_000_090,
             'fixed_margin_ns': 300_000_000},
        ]
        _, rows = ground_truth_metrics(
            events, False, .3, sender_minus_receiver_offset_ms=0.,
            clock_uncertainty_ms=5.)
        self.assertEqual(rows[0]['hypothetical_due_minus_safe_ms'], 299.99999)
        self.assertIsNone(rows[0]['simulated_deadline_minus_safe_ms'])
        self.assertEqual(rows[0]['hypothetical_due_minus_safe_low_ms'], 289.99999)

    def test_ground_truth_rejects_margin_mismatch(self):
        events = [{
            'trial_id': 't', 'event': 'clear_trigger_received',
            'recorded_at_ns': 100, 'recorded_monotonic_ns': 100,
            'receiver_hypothetical_due_at_ns': 120,
            'receiver_log_received_at_ns': 90,
            'simulated_deadline_at_sender_ns': 120,
            'fixed_margin_ns': 300_000_000,
        }]
        with self.assertRaisesRegex(ValueError, 'fixed margin differs'):
            ground_truth_metrics(events, True, .5, 5.)

    def test_ground_truth_rejects_duplicate_single_trial_events(self):
        events = [
            {'trial_id': 't', 'event': 'safe_to_enter', 'recorded_at_ns': 100,
             'recorded_monotonic_ns': 100},
            {'trial_id': 't', 'event': 'safe_to_enter', 'recorded_at_ns': 110,
             'recorded_monotonic_ns': 110},
        ]
        with self.assertRaisesRegex(ValueError, 'duplicate safe_to_enter'):
            ground_truth_metrics(events, True, .3)

    def test_marker_selects_latest_valid_receiver_record(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'received.jsonl'
            row = {
                'received_at_ns': 120,
                'state': {
                    'session_id': 's', 'sequence': 4, 'generated_at_ns': 100,
                    'pose_at_ns': 90, 'simulated_latency_ns': 20,
                    'simulated_arrival_at_ns': 120,
                },
                'fixed_margin_baseline': {
                    'hypothetical_due_at_ns': 150, 'fixed_margin_ns': 30,
                    'receiver_hypothetical_due_at_ns': 150,
                    'simulated_deadline_at_sender_ns': 120,
                    'receiver_received_at_ns': 120,
                },
            }
            path.write_text(json.dumps(row) + '\ninvalid trailing line\n')
            self.assertEqual(latest_receiver_record(path)['state']['sequence'], 4)

    def test_pass_marker_selects_first_receiver_record_after_mark(self):
        def receiver_row(sequence, monotonic_ns):
            received_at_ns = monotonic_ns + 1_000
            margin_ns = 300_000_000
            return {
                'received_at_ns': received_at_ns,
                'received_monotonic_ns': monotonic_ns,
                'state': {
                    'session_id': 's',
                    'sequence': sequence,
                    'generated_at_ns': received_at_ns - 1_000,
                    'pose_at_ns': received_at_ns - 2_000,
                    'simulated_latency_ns': 0,
                    'simulated_arrival_at_ns': received_at_ns - 1_000,
                },
                'fixed_margin_baseline': {
                    'receiver_hypothetical_due_at_ns': received_at_ns + margin_ns,
                    'simulated_deadline_at_sender_ns': received_at_ns + margin_ns,
                    'receiver_received_at_ns': received_at_ns,
                    'fixed_margin_ns': margin_ns,
                },
            }

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'received.jsonl'
            rows = [receiver_row(1, 100), receiver_row(2, 200), receiver_row(3, 300)]
            path.write_text(''.join(json.dumps(row) + '\n' for row in rows))
            selected = first_receiver_record_after(path, 150, timeout_s=0)
            self.assertEqual(selected['state']['sequence'], 2)

    def test_shadow_would_enter_metrics_report_pass_to_deadline(self):
        event = {
            'trial_id': 'trial-1-lap-1',
            'event': 'shadow_would_enter',
            'entrance_passed_at_ns': 10_000_000_000,
            'entrance_passed_monotonic_ns': 1_000_000_000,
            'entrance_mark_uncertainty_ms': 20.,
            'session_id': 's',
            'sequence': 7,
            'simulated_latency_ns': 100_000_000,
            'receiver_log_received_at_ns': 10_100_000_000,
            'receiver_log_received_monotonic_ns': 1_100_000_000,
            'actual_receiver_hypothetical_due_at_ns': 10_400_000_000,
            'virtual_received_at_ns': 10_200_000_000,
            'virtual_received_monotonic_ns': 1_200_000_000,
            'would_enter_at_ns': 10_500_000_000,
            'would_enter_monotonic_ns': 1_500_000_000,
            'simulated_deadline_at_sender_ns': 10_500_000_000,
            'fixed_margin_ns': 300_000_000,
            'recorded_at_ns': 10_505_000_000,
            'recorded_monotonic_ns': 1_505_000_000,
            'note': '',
        }
        stats, rows = shadow_would_enter_metrics([event], .3)
        self.assertEqual(stats['pass_count'], 1)
        self.assertEqual(rows[0]['pass_to_first_message_ms'], 100.)
        self.assertEqual(rows[0]['pass_to_virtual_receive_ms'], 200.)
        self.assertEqual(rows[0]['pass_to_would_enter_ms'], 500.)
        self.assertEqual(rows[0]['pass_to_would_enter_low_ms'], 480.)
        self.assertEqual(rows[0]['virtual_latency_ms'], 100.)
        self.assertEqual(rows[0]['notice_lateness_ms'], 5.)

    def test_shadow_event_log_validation_checks_fixed_margin_fields(self):
        event = {
            'schema_version': 1,
            'trial_id': 'trial-1-lap-1',
            'event': 'shadow_would_enter',
            'recorded_at_ns': 10_505_000_000,
            'recorded_monotonic_ns': 1_505_000_000,
            'timing_uncertainty_ms': 0.,
            'entrance_passed_at_ns': 10_000_000_000,
            'entrance_passed_monotonic_ns': 1_000_000_000,
            'entrance_mark_uncertainty_ms': 20.,
            'session_id': 's',
            'sequence': 7,
            'simulated_latency_ns': 100_000_000,
            'receiver_log_received_at_ns': 10_100_000_000,
            'receiver_log_received_monotonic_ns': 1_100_000_000,
            'actual_receiver_hypothetical_due_at_ns': 10_400_000_000,
            'virtual_received_at_ns': 10_200_000_000,
            'virtual_received_monotonic_ns': 1_200_000_000,
            'would_enter_at_ns': 10_500_000_000,
            'would_enter_monotonic_ns': 1_500_000_000,
            'simulated_deadline_at_sender_ns': 10_500_000_000,
            'fixed_margin_ns': 300_000_000,
        }
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'events.jsonl'
            path.write_text(json.dumps(event) + '\n')
            self.assertEqual(load_ground_truth(path)[0]['event'], 'shadow_would_enter')


if __name__ == '__main__':
    unittest.main()
