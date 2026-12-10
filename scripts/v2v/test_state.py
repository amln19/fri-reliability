import json
import unittest
from state import Order, decode, fixed_margin_timing, health


def sample(**updates):
    m = dict(schema_version=1, vehicle_id='utav04', map_id='test-map', frame_id='map',
             session_id='a', route_id='loop', velocity_frame='base_link', sequence=0,
             generated_at_ns=2_000_000_000, pose_at_ns=1_900_000_000,
             velocity_at_ns=1_950_000_000, x=1., y=2., yaw=0., speed_mps=0.5)
    m.update(updates)
    return m


class StateTests(unittest.TestCase):
    def test_wrong_map_or_frame_and_nonfinite_rejected(self):
        for changes in [dict(map_id='other'), dict(frame_id='odom'), dict(x=float('nan')),
                        dict(sequence=-1), dict(pose_at_ns=0), dict(pose_at_ns=3_000_000_000)]:
            with self.assertRaises(ValueError):
                decode(json.dumps(sample(**changes)), 'utav04', 'test-map')

    def test_old_source_is_stale_even_with_fresh_packet(self):
        m = sample(generated_at_ns=3_000_000_000)
        self.assertEqual(health(m, 3_000_000_000, 0., True, .5), 'STATE STALE')

    def test_simulated_arrival_and_fixed_margin_are_consistent(self):
        m = sample(simulated_latency_ns=120_000_000,
                   simulated_arrival_at_ns=2_120_000_000)
        decoded = decode(json.dumps(m), 'utav04', 'test-map')
        baseline = fixed_margin_timing(decoded, .3)
        self.assertEqual(baseline['hypothetical_due_at_ns'], 2_420_000_000)
        self.assertEqual(baseline['message_to_due_ns'], 420_000_000)
        self.assertEqual(baseline['pose_measurement_to_due_ns'], 520_000_000)

    def test_invalid_simulated_arrival_is_rejected(self):
        for changes in [
                dict(simulated_latency_ns=-1, simulated_arrival_at_ns=2_000_000_000),
                dict(simulated_latency_ns=1, simulated_arrival_at_ns=2_000_000_000),
                dict(simulated_latency_ns=1),
        ]:
            with self.assertRaises(ValueError):
                decode(json.dumps(sample(**changes)), 'utav04', 'test-map')

    def test_unknown_clock_and_disconnect_never_fresh(self):
        self.assertEqual(health(sample(), 2_000_000_000, 0., False, .5), 'CLOCK SYNC UNVERIFIED')
        self.assertEqual(health(sample(), 2_000_000_000, 1., True, .5), 'LINK STALE')
        self.assertEqual(health(sample(), 1_000_000_000, 0., True, .5), 'CLOCK/TIMESTAMP ERROR')

    def test_restart_reorder_and_duplicates(self):
        order = Order()
        self.assertTrue(order.accept(sample(sequence=10)))
        self.assertFalse(order.accept(sample(sequence=10)))
        self.assertFalse(order.accept(sample(sequence=1)))
        self.assertTrue(order.accept(sample(session_id='b', generated_at_ns=3_000_000_000)))
        self.assertFalse(order.accept(sample(session_id='a', sequence=11, generated_at_ns=4_000_000_000)))
        self.assertFalse(order.accept(sample(session_id='c', generated_at_ns=2_000_000_000)))


if __name__ == '__main__':
    unittest.main()
