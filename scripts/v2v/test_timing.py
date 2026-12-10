import json
from pathlib import Path
import tempfile
import unittest
from timing_probe import estimate, stream_summary


class TimingTests(unittest.TestCase):
    def test_asymmetric_delay_bounds_contain_true_offset(self):
        # Server is +100 ms, paths are 5/7 ms, processing takes 2 ms.
        m=estimate(1000_000_000,1105_000_000,1107_000_000,1014_000_000,14_000_000)
        self.assertEqual(m['rtt_ms'],12)
        self.assertEqual(m['server_minus_client_ms'],99)
        self.assertLessEqual(m['lower_ms'],100)
        self.assertGreaterEqual(m['upper_ms'],100)

    def test_clock_step_is_rejected(self):
        with self.assertRaises(ValueError):
            estimate(1_000_000_000,1_002_000_000,1_003_000_000,2_004_000_000,4_000_000)

    def test_stream_uses_receipt_not_console_print_time(self):
        with tempfile.TemporaryDirectory() as directory:
            p=Path(directory)/'log.jsonl'
            rows=[dict(received_monotonic_ns=i*100_000_000,received_at_ns=1_000_000_000+i*100_000_000,
                       state=dict(generated_at_ns=995_000_000+i*100_000_000,pose_at_ns=955_000_000+i*100_000_000,
                                  sequence=i,session_id='test')) for i in range(3)]
            p.write_text('\n'.join(json.dumps(r) for r in rows))
            m=stream_summary(p,0,300_000_000)
            self.assertEqual(m['receive_hz'],10)
            self.assertEqual(m['apparent_packet_age_at_receipt_ms']['median'],5)
            self.assertEqual(m['position_age_at_transmission_ms']['median'],40)


if __name__=='__main__':
    unittest.main()
