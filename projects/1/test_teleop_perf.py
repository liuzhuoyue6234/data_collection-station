"""性能窗口与 UDP 输入关联的无硬件验证。"""
import unittest
from unittest.mock import patch

from teleop_perf import PerformanceStats
from test_teleop_monitor import load_entry


class PerformanceTests(unittest.TestCase):
    def test_bounded_percentiles_keep_full_count_mean_and_max(self):
        stats = PerformanceStats(capacity=3)
        for value in [100, 1, 2, 3]:
            stats.observe('stage', value)
        _, _, stages = stats.snapshot(force=True)
        item = stages['stage']
        self.assertEqual(item['n'], 4)
        self.assertEqual(item['retained'], 3)
        self.assertEqual(item['mean'], 26.5)
        self.assertEqual(item['maximum'], 100)
        self.assertEqual(item['p99'], 3)
        self.assertEqual(stats.snapshot(force=True)[2], {})

    def test_failed_stage_is_measured(self):
        stats = PerformanceStats()
        with self.assertRaises(ValueError):
            with stats.stage('failure'):
                raise ValueError('injected')
        self.assertEqual(stats.snapshot(force=True)[2]['failure']['n'], 1)

    def test_sequence_wrap_gap_duplicate_and_snapshot(self):
        entry = load_entry('teleop-udp.py')
        stats = PerformanceStats()
        with patch.object(entry, 'PERF', stats):
            glove = entry.GloveChannelState('left', 1)
            for seq, ts in [(65535, 100), (0, 101), (2, 102), (2, 102), (1, 101), (3, 103)]:
                glove.update(1, seq, ts, [seq] * 20, 123.0)
            first = glove.control_snapshot()
            glove.control_snapshot()
            glove.update(1, 4, 104, [4] * 20, 124.0)
            glove.update(1, 5, 105, [5] * 20, 125.0)
            last = glove.control_snapshot()
        _, counts, stages = stats.snapshot(force=True)
        self.assertEqual(counts['left.input.observed_missing'], 1)
        self.assertEqual(counts['left.input.duplicate'], 1)
        self.assertEqual(counts['left.input_reused'], 1)
        self.assertEqual(counts['left.input_overwritten'], 1)
        self.assertEqual(first[4], 3)
        self.assertEqual(last[0], [5.0] * 20)
        self.assertEqual(last[4], 5)
        self.assertGreater(last[1], 0)
        self.assertIn('left.input_age_ms', stages)

    def test_udp_worker_measures_valid_and_corrupt_frames(self):
        import struct
        entry = load_entry('teleop-udp.py')
        stats = PerformanceStats()
        left = entry.GloveChannelState('left', 1)
        right = entry.GloveChannelState('right', 2)
        server = entry.UdpDemuxServer('127.0.0.1', 0, left, right)
        body = entry.FRAME_HEADER + struct.pack('<HHI20H', 1, 7, 100, *([50] * 20))
        valid = body + struct.pack('<H', entry.calc_crc16_ccitt(body))
        corrupt = valid[:-1] + bytes([valid[-1] ^ 255])

        class Socket:
            def setsockopt(self, *args): pass
            def bind(self, *args): pass
            def settimeout(self, *args): pass
            def close(self): pass
            def recvfrom(self, size):
                server.running = False
                return corrupt + valid, ('127.0.0.1', 1234)

        server.running = True
        with patch.object(entry, 'PERF', stats), patch.object(entry.socket, 'socket', return_value=Socket()):
            server._worker()
        _, counts, stages = stats.snapshot(force=True)
        self.assertEqual(left.frame_seq, 7)
        self.assertEqual(right.rx_count, 0)
        self.assertEqual(counts['udp.datagrams'], 1)
        self.assertEqual(counts['udp.valid_frames'], 1)
        self.assertEqual(counts['udp.crc_errors'], 1)
        self.assertIn('udp.datagram_processing_ms', stages)
        self.assertIn('udp.route_update_ms', stages)
        self.assertGreater(left.received_ns, 0)

    def test_control_cycle_budget(self):
        stats = PerformanceStats()
        stats.cycle('left', 1_000_000_000, 20)
        stats.cycle('left', 1_050_000_000, 20)
        _, counts, stages = stats.snapshot(force=True)
        self.assertEqual(counts['left.late_cycles'], 1)
        self.assertEqual(stages['left.period_ms']['mean'], 50)


if __name__ == '__main__':
    unittest.main()
