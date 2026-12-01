#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import unittest
import os
import sys
import time

# Headless Qt
os.environ["QT_QPA_PLATFORM"] = "offscreen"

from PyQt5.QtWidgets import QApplication
from teleop_dashboard import (
    WifiLinkMonitor, LinkOscilloscopeCanvas, MotionCanvas,
    HistogramCanvas, TeleopDashboardWindow
)

class DummyGloveState:
    def __init__(self, name="左手", dev_id=1):
        self.name = name
        self.expected_dev_id = dev_id
        import threading
        from collections import deque
        self.history_lock = threading.Lock()
        self.history_records = deque(maxlen=2000)
        self.stats = {
            "total_frames": 100,
            "lost_packets": 0,
            "link_delays": 2,
            "link_bursts": 2,
            "mcu_stalls": 0,
            "last_seq": 100,
            "last_delta_mcu": 25.0,
            "last_delta_pc": 72.5,
            "last_jitter": 47.5
        }
        self.rx_count = 100
        self.host_base_time = time.time() - 2.5

    def is_connected(self):
        return True


class TestTeleopDashboard(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance()
        if cls.app is None:
            cls.app = QApplication(sys.argv)

    def test_link_oscilloscope_canvas_and_peaks(self):
        canvas = LinkOscilloscopeCanvas()
        now = time.time()
        # 构造测试数据：包括正常帧、大延迟峰值、突发帧
        records = [
            {"t_host": now - 1.5, "delta_mcu_ms": 25.0, "delta_pc_ms": 25.0, "queue_jitter_ms": 0.0, "latency_est_ms": 10.0, "is_gap": False, "is_burst": False, "is_lost": False},
            {"t_host": now - 1.0, "delta_mcu_ms": 25.0, "delta_pc_ms": 78.4, "queue_jitter_ms": 53.4, "latency_est_ms": 63.4, "is_gap": True, "is_burst": False, "is_lost": False},
            {"t_host": now - 0.999, "delta_mcu_ms": 25.0, "delta_pc_ms": 0.1, "queue_jitter_ms": -24.9, "latency_est_ms": 10.0, "is_gap": False, "is_burst": True, "is_lost": False},
            {"t_host": now - 0.5, "delta_mcu_ms": 25.0, "delta_pc_ms": 118.2, "queue_jitter_ms": 93.2, "latency_est_ms": 103.2, "is_gap": True, "is_burst": False, "is_lost": False},
            {"t_host": now - 0.499, "delta_mcu_ms": 25.0, "delta_pc_ms": 0.0, "queue_jitter_ms": -25.0, "latency_est_ms": 10.0, "is_gap": False, "is_burst": True, "is_lost": False},
        ]
        canvas.update_data(records, now)
        # 验证大延迟峰值标注已成功生成
        self.assertGreater(len(canvas.peak_annotations), 0)

    def test_motion_canvas(self):
        canvas = MotionCanvas()
        now = time.time()
        records = [
            {"t_host": now - 0.5, "target_angles": [100, 200, 300, 400, 500, 600]},
            {"t_host": now - 0.1, "target_angles": [150, 250, 350, 450, 550, 650]},
        ]
        canvas.update_data(records, now)

    def test_histogram_canvas(self):
        canvas = HistogramCanvas()
        records = []
        for i in range(50):
            dt = 25.0 if i % 5 != 0 else (75.0 if i % 10 == 0 else 0.5)
            records.append({"delta_pc_ms": dt})
        canvas.update_data(records)

    def test_dashboard_window_tick(self):
        left = DummyGloveState("左手", 1)
        right = DummyGloveState("右手", 2)
        window = TeleopDashboardWindow(left_glove=left, right_glove=right, wifi_iface="dummy0")
        window.on_timer_tick()
        # 验证四大大字看板有文本更新
        self.assertIn("Hz", window.kpi_flow_hero.text())
        self.assertIn("ms", window.kpi_cadence_hero.text())
        window.close()


if __name__ == '__main__':
    unittest.main()
