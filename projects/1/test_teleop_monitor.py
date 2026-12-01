"""无硬件故障注入：验证两个入口不会把未发送或失败发送显示成成功。"""
import importlib.util
import sys
import time
import types
import unittest
from pathlib import Path
from unittest.mock import patch

import teleop_monitor as health


def load_entry(filename):
    serial = types.ModuleType('serial')
    serial.tools = types.ModuleType('serial.tools')
    serial.tools.list_ports = types.ModuleType('serial.tools.list_ports')
    modules = {'serial': serial, 'serial.tools': serial.tools,
               'serial.tools.list_ports': serial.tools.list_ports, 'rclpy': None}
    spec = importlib.util.spec_from_file_location(filename, Path(__file__).with_name(filename))
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, modules):
        spec.loader.exec_module(module)
    return module


class FakeSerial:
    is_open = True

    def __init__(self, short=False):
        self.short = short
        self.packets = []

    def write(self, packet):
        self.packets.append(packet)
        return len(packet) - int(self.short)

    def read_all(self):
        return b''


class MonitorTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.entries = [load_entry(name) for name in ('teleop-udp.py', 'teleop-uart.py')]

    def controller(self, entry):
        glove = types.SimpleNamespace(
            get_adc_values=lambda: [50.0] * 20,
            control_snapshot=lambda: ([50.0] * 20, 0, 0, 1, 0, 0.0, 0))
        return entry.InspireHandController('/fake', glove,
                    {'calib_min': [0] * 20, 'calib_max': [100] * 20})

    def test_initialization_only_records_complete_physical_write(self):
        for entry in self.entries:
            with self.subTest(entry=entry.__name__):
                ctrl = self.controller(entry)
                ctrl.ser = FakeSerial()
                with patch.object(entry.time, 'sleep'):
                    ctrl.init_hand()
                self.assertEqual(ctrl.last_sent_angles, ctrl.target_angles)
                self.assertEqual(ctrl.write_successes, 3)
                self.assertEqual(len(ctrl.ser.packets[-1]), 20)
                self.assertEqual(ctrl.ser.packets[-1][-1], sum(ctrl.ser.packets[-1][2:-1]) & 255)

    def test_short_write_and_closed_port_never_advance_sent_state(self):
        for entry in self.entries:
            for ser in (None, FakeSerial(short=True)):
                with self.subTest(entry=entry.__name__, ser=ser):
                    ctrl = self.controller(entry)
                    ctrl.ser = ser
                    ctrl.running = True
                    with self.assertLogs(health.LOGGER, level='ERROR'):
                        ctrl.run_control_monitored()
                    self.assertIsNone(ctrl.last_sent_angles)
                    self.assertEqual(ctrl.last_send_time, 0)
                    self.assertEqual(ctrl.write_successes, 0)
                    self.assertEqual(ctrl.write_failures, 1)
                    self.assertFalse(ctrl.running)

    def test_virtual_mode_never_claims_physical_write(self):
        for entry in self.entries:
            ctrl = self.controller(entry)
            ctrl.is_virtual = True
            ctrl.init_hand()
            self.assertFalse(ctrl._write6(1, 'angleSet', [100] * 6))
            self.assertIsNone(ctrl.last_sent_angles)
            self.assertEqual(ctrl.write_successes, 0)

    def test_connection_failure_does_not_fall_back(self):
        ctrl = self.controller(self.entries[0])
        serial = types.SimpleNamespace(Serial=lambda **kwargs: (_ for _ in ()).throw(OSError('offline')))
        with patch.dict(sys.modules, {'serial': serial}), self.assertLogs(health.LOGGER, level='ERROR'):
            with self.assertRaises(OSError):
                ctrl.connect()
        self.assertFalse(ctrl.is_virtual)

    def test_alarm_repeat_and_recovery(self):
        events = health.HealthEvents()
        with patch.object(health.time, 'monotonic', side_effect=[100, 101, 111, 112]):
            with self.assertLogs(health.LOGGER) as logs:
                events.check('链路', False, '故障')
                events.check('链路', False, '故障')
                events.check('链路', False, '故障')
                events.check('链路', True, '恢复')
        self.assertEqual(len(logs.output), 3)
        self.assertIn('已恢复', logs.output[-1])

    def test_stale_input_dead_tasks_and_missing_subscriber_recover(self):
        now = time.monotonic()
        alive = types.SimpleNamespace(is_alive=lambda: True)
        dead = types.SimpleNamespace(is_alive=lambda: False)
        glove = types.SimpleNamespace(last_rx_tick=0, rx_count=0, thread=dead)
        pub = types.SimpleNamespace(topic_name='/cmd', get_subscription_count=lambda: 0)
        node = types.SimpleNamespace(last_callback_tick=0, monitor_rate_hz=30,
                                     publish_successes=0, pub=pub)
        monitor = health.TeleopHealthMonitor([('右手', glove)], node=node, ros_thread=dead, right=True)
        with self.assertLogs(health.LOGGER, level='ERROR') as logs:
            monitor.poll()
        for name in ('手套输入', '采集线程', 'ROS执行线程', '右手发布回调', 'ROS订阅匹配'):
            self.assertTrue(any(name in line for line in logs.output), name)
        glove.last_rx_tick = now
        glove.thread = alive
        node.last_callback_tick = now
        pub.get_subscription_count = lambda: 1
        monitor.ros_thread = alive
        monitor.last_poll = 0
        glove.last_rx_tick = time.monotonic()
        glove.thread = alive
        monitor.ros_thread = alive
        node.last_callback_tick = time.monotonic()
        pub.get_subscription_count = lambda: 1
        monitor.last_poll = float('-inf')
        with self.assertLogs(health.LOGGER, level='INFO') as logs:
            monitor.poll()
        self.assertEqual(sum('已恢复' in line for line in logs.output), 5)

    def test_control_and_output_stall_are_independently_detected(self):
        ctrl = self.controller(self.entries[0])
        ctrl.thread = types.SimpleNamespace(is_alive=lambda: True)
        ctrl.ser = FakeSerial()
        monitor = health.TeleopHealthMonitor([], controller=ctrl)
        with self.assertLogs(health.LOGGER, level='ERROR') as logs:
            monitor.poll()
        self.assertTrue(any('左手控制任务' in line for line in logs.output))
        self.assertTrue(any('左手输出进度' in line for line in logs.output))


if __name__ == '__main__':
    unittest.main()
