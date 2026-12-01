#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
双手协同遥操控制程序 (串口直连 / Dual Hand Teleoperation via UART)
================================================================================
整合功能：
  - 左手遥操 (Left Hand):
      * 遥操手套: 串口 USART @ 115200 bps (52字节工业级二进制遥测帧，CRC16/CCITT)
      * 灵巧手: Inspire (因思培) 6电缸灵巧手，RS485/UART 串口二进制协议直连控制 (0-1000 行程)
      * 原理来源: inspire_hand_485_ros2/inspire_hand/src/scripts/teleop.py
  - 右手遥操 (Right Hand):
      * 遥操手套: 串口 USART @ 115200 bps (52字节工业级二进制遥测帧，CRC16/CCITT)
      * 灵巧手: Linker Hand (凌客手)，ROS 2 话题驱动 (/cb_right_hand_control_cmd, 0-255 行程)
      * 原理来源: linker-hand/linker_hand_ros2_sdk/scripts/teleop/teleop-uart.py
  - 核心特性:
      * 支持双手同步遥操模式 (dual)、单左手模式 (left)、单右手模式 (right)
      * 支持独立双手套串口采集，亦支持单手套镜像控制双手 (--single-glove)
      * 左右手独立手势与大拇指精细标定，自动查找加载子仓库历史标定文件
      * 毫秒级抗漂移时钟跟踪与端到端延时统计
      * 统一终端实时状态监视仪表盘，平滑高频控制
================================================================================
"""

import os
import sys
import time
import math
import json
import struct
import argparse
import threading
import signal

import serial
import serial.tools.list_ports

from motion_smooth import JointSmoother
from teleop_monitor import InspireOutputMonitor, TeleopHealthMonitor, spin_monitored

# ROS 2 库动态导入（仅在需要控制右手 Linker Hand 时初始化）
try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Header, String
    from builtin_interfaces.msg import Time as RosTime
    HAS_ROS2 = True
except ImportError:
    HAS_ROS2 = False

# ===================== 【全局通信与数据常量】 =====================
FRAME_HEADER = b"\x55\xAA"       # 52 字节遥测帧头 0x55, 0xAA
FRAME_LENGTH = 52                # 定长 52 字节 (SensorPacket_t)
ADC_COUNT = 20                   # 20 路采集通道

DEFAULT_BAUD_GLOVE = 115200
DEFAULT_BAUD_INSPIRE = 115200

# 标定文件候选路径（优先当前目录，回退至子仓库历史标定）
LEFT_CALIB_CANDIDATES = [
    "hand_calibration_left.json",
    "inspire_hand_485_ros2/hand_calibration.json",
    "inspire_hand_485_ros2/inspire_hand/src/scripts/hand_calibration.json",
    "hand_calibration.json"
]

RIGHT_CALIB_CANDIDATES = [
    "hand_calibration_right.json",
    "linker-hand/linker_hand_ros2_sdk/hand_calibration_serial.json",
    "linker-hand/linker_hand_ros2_sdk/hand_calibration_dual.json",
    "hand_calibration_serial.json"
]

# ===================== 【CRC16/CCITT 查表预计算】 =====================
CRC16_TABLE = []
for _i in range(256):
    _curr = _i << 8
    for _ in range(8):
        if _curr & 0x8000:
            _curr = ((_curr << 1) ^ 0x1021) & 0xFFFF
        else:
            _curr = (_curr << 1) & 0xFFFF
    CRC16_TABLE.append(_curr)

def calc_crc16_ccitt(data: bytes) -> int:
    """计算字节流 CRC16-CCITT 校验码 (多项式 0x1021, 初始值 0x0000)"""
    crc = 0x0000
    for b in data:
        crc = ((crc << 8) & 0xFFFF) ^ CRC16_TABLE[(crc >> 8) ^ b]
    return crc


# ===================== 【灵巧手映射配置】 =====================
# 左手 Inspire 6 电缸映射 [小指, 无名指, 中指, 食指, 拇指屈伸, 拇指侧摆]
INSPIRE_HAND_MAP = [17, 13, 9, 5, 1, 0]
INSPIRE_REG = {
    'speedSet': 1522,
    'forceSet': 1498,
    'angleSet': 1486
}
INSPIRE_DEADZONE = 6

# 右手 Linker Hand 型号映射配置
LINKER_HAND_MAP_PRESETS = {
    # L6 (6自由度): 拇指屈伸, 拇指侧摆, 食指屈伸, 中指屈伸, 无名指屈伸, 小指屈伸
    "L6": [1, 0, 5, 9, 13, 17],
    # L10 (10自由度)
    "L10": [1, 0, 5, 9, 13, 17, 4, 12, 16, 2],
    # L20 (20自由度)
    "L20": [
        1, 5, 9, 13, 17,       # 五指根部 (MCP)
        0, 4, 8, 12, 16,       # 五指侧摆 (Abduction)
        2, 6, 10, 14, 18,      # 拇指横摆/五指中部 (PIP)
        3, 7, 11, 15, 19       # 五指末端 (DIP)
    ]
}


# ==============================================================================
# 遥操手套串口数据读取器 (GloveReader)
# ==============================================================================
class GloveReader:
    """
    负责独立维护单只遥操手套的串口通信、定长滑窗解包、CRC16 校验与晶振抗漂移时钟估计。
    """
    def __init__(self, name: str, port: str, baudrate: int = DEFAULT_BAUD_GLOVE):
        self.name = name
        self.port = port
        self.baudrate = baudrate
        
        self.running = False
        self.thread = None
        self.ser = None
        
        self.adc_values = [0.0] * ADC_COUNT
        self.dev_id = 0
        self.frame_seq = 0
        self.timestamp_ms = 0
        self.latest_packet_time = 0.0
        self.last_rx_tick = 0.0
        self.latency_ms = 0.0
        
        self.rx_count = 0
        self.crc_err_count = 0
        self.lock = threading.Lock()

    def start(self):
        self.running = True
        self.thread = threading.Thread(target=self._worker, daemon=True, name=f"Glove-{self.name}")
        self.thread.start()

    def stop(self):
        self.running = False
        if self.ser and self.ser.is_open:
            try:
                self.ser.close()
            except Exception:
                pass
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=1.0)

    def is_connected(self) -> bool:
        return bool(self.last_rx_tick) and time.monotonic() - self.last_rx_tick < 0.5

    def get_adc_values(self):
        with self.lock:
            return list(self.adc_values)

    def _worker(self):
        stm32_base_time = None
        host_base_time = None
        
        try:
            self.ser = serial.Serial(self.port, self.baudrate, timeout=0.02)
            print(f"✅ [{self.name}] 手套串口已成功连接: {self.port} @ {self.baudrate}")
        except Exception as e:
            print(f"❌ [{self.name}] 手套串口打开失败 ({self.port}): {e}")
            self.running = False
            return

        buffer = bytearray()
        while self.running:
            try:
                n = self.ser.in_waiting
                if n > 0:
                    data = self.ser.read(n)
                    buffer.extend(data)
                else:
                    time.sleep(0.001)
                    continue

                # 滑窗定长帧解析
                while len(buffer) >= FRAME_LENGTH:
                    idx = buffer.find(FRAME_HEADER)
                    if idx == -1:
                        buffer = buffer[-1:] if buffer.endswith(b"\x55") else bytearray()
                        break
                    if idx > 0:
                        buffer = buffer[idx:]
                    if len(buffer) < FRAME_LENGTH:
                        break

                    candidate = buffer[:FRAME_LENGTH]
                    calc_crc = calc_crc16_ccitt(candidate[:50])
                    recv_crc = struct.unpack('<H', candidate[50:52])[0]

                    if calc_crc == recv_crc:
                        # 校验通过
                        buffer = buffer[FRAME_LENGTH:]
                        dev_id, seq, ts_ms = struct.unpack('<HHI', candidate[2:10])
                        adc_raw = struct.unpack('<20H', candidate[10:50])
                        now = time.time()

                        with self.lock:
                            self.dev_id = dev_id
                            self.frame_seq = seq
                            self.timestamp_ms = ts_ms
                            self.adc_values = [float(v) for v in adc_raw]
                            self.latest_packet_time = now
                            self.rx_count += 1
                            self.last_rx_tick = time.monotonic()

                            # 晶振抗漂移时延估计
                            if stm32_base_time is None or ts_ms < stm32_base_time:
                                stm32_base_time = ts_ms
                                host_base_time = now
                                self.latency_ms = 0.0
                            else:
                                expected = host_base_time + (ts_ms - stm32_base_time) / 1000.0
                                drift = now - expected
                                if abs(drift) > 2.0:
                                    stm32_base_time = ts_ms
                                    host_base_time = now
                                    self.latency_ms = 0.0
                                else:
                                    host_base_time += drift * 0.001
                                    self.latency_ms = drift * 1000.0
                    else:
                        with self.lock:
                            self.crc_err_count += 1
                        buffer = buffer[1:]
            except Exception as e:
                if self.running:
                    print(f"\n❌ [{self.name}] 手套串口读取异常中断: {e}")
                break

        if self.ser and self.ser.is_open:
            try:
                self.ser.close()
            except Exception:
                pass


# ==============================================================================
# 左手控制组件: Inspire Hand Controller (串口直连)
# ==============================================================================
class InspireHandController(InspireOutputMonitor):
    """
    负责左手 Inspire 6 电缸灵巧手的 RS485/UART 串口通信、死区控制与定时下发。
    角度先过一欧元滤波，再由 Ruckig 做成在线 S 曲线。
    """
    def __init__(self, hand_port: str, glove_reader: GloveReader, calib_data: dict, baudrate: int = DEFAULT_BAUD_INSPIRE, ros_pub=None):
        self.hand_port = hand_port
        self.glove = glove_reader
        self.calib_min = calib_data["calib_min"]
        self.calib_max = calib_data["calib_max"]
        self.baudrate = baudrate
        self.ros_pub = ros_pub

        self.ser = None
        self.is_virtual = False
        self.running = False
        self.thread = None

        self.smoother = JointSmoother(
            dofs=6,
            stroke=1000.0,
            min_cutoff=1.0,
            beta=0.02,
            d_cutoff=1.0,
            speed_deadband=40.0,
            max_velocity=2500.0,
            max_acceleration=12000.0,
            max_jerk=80000.0,
            name="左手-Inspire",
        )
        self.ema_angles = [0.0] * 6
        self.setup_output_monitor()
        self.last_send_time = 0.0
        self.latest_serial_delay_ms = 0.0
        self.loop_hz = 0.0

    def init_hand(self):
        """下发 Inspire 灵巧手初始化速度与安全力矩，并按当前手套姿态对齐平滑器"""
        if self.ser and self.ser.is_open:
            print("[左手-Inspire] 正在初始化灵巧手参数 (速度/力度)...")
            self._write6(1, 'speedSet', [1000, 1000, 1000, 1000, 1000, 1000])
            time.sleep(0.2)
            self._write6(1, 'forceSet', [300, 300, 300, 300, 300, 300])
            time.sleep(0.2)

        raw = self._read_raw_angles()
        self.smoother.seed(raw)
        self.ema_angles = list(raw)
        self.target_angles = [max(0, min(1000, int(round(v)))) for v in raw]
        if not self.is_virtual:
            if self._write6(1, 'angleSet', self.target_angles):
                self.last_sent_angles = list(self.target_angles)
                self.last_send_time = time.monotonic()

    def _read_raw_angles(self, adc_curr=None):
        if adc_curr is None:
            adc_curr = self.glove.get_adc_values()
        raw = [0.0] * 6
        for i in range(6):
            adc_idx = INSPIRE_HAND_MAP[i]
            raw[i] = self._compute_raw_angle(adc_curr[adc_idx], self.calib_min[adc_idx], self.calib_max[adc_idx])
        return raw

    def start(self):
        self.running = True
        self.thread = threading.Thread(target=self.run_control_monitored, daemon=True, name="Inspire-Control")
        self.thread.start()

    def stop(self):
        self.running = False
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=1.0)
        if self.ser and self.ser.is_open:
            try:
                self.ser.close()
            except Exception:
                pass

    def _compute_raw_angle(self, adc_val, c_min, c_max) -> float:
        span = c_max - c_min
        if abs(span) < 20.0:
            return 0.0
        min_adc, max_adc = min(c_min, c_max), max(c_min, c_max)
        clamped_adc = max(min_adc, min(adc_val, max_adc))
        percentage = (clamped_adc - c_min) / span
        percentage = max(0.0, min(1.0, percentage))
        return (1.0 - percentage) * 1000.0

    def _write6(self, dev_id, cmd_str, val):
        if cmd_str in INSPIRE_REG:
            val_reg = []
            for i in range(6):
                v = int(val[i])
                val_reg.append(v & 0xFF)
                val_reg.append((v >> 8) & 0xFF)
            return self._write_register(dev_id, INSPIRE_REG[cmd_str], 12, val_reg)
        raise ValueError(f"未知 Inspire 指令: {cmd_str}")

    def _control_loop(self):
        loop_cnt = 0
        t0 = time.time()
        while self.running:
            raw_angles = self._read_raw_angles()
            smoothed = self.smoother.update(raw_angles)
            self.ema_angles = smoothed
            target_angles = [max(0, min(1000, int(round(v)))) for v in smoothed]

            self.last_loop_tick = time.monotonic()
            self.target_angles = list(target_angles)
            need_send = self.last_sent_angles is None or any(
                abs(a - b) >= INSPIRE_DEADZONE
                for a, b in zip(target_angles, self.last_sent_angles))
            need_send = need_send or time.monotonic() - self.last_send_time > 0.5
            if need_send and not self.is_virtual:
                t_w_start = time.monotonic()
                if self._write6(1, 'angleSet', target_angles):
                    self.latest_serial_delay_ms = (time.monotonic() - t_w_start) * 1000.0
                    self.last_sent_angles = list(target_angles)
                    self.last_send_time = time.monotonic()

            # 同步向 ROS 2 话题 /cb_left_hand_control_cmd 发布数据供数字孪生 MuJoCo 仿真流渲染
            if self.ros_pub is not None:
                try:
                    msg = JointState()
                    msg.header = Header()
                    msg.header.stamp = RosTime(sec=int(time.time()), nanosec=int((time.time() % 1) * 1e9))
                    msg.name = [f'actuator_{i}' for i in range(6)]
                    msg.position = [float(v) for v in target_angles]
                    msg.velocity = [0.0] * 6
                    msg.effort = [0.0] * 6
                    self.ros_pub.publish(msg)
                    self.last_publish_ok = time.monotonic()
                    self.publish_successes += 1
                    self.health_events.check("左手ROS发布", True, "本机发布完成，执行未知")
                except Exception as exc:
                    self.health_events.check("左手ROS发布", False, str(exc))

            time.sleep(0.02)  # ~45Hz
            loop_cnt += 1
            if time.time() - t0 >= 1.0:
                self.loop_hz = loop_cnt / (time.time() - t0)
                loop_cnt = 0
                t0 = time.time()


# ==============================================================================
# 右手控制组件: Linker Hand ROS 2 遥操节点
# ==============================================================================
if HAS_ROS2:
    class LinkerHandTeleopNode(Node):
        """
        负责右手 Linker Hand 的手势极性解耦映射、一欧元滤波、在线 S 曲线与 ROS 2 JointState 话题发布。
        """
        def __init__(self, glove_reader: GloveReader, calib_data: dict, hand_side: str = 'right',
                     linker_type: str = 'L6', topic_override: str = None, rate_hz: float = 30.0):
            super().__init__('teleop_linker_hand_uart')
            self.glove = glove_reader
            self.calib_min = calib_data["calib_min"]
            self.calib_max = calib_data["calib_max"]
            self.hand_side = hand_side
            self.linker_type = linker_type
            self.hand_map = LINKER_HAND_MAP_PRESETS.get(linker_type, LINKER_HAND_MAP_PRESETS["L6"])

            topic_name = topic_override or f'/cb_{hand_side}_hand_control_cmd'
            reliable_qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                history=HistoryPolicy.KEEP_LAST,
                depth=10
            )
            self.pub = self.create_publisher(JointState, topic_name, reliable_qos)
            self.left_pub = self.create_publisher(JointState, '/cb_left_hand_control_cmd', reliable_qos)
            self.get_logger().info(f'📢 [右手-Linker] 已绑定控制指令话题: {topic_name} (型号: {linker_type})')
            self.get_logger().info('📢 [左手-Inspire] 已绑定控制指令话题: /cb_left_hand_control_cmd')

            num_joints = len(self.hand_map)
            # 按 255/1000 换算左手参数，保持相同的归一化滤波和运动约束。
            stroke_scale = 255.0 / 1000.0
            self.smoother = JointSmoother(
                dofs=num_joints,
                stroke=255.0,
                min_cutoff=1.0,
                beta=0.02 / stroke_scale,
                d_cutoff=1.0,
                speed_deadband=40.0 * stroke_scale,
                max_velocity=2500.0 * stroke_scale,
                max_acceleration=12000.0 * stroke_scale,
                max_jerk=80000.0 * stroke_scale,
                name="右手-Linker",
            )
            raw = self._read_raw_angles()
            self.smoother.seed(raw)
            self.target_angles = [max(0, min(255, int(round(v)))) for v in raw]

            if rate_hz <= 0:
                raise ValueError("控制频率必须大于零")
            self.monitor_rate_hz = rate_hz
            self.last_callback_tick = 0.0
            self.publish_successes = 0
            self.timer = self.create_timer(1.0 / rate_hz, self.timer_callback)

        def _read_raw_angles(self):
            curr_adc = self.glove.get_adc_values()
            num_joints = len(self.hand_map)
            raw = [0.0] * num_joints

            for i in range(num_joints):
                adc_idx = self.hand_map[i]
                c_min = self.calib_min[adc_idx]
                c_max = self.calib_max[adc_idx]
                val = curr_adc[adc_idx]

                if abs(c_max - c_min) < 10.0:
                    angle = 128.0 if (adc_idx % 4 == 0) else 255.0
                else:
                    min_adc, max_adc = min(c_min, c_max), max(c_min, c_max)
                    clamped_adc = max(min_adc, min(val, max_adc))
                    percentage = (clamped_adc - c_min) / (c_max - c_min)
                    percentage = max(0.0, min(1.0, percentage))

                    # 侧摆与屈伸极性解耦
                    if adc_idx % 4 == 0:
                        # 侧摆通道 (Abduction): 内收=0, 外展=255
                        angle = percentage * 255.0
                    else:
                        # 屈伸通道 (Flexion): 伸直=255, 弯曲=0
                        angle = (1.0 - percentage) * 255.0

                raw[i] = angle
            return raw

        def timer_callback(self):
            raw = self._read_raw_angles()
            smoothed = self.smoother.update(raw)
            num_joints = len(self.hand_map)
            target = [max(0, min(255, int(round(v)))) for v in smoothed]
            self.target_angles = target

            # 发布 ROS 2 JointState
            msg = JointState()
            msg.header = Header()
            ts = self.glove.latest_packet_time
            if ts > 0:
                sec = int(ts)
                nanosec = int((ts - sec) * 1e9)
                msg.header.stamp = RosTime(sec=sec, nanosec=nanosec)
            else:
                msg.header.stamp = self.get_clock().now().to_msg()

            msg.name = [f'joint{i}' for i in range(num_joints)]
            msg.position = [float(v) for v in target]
            msg.velocity = [0.0] * num_joints
            msg.effort = [0.0] * num_joints
            self.pub.publish(msg)
            self.last_callback_tick = time.monotonic()
            self.publish_successes += 1

    class GloveRawPublisher:
        """手套原始数据进 ROS（station 上位机用，只读手套状态，不碰控制线程）。

        /glove/<left|right>/adc     JointState，name = adc_0..19，position = 20 路原始 ADC。每收到一帧发一次，
                                    header.stamp 是按手套时间戳对齐后的采样时刻（主机时钟）。
        /glove/<left|right>/status  String JSON，1 Hz：dev_id、在线、帧率、CRC 错误、延迟。
        left / right 是脚本的通道（左 = Inspire，右 = Linker），不是手套的物理左右。
        """
        def __init__(self, node, gloves: dict, crc_errors):
            self.node = node
            self.gloves = gloves
            self.crc_errors = crc_errors
            self.names = [f'adc_{i}' for i in range(ADC_COUNT)]
            self.adc_pubs = {ch: node.create_publisher(JointState, f'/glove/{ch}/adc', 10) for ch in gloves}
            self.status_pubs = {ch: node.create_publisher(String, f'/glove/{ch}/status', 10) for ch in gloves}
            self.last_rx = {ch: 0 for ch in gloves}
            self.rate_mark = {ch: (time.time(), 0) for ch in gloves}
            node.create_timer(0.005, self._poll)
            node.create_timer(1.0, self._status)

        @staticmethod
        def _snapshot(g):
            with g.lock:
                return (g.rx_count, list(g.adc_values), g.dev_id, g.frame_seq, g.timestamp_ms,
                        g.latest_packet_time, g.latency_ms)

        def _poll(self):
            for ch, g in self.gloves.items():
                rx, adc, _, _, _, t_rx, lat_ms = self._snapshot(g)
                if rx == self.last_rx[ch]:
                    continue
                self.last_rx[ch] = rx
                t = t_rx - lat_ms / 1000.0
                msg = JointState()
                msg.header.stamp = RosTime(sec=int(t), nanosec=int((t % 1) * 1e9))
                msg.header.frame_id = f'glove_{ch}'
                msg.name = self.names
                msg.position = [float(v) for v in adc]
                self.adc_pubs[ch].publish(msg)

        def _status(self):
            now = time.time()
            for ch, g in self.gloves.items():
                rx, _, dev_id, seq, ts_ms, t_rx, lat_ms = self._snapshot(g)
                t0, n0 = self.rate_mark[ch]
                rate = (rx - n0) / (now - t0) if now > t0 else 0.0
                self.rate_mark[ch] = (now, rx)
                st = {
                    "channel": ch, "dev_id": dev_id,
                    "expected_dev_id": getattr(g, 'expected_dev_id', None),
                    "port": getattr(g, 'port', None),
                    "online": g.is_connected(), "rate_hz": round(rate, 1), "frames": rx,
                    "crc_errors": int(self.crc_errors(ch)), "latency_ms": round(lat_ms, 1),
                    "seq": seq, "glove_ts_ms": ts_ms,
                    "age_s": round(now - t_rx, 3) if t_rx > 0 else None,
                }
                self.status_pubs[ch].publish(String(data=json.dumps(st)))
else:
    LinkerHandTeleopNode = None
    GloveRawPublisher = None


# ==============================================================================
# 标定管理模块 (CalibrationManager)
# ==============================================================================
class CalibrationManager:
    """
    负责遥操手套标定流程：全局手势标定、拇指精细标定、以及标定参数保存与回退加载。
    """
    @staticmethod
    def find_calib_file(user_path: str, candidates: list) -> str:
        if user_path and os.path.exists(user_path):
            return user_path
        for path in candidates:
            if os.path.exists(path):
                return path
        return user_path or candidates[0]

    @staticmethod
    def load_calib_data(file_path: str):
        if file_path and os.path.exists(file_path):
            try:
                with open(file_path, 'r', encoding='utf-8') as f:
                    data = json.load(f)
                    if "calib_min" in data and "calib_max" in data:
                        return data
            except Exception as e:
                print(f"⚠️ 无法加载标定文件 {file_path}: {e}")
        return None

    @staticmethod
    def capture_average(glove_readers: list, samples=50, delay=0.01):
        accumulators = [[0.0] * ADC_COUNT for _ in glove_readers]
        for _ in range(samples):
            for idx, glove in enumerate(glove_readers):
                vals = glove.get_adc_values()
                for i in range(ADC_COUNT):
                    accumulators[idx][i] += vals[i]
            time.sleep(delay)
        return [[round(v / samples, 2) for v in acc] for acc in accumulators]

    @classmethod
    def run_calibration(cls, gloves: list, save_files: list, hand_labels: list):
        print("\n" + "="*60)
        print("  开始手套物理标定模式")
        print(f"  标定目标: {', '.join(hand_labels)}")
        print("="*60)
        time.sleep(1.0)

        def wait_and_capture(action_desc: str):
            print(f"\n👉 {action_desc}...")
            print("💡 姿势保持稳定后，请按【回车键 (Enter)】锁定当前数据...")
            enter_evt = threading.Event()

            def wait_key():
                try:
                    input()
                except Exception:
                    pass
                enter_evt.set()

            t = threading.Thread(target=wait_key, daemon=True)
            t.start()

            while not enter_evt.is_set():
                lines = []
                for idx, g in enumerate(gloves):
                    vals = [int(v) for v in g.get_adc_values()]
                    thumb = f"拇[侧:{vals[0]:4d} 屈:{vals[1]:4d}]"
                    fingers = f"根[食:{vals[5]:4d} 中:{vals[9]:4d} 无:{vals[13]:4d} 小:{vals[17]:4d}]"
                    lines.append(f"[{hand_labels[idx]}] {thumb} {fingers}")
                sys.stdout.write("\r⏳ " + " | ".join(lines) + "   ")
                sys.stdout.flush()
                time.sleep(0.05)

            print("\n✅ 正在采集稳定平均值...")
            return cls.capture_average(gloves)

        val_straight = wait_and_capture("[动作 1/4]：请将手掌【完全摊平，手指自然向前伸直】保持稳定")
        print("✅ 伸直基准采集完成！")
        val_fist = wait_and_capture("[动作 2/4]：请【全力握紧拳头】并保持稳定")
        print("✅ 握拳极值采集完成！")
        val_yaw_in = wait_and_capture("[动作 3/4]：请摊平手掌，【五指极力并拢交叉 / 向内收】保持稳定 (侧摆内收)")
        print("✅ 侧摆内收采集完成！")
        val_yaw_out = wait_and_capture("[动作 4/4]：请摊平手掌，【五指极力张开 / 向外展】保持稳定 (侧摆外展)")
        print("✅ 侧摆外展采集完成！")

        results = []
        for g_idx, glove in enumerate(gloves):
            c_min = [0.0] * ADC_COUNT
            c_max = [0.0] * ADC_COUNT
            for i in range(ADC_COUNT):
                if i % 4 == 0:
                    c_min[i] = val_yaw_in[g_idx][i]
                    c_max[i] = val_yaw_out[g_idx][i]
                else:
                    c_min[i] = val_straight[g_idx][i]
                    c_max[i] = val_fist[g_idx][i]

            calib_data = {
                "calib_min": c_min,
                "calib_max": c_max,
                "calib_straight": val_straight[g_idx]
            }
            save_path = save_files[g_idx]
            try:
                with open(save_path, 'w', encoding='utf-8') as f:
                    json.dump(calib_data, f, indent=4)
                print(f"🎉 [{hand_labels[g_idx]}] 标定成功！数据已保存至: {save_path}")
            except Exception as e:
                print(f"❌ 标定文件保存失败 ({save_path}): {e}")
            results.append(calib_data)

        return results

    @classmethod
    def run_thumb_calibration(cls, glove: GloveReader, existing_calib: dict, save_file: str, label: str):
        if existing_calib is None or "calib_min" not in existing_calib:
            existing_calib = {
                "calib_min": [0.0] * ADC_COUNT,
                "calib_max": [0.0] * ADC_COUNT,
                "calib_straight": [0.0] * ADC_COUNT
            }
        print("\n" + "="*50)
        print(f"🔍 进入【{label}大拇指专属】精细标定模式 (ADC 0~3)")
        print("="*50)
        time.sleep(0.5)

        def wait_and_capture(action_desc: str):
            print(f"\n👉 准备【{action_desc}】...")
            print("💡 姿势摆好后，请按【回车键 (Enter)】锁定当前数据...")
            enter_evt = threading.Event()

            def wait_key():
                try:
                    input()
                except Exception:
                    pass
                enter_evt.set()

            t = threading.Thread(target=wait_key, daemon=True)
            t.start()

            while not enter_evt.is_set():
                vals = [int(v) for v in glove.get_adc_values()]
                sys.stdout.write(
                    f"\r⏳ [{label}] 实时观测 -> 侧摆(ADC 0): {vals[0]:4d} | "
                    f"根屈伸(ADC 1): {vals[1]:4d} | 中(ADC 2): {vals[2]:4d} | 末(ADC 3): {vals[3]:4d}   "
                )
                sys.stdout.flush()
                time.sleep(0.05)

            print("\n✅ 正在采集稳定平均值...")
            return cls.capture_average([glove])[0]

        val_straight = wait_and_capture("大拇指完全摊平自然向前伸直 (基准)")
        val_fist = wait_and_capture("大拇指极力往下弯曲 (屈伸极值)")
        val_yaw_in = wait_and_capture("大拇指极力向掌心内收 (侧摆极值1)")
        val_yaw_out = wait_and_capture("大拇指极力向外张开/外展 (侧摆极值2)")

        if "calib_straight" not in existing_calib:
            existing_calib["calib_straight"] = [0.0] * ADC_COUNT
        for i in range(4):
            existing_calib["calib_straight"][i] = val_straight[i]
        for i in [1, 2, 3]:
            existing_calib["calib_min"][i] = val_straight[i]
            existing_calib["calib_max"][i] = val_fist[i]
        existing_calib["calib_min"][0] = val_yaw_in[0]
        existing_calib["calib_max"][0] = val_yaw_out[0]

        try:
            with open(save_file, 'w', encoding='utf-8') as f:
                json.dump(existing_calib, f, indent=4)
            print(f"🎉 [{label}] 大拇指精细标定完成！已保存至: {save_file}")
        except Exception as e:
            print(f"❌ 标定保存失败: {e}")
        return existing_calib


# ==============================================================================
# 串口交互选择工具
# ==============================================================================
def choose_serial_port(prompt_msg: str, exclude_ports: set = None) -> str:
    """列出可用串口，并支持交互式序号选择或直接输入设备路径"""
    all_ports = list(serial.tools.list_ports.comports())
    if exclude_ports is None:
        exclude_ports = set()

    # 优先筛选 USB 与 ACM 串口
    priority_ports = [p for p in all_ports if any(k in p.device for k in ['USB', 'ACM']) and p.device not in exclude_ports]
    candidate_ports = priority_ports if priority_ports else [p for p in all_ports if p.device not in exclude_ports]

    print(f"\n==== 可用串口列表 ({prompt_msg}) ====")
    if not candidate_ports:
        print("⚠️ 未自动检测到可用的 USB 转串口设备。")
    else:
        for idx, p in enumerate(candidate_ports):
            print(f"  [{idx}] {p.device}  -  {p.description}")

    print("  提示: 可直接输入对应序号，或手动键入设备路径 (例如: /dev/ttyUSB0)")

    while True:
        try:
            val = input(f"请选择 {prompt_msg} 串口: ").strip()
            if not val:
                continue
            if val.isdigit():
                i = int(val)
                if 0 <= i < len(candidate_ports):
                    return candidate_ports[i].device
                else:
                    print("❌ 序号超出列表范围，请重试。")
                    continue
            if os.path.exists(val) or val.startswith("/dev/"):
                return val
            print(f"❌ 输入路径不存在或无效: {val}")
        except (KeyboardInterrupt, EOFError):
            print("\n🛑 用户取消串口选择。")
            sys.exit(1)


# ==============================================================================
# 主控制程序 (Main Entry)
# ==============================================================================
def main():
    parser = argparse.ArgumentParser(
        description="双手协同遥操控制程序 (整合左手 Inspire RS485直连 与 右手 Linker ROS2发布)",
        formatter_class=argparse.RawTextHelpFormatter
    )
    parser.add_argument('--mode', type=str, choices=['dual', 'left', 'right'], default='dual',
                        help="运行模式:\n  dual: 双手遥操 (默认)\n  left: 仅左手 Inspire 灵巧手\n  right: 仅右手 Linker Hand")
    parser.add_argument('--single-glove', action='store_true',
                        help="单手套模式: 使用同一只遥操手套同时控制双手")

    # 左手配置 (Inspire)
    parser.add_argument('--left-glove-port', type=str, default=None, help="左手遥操手套串口设备路径")
    parser.add_argument('--left-glove-baud', type=int, default=DEFAULT_BAUD_GLOVE, help="左手手套串口波特率 (默认 115200)")
    parser.add_argument('--left-hand-port', type=str, default=None, help="左手 Inspire 灵巧手串口路径 (RS485/UART)")
    parser.add_argument('--left-hand-baud', type=int, default=DEFAULT_BAUD_INSPIRE, help="左手 Inspire 灵巧手波特率 (默认 115200)")
    parser.add_argument('--calib-left', type=str, default=None, help="左手标定文件路径")

    # 右手配置 (Linker)
    parser.add_argument('--right-glove-port', type=str, default=None, help="右手遥操手套串口设备路径")
    parser.add_argument('--right-glove-baud', type=int, default=DEFAULT_BAUD_GLOVE, help="右手手套串口波特率 (默认 115200)")
    parser.add_argument('--linker-type', type=str, choices=['L6', 'L10', 'L20'], default='L6', help="右手 Linker Hand 机械手型号 (默认: L6)")
    parser.add_argument('--linker-topic', type=str, default=None, help="右手 Linker 控制话题 (默认: /cb_right_hand_control_cmd)")
    parser.add_argument('--right-hand-side', type=str, default='right', help="右手侧别名称 (默认: right)")
    parser.add_argument('--calib-right', type=str, default=None, help="右手标定文件路径")
    parser.add_argument('--rate', type=float, default=30.0, help="右手 ROS 2 控制发送频率 Hz (默认 30)")
    parser.add_argument('--auto-start', action='store_true', help="自动使用现有标定直接启动遥操，跳过菜单交互")

    args, ros_remaining = parser.parse_known_args()

    print("=" * 66)
    print("      双手协同遥操控制系统 (Dual Hand Teleoperation)")
    print(f"      运行模式: {args.mode.upper()}  |  手套策略: {'单手套共享' if args.single_glove else '双独立手套'}")
    print("=" * 66)

    # 1. 检查运行模式与组件需求
    need_left = args.mode in ['dual', 'left']
    need_right = args.mode in ['dual', 'right']

    if need_right and not HAS_ROS2:
        print("❌ 错误: 未检测到 ROS 2 环境，无法启动右手 Linker Hand 控制节点！")
        print("💡 请先执行: source /opt/ros/<distro>/setup.bash 并安装相应依赖。")
        sys.exit(1)

    # 2. 串口分配与选择
    used_ports = set()
    left_glove_port = None
    left_hand_port = None
    right_glove_port = None

    if need_left:
        # 左手手套
        if args.left_glove_port:
            left_glove_port = args.left_glove_port
        else:
            left_glove_port = choose_serial_port("左手遥操手套", exclude_ports=used_ports)
        used_ports.add(left_glove_port)

        # 左手灵巧手 (Inspire)
        if args.left_hand_port:
            left_hand_port = args.left_hand_port
        else:
            left_hand_port = choose_serial_port("左手 Inspire 灵巧手 (RS485)", exclude_ports=used_ports)
        used_ports.add(left_hand_port)

    if need_right:
        if args.single_glove and need_left:
            print(f"🔗 [单手套模式] 右手 Linker 复用左手手套串口: {left_glove_port}")
            right_glove_port = left_glove_port
        else:
            if args.right_glove_port:
                right_glove_port = args.right_glove_port
            else:
                right_glove_port = choose_serial_port("右手遥操手套", exclude_ports=used_ports)
            used_ports.add(right_glove_port)

    # 3. 启动手套读取器
    left_glove_reader = None
    right_glove_reader = None

    if need_left:
        left_glove_reader = GloveReader("左手", left_glove_port, args.left_glove_baud)
        left_glove_reader.start()

    if need_right:
        if args.single_glove and need_left:
            right_glove_reader = left_glove_reader
        else:
            right_glove_reader = GloveReader("右手", right_glove_port, args.right_glove_baud)
            right_glove_reader.start()

    time.sleep(0.5)

    # 4. 标定参数管理
    left_calib_path = CalibrationManager.find_calib_file(args.calib_left, LEFT_CALIB_CANDIDATES)
    right_calib_path = CalibrationManager.find_calib_file(args.calib_right, RIGHT_CALIB_CANDIDATES)

    left_calib_data = CalibrationManager.load_calib_data(left_calib_path) if need_left else None
    right_calib_data = CalibrationManager.load_calib_data(right_calib_path) if need_right else None

    print("\n" + "-" * 56)
    print("标定参数状态检测:")
    if need_left:
        st = f"✅ 已就绪 ({left_calib_path})" if left_calib_data else "⚠️ 未找到 (需要标定)"
        print(f"  - 左手标定: {st}")
    if need_right:
        st = f"✅ 已就绪 ({right_calib_path})" if right_calib_data else "⚠️ 未找到 (需要标定)"
        print(f"  - 右手标定: {st}")
    print("-" * 56)

    # 交互式选择标定或直接启动
    must_calibrate = (need_left and left_calib_data is None) or (need_right and right_calib_data is None)
    if must_calibrate:
        print("⚠️ 检测到缺少必要的手套标定文件，必须先执行物理标定！")

    print("\n请选择操作模式：")
    if need_left and need_right and not args.single_glove:
        print("  [C]  双手全局标定：同时标定左右两只手套")
    if need_left:
        print("  [CL] 左手全局标定：重新标定左手手套全部通道")
        print("  [TL] 左手拇指标定：单独精细标定左手大拇指 (ADC 0~3)")
    if need_right:
        print("  [CR] 右手全局标定：重新标定右手手套全部通道")
        print("  [TR] 右手拇指标定：单独精细标定右手大拇指 (ADC 0~3)")
    print("  [Enter] 直接启动遥操 (使用已有标定参数)")

    if args.auto_start:
        if must_calibrate:
            print("⚠️ --auto-start 指定但缺少必要标定数据，进入交互标定模式...")
        else:
            print("🚀 --auto-start 启用: 自动加载历史标定参数并直接启动遥操！")
            time.sleep(0.5)

    while True:
        try:
            if args.auto_start and not must_calibrate:
                break
            choice = input("\n请输入选项 (默认 Enter 直接启动): ").strip().lower()
            if not choice:
                if must_calibrate:
                    print("❌ 当前缺少标定数据，不能直接启动，请先执行标定选项。")
                    continue
                break

            if choice == 'c' and need_left and need_right and not args.single_glove:
                res = CalibrationManager.run_calibration(
                    [left_glove_reader, right_glove_reader],
                    [left_calib_path, right_calib_path],
                    ["左手", "右手"]
                )
                left_calib_data, right_calib_data = res[0], res[1]
                break
            elif choice == 'cl' and need_left:
                left_calib_data = CalibrationManager.run_calibration(
                    [left_glove_reader], [left_calib_path], ["左手"]
                )[0]
                break
            elif choice == 'tl' and need_left:
                left_calib_data = CalibrationManager.run_thumb_calibration(
                    left_glove_reader, left_calib_data, left_calib_path, "左手"
                )
                break
            elif choice == 'cr' and need_right:
                right_calib_data = CalibrationManager.run_calibration(
                    [right_glove_reader], [right_calib_path], ["右手"]
                )[0]
                break
            elif choice == 'tr' and need_right:
                right_calib_data = CalibrationManager.run_thumb_calibration(
                    right_glove_reader, right_calib_data, right_calib_path, "右手"
                )
                break
            else:
                print("❌ 无效的输入选项，请重新输入。")
        except (KeyboardInterrupt, EOFError):
            print("\n🛑 退出程序。")
            if left_glove_reader: left_glove_reader.stop()
            if right_glove_reader and right_glove_reader != left_glove_reader: right_glove_reader.stop()
            sys.exit(0)

    # 5. 初始化 ROS 2 节点 (支持双手同时或分别发布话题供数字孪生 MuJoCo 与物理驱动接收)
    linker_node = None
    ros_thread = None
    if HAS_ROS2 and (need_right or need_left):
        rclpy.init(args=ros_remaining)
        dummy_calib = {"calib_min": [0]*20, "calib_max": [4095]*20}
        linker_node = LinkerHandTeleopNode(
            glove_reader=right_glove_reader if need_right else left_glove_reader,
            calib_data=right_calib_data if need_right else dummy_calib,
            hand_side=args.right_hand_side,
            linker_type=args.linker_type,
            topic_override=args.linker_topic,
            rate_hz=args.rate
        )
        if not need_right:
            linker_node.destroy_timer(linker_node.timer)
        raw_gloves = {}
        if need_left:
            raw_gloves['left'] = left_glove_reader
        if need_right:
            raw_gloves['right'] = right_glove_reader
        GloveRawPublisher(linker_node, raw_gloves, lambda ch: raw_gloves[ch].crc_err_count)
        ros_thread = threading.Thread(target=spin_monitored, args=(rclpy, linker_node), daemon=True, name="ROS2-Spin")
        ros_thread.start()

    # 6. 初始化左手 Inspire 控制器 (硬件串口直连 + 仿真话题自动同步)
    inspire_ctrl = None
    if need_left:
        inspire_ctrl = InspireHandController(
            hand_port=left_hand_port,
            glove_reader=left_glove_reader,
            calib_data=left_calib_data,
            baudrate=args.left_hand_baud,
            ros_pub=linker_node.left_pub if linker_node else None
        )
        try:
            inspire_ctrl.connect()
            inspire_ctrl.init_hand()
            inspire_ctrl.start()
        except Exception:
            inspire_ctrl.stop()
            for reader in {left_glove_reader, right_glove_reader} - {None}:
                reader.stop()
            if linker_node:
                rclpy.shutdown()
            raise

    # 6. 主事件循环与联合状态仪表盘刷新
    print("\n" + "=" * 66)
    print("🚀 双手遥操系统监控已启动；链路状态见告警，设备执行尚未确认。 (按 Ctrl+C 安全退出)")
    print("=" * 66)

    stop_event = threading.Event()

    def signal_handler(signum, frame):
        stop_event.set()

    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    monitor = TeleopHealthMonitor(
        [(name, glove) for name, glove in [
            ('左手', left_glove_reader), ('右手', right_glove_reader)] if glove is not None],
        inspire_ctrl, linker_node, ros_thread, need_right)
    try:
        while not stop_event.is_set():
            monitor.poll()
            parts = []

            # 左手 Inspire 状态
            if need_left and inspire_ctrl:
                l_conn = "🟢" if left_glove_reader.is_connected() else "🔴断线"
                l_angles = inspire_ctrl.target_angles
                l_str = f"🖐️ [左-Inspire {l_conn}] " + "|".join([f"{a:4d}" for a in l_angles])
                parts.append(l_str + ' 手套输入 | ' + inspire_ctrl.output_status())

            # 右手 Linker 状态
            if need_right and linker_node:
                r_conn = "🟢" if right_glove_reader.is_connected() else "🔴断线"
                r_angles = linker_node.target_angles
                lat = right_glove_reader.latency_ms
                r_str = f"🖐️ [右-Linker {r_conn}] " + "|".join([f"{a:3d}" for a in r_angles]) + f" ({lat:+4.1f}ms)"
                parts.append(r_str + f' 手套输入 | 目标角度 发布次数:{linker_node.publish_successes} 设备接收/运动:未知')

            sys.stdout.write("\r" + " ｜ ".join(parts) + "   ")
            sys.stdout.flush()
            time.sleep(0.04)

    except KeyboardInterrupt:
        pass
    finally:
        print("\n\n🛑 正在停止遥操系统并保持当前姿态，断开连接...")
        if inspire_ctrl:
            inspire_ctrl.stop()
        if linker_node:
            linker_node.destroy_node()
        if HAS_ROS2 and rclpy.ok():
            rclpy.shutdown()
        if left_glove_reader:
            left_glove_reader.stop()
        if right_glove_reader and right_glove_reader != left_glove_reader:
            right_glove_reader.stop()
        print("✅ 系统已安全退出。")
        sys.exit(0)


if __name__ == '__main__':
    main()
