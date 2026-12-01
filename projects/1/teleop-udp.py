#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
双手协同遥操控制程序 (UDP 网络直连 / Dual Hand Teleoperation via UDP)
================================================================================
整合功能：
  - 左手遥操 (Left Hand):
      * 遥操手套: UDP 无线网络广播 @ 8080 端口 (52字节工业级二进制遥测帧，CRC16/CCITT)
      * 灵巧手: Inspire (因思培) 6电缸灵巧手，RS485/UART 串口二进制协议直连控制 (0-1000 行程)
      * 原理来源: inspire_hand_485_ros2/inspire_hand/src/scripts/teleop-udp.py
  - 右手遥操 (Right Hand):
      * 遥操手套: UDP 无线网络广播 @ 8080 端口 (52字节工业级二进制遥测帧，CRC16/CCITT)
      * 灵巧手: Linker Hand (凌客手)，ROS 2 话题驱动 (/cb_right_hand_control_cmd, 0-255 行程)
      * 原理来源: linker-hand/linker_hand_ros2_sdk/scripts/teleop/teleop-udp.py
  - 核心辨别机制:
      * 统一监听同一个 UDP 服务端端口 (默认 8080)
      * 通过解析数据帧第 2~3 字节的【设备 ID (dev_id)】自动识别分流左右手套数据:
          - dev_id == 1 (默认): 归属左手手套 -> 控制左手 Inspire 灵巧手
          - dev_id == 2 (默认): 归属右手手套 -> 控制右手 Linker 灵巧手
          - 支持命令行动态指定 --left-dev-id 和 --right-dev-id
          - 支持单手套模式 (--single-glove) 将单只手套数据同时镜像分发给左右双手
================================================================================
"""

import os
import sys
import time
import json
import struct
import socket
import argparse
import threading
import signal
from collections import deque

import serial
import serial.tools.list_ports

from motion_smooth import JointSmoother
from teleop_perf import PerformanceStats

PERF = PerformanceStats()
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
DEFAULT_UDP_HOST = "0.0.0.0"
DEFAULT_UDP_PORT = 8080

DEFAULT_LEFT_DEV_ID = 1
DEFAULT_RIGHT_DEV_ID = 2

FRAME_HEADER = b"\x55\xAA"       # 52 字节遥测帧头 0x55, 0xAA
FRAME_LENGTH = 52                # 定长 52 字节 (SensorPacket_t)
ADC_COUNT = 20                   # 20 路采集通道

DEFAULT_BAUD_INSPIRE = 115200

# 标定文件候选路径（优先当前目录，回退至子仓库已有标定）
LEFT_CALIB_CANDIDATES = [
    "hand_calibration_udp_left.json",
    "inspire_hand_485_ros2/hand_calibration.json",
    "hand_calibration_left.json",
    "inspire_hand_485_ros2/hand_calibration_wifi.json",
    "hand_calibration.json"
]

RIGHT_CALIB_CANDIDATES = [
    "hand_calibration_udp_right.json",
    "linker-hand/linker_hand_ros2_sdk/hand_calibration_udp.json",
    "linker-hand/linker_hand_ros2_sdk/hand_calibration_dual.json",
    "linker-hand/linker_hand_ros2_sdk/scripts/teleop/hand_calibration_udp.json",
    "hand_calibration_right.json"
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
# 单手套状态机 (GloveChannelState)
# ==============================================================================
class GloveChannelState:
    """
    维护单只手套的数据缓存、状态监控与抗温漂时钟估计。
    """
    def __init__(self, name: str, expected_dev_id: int):
        self.name = name
        self.expected_dev_id = expected_dev_id
        
        self.adc_values = [0.0] * ADC_COUNT
        self.dev_id = expected_dev_id
        self.frame_seq = 0
        self.timestamp_ms = 0
        self.latest_packet_time = 0.0
        self.last_rx_tick = 0.0
        self.latency_ms = 0.0
        self.rx_count = 0
        
        self.stm32_base_time = None
        self.host_base_time = None
        self.lock = threading.Lock()
        self.received_ns = 0
        self.updated_ns = 0
        self.previous_input = None
        self.previous_arrival_ns = None
        self.last_consumed_count = None

        # === 增强全链路延迟与微观时序可观测性队列 ===
        self.history_lock = threading.Lock()
        self.history_records = deque(maxlen=2500)  # 最近 2500 帧 (~60秒) 详细链路与时序指标
        self.stats = {
            "total_frames": 0,
            "lost_packets": 0,
            "mcu_stalls": 0,
            "link_delays": 0,
            "link_bursts": 0,
            "last_delta_mcu": 25.0,
            "last_delta_pc": 25.0,
            "last_jitter": 0.0,
            "last_latency_est": 0.0,
            "last_seq": 0,
        }
        self.latest_target_angles = [0] * 6

    def update(self, dev_id: int, seq: int, ts_ms: int, adc_raw: tuple, now: float, received_ns=None):
        received_ns = time.perf_counter_ns() if received_ns is None else received_ns
        prefix = self.name + '.input'
        reset_sequence = False

        delta_mcu_ms = 25.0
        delta_pc_ms = 25.0
        queue_jitter_ms = 0.0
        delta_seq = 1
        is_lost = False
        is_gap = False
        is_burst = False
        is_mcu_stall = False

        if self.previous_arrival_ns is not None:
            delta_pc_ms = (received_ns - self.previous_arrival_ns) / 1e6
            PERF.observe(prefix + '.arrival_interval_ms', delta_pc_ms)
            if delta_pc_ms > 40.0:
                is_gap = True
                self.stats["link_delays"] += 1
            elif delta_pc_ms < 3.0:
                is_burst = True
                self.stats["link_bursts"] += 1

        self.previous_arrival_ns = received_ns

        if self.previous_input is not None:
            prev_id, prev_seq, prev_ts = self.previous_input
            if dev_id != prev_id:
                PERF.increment(prefix + '.source_changed')
            elif ts_ms < prev_ts and not (prev_ts > 0xF0000000 and ts_ms < 0x0FFFFFFF):
                PERF.increment(prefix + '.timestamp_regression_or_restart')
                reset_sequence = seq == 0
            else:
                delta = (seq - prev_seq) & 0xFFFF
                delta_seq = delta
                if delta == 0:
                    PERF.increment(prefix + '.duplicate')
                elif delta < 0x8000:
                    if delta > 1:
                        is_lost = True
                        self.stats["lost_packets"] += (delta - 1)
                        PERF.increment(prefix + '.observed_missing', delta - 1)
                else:
                    PERF.increment(prefix + '.out_of_order')

                # MCU 硬件毫秒时钟增量 (处理 32 位溢出回环)
                if ts_ms >= prev_ts:
                    delta_mcu_ms = float(ts_ms - prev_ts)
                else:
                    delta_mcu_ms = float(ts_ms + (0xFFFFFFFF - prev_ts) + 1)

                if delta_mcu_ms > 40.0:
                    is_mcu_stall = True
                    self.stats["mcu_stalls"] += 1

                queue_jitter_ms = delta_pc_ms - delta_mcu_ms

        # 保存前进基准，避免乱序帧导致下一帧被重复计为缺帧。
        if (self.previous_input is None or dev_id != self.previous_input[0]
                or reset_sequence or 0 < ((seq - self.previous_input[1]) & 0xFFFF) < 0x8000):
            self.previous_input = (dev_id, seq, ts_ms)

        with self.lock:
            self.received_ns = received_ns
            self.updated_ns = time.perf_counter_ns()
            self.dev_id = dev_id
            self.frame_seq = seq
            self.timestamp_ms = ts_ms
            self.adc_values = [float(v) for v in adc_raw]
            self.latest_packet_time = now
            self.rx_count += 1
            self.last_rx_tick = time.monotonic()

            # 晶振抗漂移时钟自适应估计
            if self.stm32_base_time is None or ts_ms < self.stm32_base_time:
                self.stm32_base_time = ts_ms
                self.host_base_time = now
                self.latency_ms = 0.0
            else:
                expected = self.host_base_time + (ts_ms - self.stm32_base_time) / 1000.0
                drift = now - expected
                if abs(drift) > 2.0:
                    self.stm32_base_time = ts_ms
                    self.host_base_time = now
                    self.latency_ms = 0.0
                else:
                    self.host_base_time += drift * 0.001
                    self.latency_ms = drift * 1000.0

        # 记录链路指标
        self.stats["total_frames"] += 1
        self.stats["last_delta_mcu"] = delta_mcu_ms
        self.stats["last_delta_pc"] = delta_pc_ms
        self.stats["last_jitter"] = queue_jitter_ms
        self.stats["last_latency_est"] = self.latency_ms
        self.stats["last_seq"] = seq

        record = {
            "t_host": now,
            "received_ns": received_ns,
            "seq": seq,
            "delta_seq": delta_seq,
            "ts_ms": ts_ms,
            "delta_mcu_ms": delta_mcu_ms,
            "delta_pc_ms": delta_pc_ms,
            "queue_jitter_ms": queue_jitter_ms,
            "latency_est_ms": self.latency_ms,
            "is_gap": is_gap,
            "is_burst": is_burst,
            "is_lost": is_lost,
            "is_mcu_stall": is_mcu_stall,
            "target_angles": list(self.latest_target_angles)
        }
        with self.history_lock:
            self.history_records.append(record)

    def is_connected(self) -> bool:
        return bool(self.last_rx_tick) and time.monotonic() - self.last_rx_tick < 0.5

    def get_adc_values(self):
        with self.lock:
            return list(self.adc_values)

    def control_snapshot(self):
        start = time.perf_counter_ns()
        with self.lock:
            snapshot = (list(self.adc_values), self.received_ns, self.updated_ns,
                        self.dev_id, self.frame_seq, self.latest_packet_time, self.rx_count)
        PERF.elapsed(self.name + '.snapshot_ms', start)
        count = snapshot[-1]
        if self.last_consumed_count is not None:
            delta = count - self.last_consumed_count
            PERF.increment(self.name + '.input_reused' if delta == 0 else self.name + '.input_overwritten',
                           1 if delta == 0 else max(0, delta - 1))
        self.last_consumed_count = count
        if snapshot[1]:
            PERF.elapsed(self.name + '.input_age_ms', snapshot[1])
            PERF.elapsed(self.name + '.cache_wait_ms', snapshot[2])
        return snapshot


# ==============================================================================
# UDP 数据接收与多手套设备 ID 智能分流器 (UdpDemuxServer)
# ==============================================================================
class UdpDemuxServer:
    """
    单端口 UDP 服务端，根据数据帧中的 dev_id 将数据流解复用分发到左手和右手状态机。
    """
    def __init__(self, host: str, port: int, left_state: GloveChannelState, right_state: GloveChannelState, single_glove: bool = False):
        self.host = host
        self.port = port
        self.left_state = left_state
        self.right_state = right_state
        self.single_glove = single_glove

        self.running = False
        self.thread = None
        self.sock = None

        self.total_frames = 0
        self.crc_err_count = 0
        self.unknown_id_count = 0
        self.active_dev_ids = {}  # 记录活跃设备 ID: dev_id -> (last_time, count, addr)

    def start(self):
        self.running = True
        self.thread = threading.Thread(target=self._worker, daemon=True, name="UDP-Demux")
        self.thread.start()

    def stop(self):
        self.running = False
        if self.sock:
            try:
                self.sock.close()
            except Exception:
                pass
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=1.0)

    def _worker(self):
        try:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.sock.bind((self.host, self.port))
            self.sock.settimeout(0.5)
            print(f"✅ [UDP 服务端] 正在监听 {self.host}:{self.port} ...")
            print(f"📡 [设备ID 分流规则] 左手手套 ID: {self.left_state.expected_dev_id} | 右手手套 ID: {self.right_state.expected_dev_id} | 单手套共享: {self.single_glove}")
        except Exception as e:
            print(f"❌ [UDP 服务端] 启动失败 ({self.host}:{self.port}): {e}")
            self.running = False
            return

        buffer = bytearray()
        buffer_source = None
        while self.running:
            try:
                data, addr = self.sock.recvfrom(65535)
                received_ns = time.perf_counter_ns()
                received_wall = time.time()
                PERF.increment('udp.datagrams')
                PERF.increment('udp.bytes', len(data))
                if not data:
                    continue
                # 不将不同来源的残帧拼接，保留同来源跨报文兼容能力。
                if buffer and buffer_source != addr:
                    PERF.increment('udp.cross_source_partial_discard')
                    buffer.clear()
                buffer_source = addr
                if len(data) % FRAME_LENGTH:
                    PERF.increment('udp.non_aligned_datagrams')
                buffer.extend(data)

                # 滑动窗口定长 52 字节切帧解析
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
                    with PERF.stage('udp.crc_ms'):
                        calc_crc = calc_crc16_ccitt(candidate[:50])
                        recv_crc = struct.unpack('<H', candidate[50:52])[0]

                    if calc_crc == recv_crc:
                        # CRC 校验成功，提取数据
                        buffer = buffer[FRAME_LENGTH:]
                        self.total_frames += 1
                        
                        with PERF.stage('udp.unpack_ms'):
                            dev_id, seq, ts_ms = struct.unpack('<HHI', candidate[2:10])
                            adc_raw = struct.unpack('<20H', candidate[10:50])
                        PERF.increment('udp.valid_frames')
                        route_start = time.perf_counter_ns()
                        now = received_wall
                        self.active_dev_ids[dev_id] = now

                        # 核心分流逻辑：根据设备 ID (dev_id) 辨别并路由左右手数据
                        if self.single_glove:
                            # 单手套镜像模式：任何有效手套数据均同时分发给左右两手
                            self.left_state.update(dev_id, seq, ts_ms, adc_raw, now, received_ns)
                            self.right_state.update(dev_id, seq, ts_ms, adc_raw, now, received_ns)
                        else:
                            if dev_id == self.left_state.expected_dev_id:
                                self.left_state.update(dev_id, seq, ts_ms, adc_raw, now, received_ns)
                            elif dev_id == self.right_state.expected_dev_id:
                                self.right_state.update(dev_id, seq, ts_ms, adc_raw, now, received_ns)
                            else:
                                self.unknown_id_count += 1
                                PERF.increment('udp.unknown_id')
                        PERF.elapsed('udp.route_update_ms', route_start)
                    else:
                        self.crc_err_count += 1
                        PERF.increment('udp.crc_errors')
                        buffer = buffer[1:]
                PERF.elapsed('udp.datagram_processing_ms', received_ns)

            except socket.timeout:
                continue
            except Exception as e:
                if self.running:
                    print(f"\n⚠️ [UDP 服务端] 网络读取异常: {e}")
                break

        if self.sock:
            try:
                self.sock.close()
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
    def __init__(self, hand_port: str, glove_state: GloveChannelState, calib_data: dict, baudrate: int = DEFAULT_BAUD_INSPIRE, ros_pub=None, ros_state_pub=None):
        self.hand_port = hand_port
        self.perf = PERF
        self.glove = glove_state
        self.calib_min = calib_data["calib_min"]
        self.calib_max = calib_data["calib_max"]
        self.calib_straight = calib_data.get("calib_straight", None)
        self.baudrate = baudrate
        self.ros_pub = ros_pub
        self.ros_state_pub = ros_state_pub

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
            st_val = self.calib_straight[adc_idx] if self.calib_straight else None
            raw[i] = self._compute_raw_angle(
                adc_curr[adc_idx], self.calib_min[adc_idx], self.calib_max[adc_idx], st_val
            )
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

    def _compute_raw_angle(self, adc_val, c_min, c_max, c_straight=None) -> float:
        """根据标定极值安全计算电缸目标行程 (0-1000)，自适应识别伸直基准方向"""
        span = c_max - c_min
        if abs(span) < 20.0:
            return 0.0
        min_adc, max_adc = min(c_min, c_max), max(c_min, c_max)
        clamped_adc = max(min_adc, min(adc_val, max_adc))
        percentage = (clamped_adc - c_min) / span
        percentage = max(0.0, min(1.0, percentage))

        # 若伸直基准靠近 c_min，说明 c_min 为伸直(1000)，c_max 为握拳(0)
        if c_straight is not None and abs(c_straight - c_min) < abs(c_straight - c_max):
            return (1.0 - percentage) * 1000.0
        else:
            return percentage * 1000.0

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
            cycle_start = time.perf_counter_ns()
            PERF.cycle('left', cycle_start, 20.0)
            adc, received_ns, _, dev_id, seq, _, _ = self.glove.control_snapshot()
            with PERF.stage('left.mapping_ms'):
                raw_angles = self._read_raw_angles(adc)
            with PERF.stage('left.smoothing_ms'):
                smoothed = self.smoother.update(raw_angles)
            self.ema_angles = smoothed
            with PERF.stage('left.quantize_ms'):
                target_angles = [max(0, min(1000, int(round(v)))) for v in smoothed]

            self.last_loop_tick = time.monotonic()
            self.target_angles = list(target_angles)
            self.glove.latest_target_angles = list(target_angles)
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
                    if received_ns:
                        PERF.elapsed('left.receive_to_write_ms', received_ns, self.last_write_ns)
            else:
                PERF.increment('left.virtual_cycles' if self.is_virtual else 'left.deadzone_skips')

            # 周期读取 Inspire 实际位置并发布到 /cb_left_hand_state
            if not self.is_virtual:
                act_angles = self._read_actual_angles(1)
                if act_angles and self.ros_state_pub is not None:
                    try:
                        s_msg = JointState()
                        s_msg.header = Header()
                        s_msg.header.stamp = RosTime(sec=int(time.time()), nanosec=int((time.time() % 1) * 1e9))
                        s_msg.name = [f'actuator_{i}' for i in range(6)]
                        s_msg.position = [float(v) for v in act_angles]
                        s_msg.velocity = [0.0] * 6
                        s_msg.effort = [0.0] * 6
                        self.ros_state_pub.publish(s_msg)
                    except Exception as exc:
                        self.health_events.check("左手ROS状态发布", False, repr(exc))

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
                    with PERF.stage('left.ros_publish_ms'):
                        self.ros_pub.publish(msg)
                    PERF.increment('left.ros_published')
                    if received_ns:
                        PERF.elapsed('left.receive_to_ros_ms', received_ns)
                    self.last_publish_ok = time.monotonic()
                    self.publish_successes += 1
                    self.health_events.check("左手ROS发布", True, "本机发布完成，执行未知")
                except Exception as exc:
                    self.health_events.check("左手ROS发布", False, repr(exc))

            PERF.elapsed('left.work_ms', cycle_start)
            if time.perf_counter_ns() - cycle_start > 20_000_000:
                PERF.increment('left.work_over_budget')
            time.sleep(0.02)  # 实际周期包含工作耗时；由 period_ms 单独观测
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
        def __init__(self, glove_state: GloveChannelState, calib_data: dict, hand_side: str = 'right',
                     linker_type: str = 'L6', topic_override: str = None, rate_hz: float = 30.0):
            super().__init__('teleop_linker_hand_udp')
            self.glove = glove_state
            self.calib_min = calib_data["calib_min"]
            self.calib_max = calib_data["calib_max"]
            self.calib_straight = calib_data.get("calib_straight", None)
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
            self.left_state_pub = self.create_publisher(JointState, '/cb_left_hand_state', reliable_qos)
            self.get_logger().info(f'📢 [右手-Linker] 已绑定控制指令话题: {topic_name} (型号: {linker_type})')
            self.get_logger().info('📢 [左手-Inspire] 已绑定控制指令话题: /cb_left_hand_control_cmd')
            self.get_logger().info('📢 [左手-Inspire] 已绑定实际状态话题: /cb_left_hand_state')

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

        def _read_raw_angles(self, curr_adc=None):
            if curr_adc is None:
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
                        st_val = self.calib_straight[adc_idx] if self.calib_straight else None
                        if st_val is not None and abs(st_val - c_min) < abs(st_val - c_max):
                            angle = (1.0 - percentage) * 255.0
                        else:
                            angle = (1.0 - percentage) * 255.0

                raw[i] = angle
            return raw

        def timer_callback(self):
            cycle_start = time.perf_counter_ns()
            PERF.cycle('right', cycle_start, 1000.0 / self.monitor_rate_hz)
            adc, received_ns, _, dev_id, seq, packet_time, _ = self.glove.control_snapshot()
            with PERF.stage('right.mapping_ms'):
                raw = self._read_raw_angles(adc)
            with PERF.stage('right.smoothing_ms'):
                smoothed = self.smoother.update(raw)
            num_joints = len(self.hand_map)
            target = [max(0, min(255, int(round(v)))) for v in smoothed]
            self.target_angles = target
            self.glove.latest_target_angles = list(target)

            # 发布 ROS 2 JointState
            msg = JointState()
            msg.header = Header()
            ts = packet_time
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
            with PERF.stage('right.ros_publish_ms'):
                self.pub.publish(msg)
            PERF.increment('right.ros_published')
            if received_ns:
                PERF.elapsed('right.receive_to_ros_ms', received_ns)
            PERF.elapsed('right.work_ms', cycle_start)
            if time.perf_counter_ns() - cycle_start > 1e9 / self.monitor_rate_hz:
                PERF.increment('right.work_over_budget')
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
    通过 GloveChannelState 独立提取对应设备 ID 的手套采样数据。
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
    def capture_average(glove_states: list, samples=50, delay=0.01):
        accumulators = [[0.0] * ADC_COUNT for _ in glove_states]
        for _ in range(samples):
            for idx, g in enumerate(glove_states):
                vals = g.get_adc_values()
                for i in range(ADC_COUNT):
                    accumulators[idx][i] += vals[i]
            time.sleep(delay)
        return [[round(v / samples, 2) for v in acc] for acc in accumulators]

    @classmethod
    def run_calibration(cls, gloves: list, save_files: list, hand_labels: list):
        print("\n" + "="*60)
        print("  开始 UDP 手套物理标定模式 (基于设备ID区分左右手)")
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
                    st = "🟢" if g.is_connected() else "🔴未连"
                    thumb = f"拇[侧:{vals[0]:4d} 屈:{vals[1]:4d}]"
                    fingers = f"根[食:{vals[5]:4d} 中:{vals[9]:4d} 无:{vals[13]:4d} 小:{vals[17]:4d}]"
                    lines.append(f"[{hand_labels[idx]} ID:{g.expected_dev_id} {st}] {thumb} {fingers}")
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
                print(f"🎉 [{hand_labels[g_idx]} ID:{glove.expected_dev_id}] 标定成功！数据已保存至: {save_path}")
            except Exception as e:
                print(f"❌ 标定文件保存失败 ({save_path}): {e}")
            results.append(calib_data)

        return results

    @classmethod
    def run_thumb_calibration(cls, glove: GloveChannelState, existing_calib: dict, save_file: str, label: str):
        if existing_calib is None or "calib_min" not in existing_calib:
            existing_calib = {
                "calib_min": [0.0] * ADC_COUNT,
                "calib_max": [0.0] * ADC_COUNT,
                "calib_straight": [0.0] * ADC_COUNT
            }
        print("\n" + "="*50)
        print(f"🔍 进入【{label}大拇指专属】精细标定模式 (ADC 0~3, 设备ID: {glove.expected_dev_id})")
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
                st = "🟢" if glove.is_connected() else "🔴未连"
                sys.stdout.write(
                    f"\r⏳ [{label} ID:{glove.expected_dev_id} {st}] 实时观测 -> 侧摆(ADC 0): {vals[0]:4d} | "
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
            print(f"🎉 [{label} ID:{glove.expected_dev_id}] 大拇指精细标定完成！已保存至: {save_file}")
        except Exception as e:
            print(f"❌ 标定保存失败: {e}")
        return existing_calib


# ==============================================================================
# 串口交互选择工具
# ==============================================================================
def choose_serial_port(prompt_msg: str) -> str:
    """列出可用串口，并支持交互式序号选择或直接输入设备路径"""
    all_ports = list(serial.tools.list_ports.comports())
    priority_ports = [p for p in all_ports if any(k in p.device for k in ['USB', 'ACM'])]
    candidate_ports = priority_ports if priority_ports else all_ports

    print(f"\n==== 可用串口列表 ({prompt_msg}) ====")
    if not candidate_ports:
        print("⚠️ 未自动检测到可用的 USB 转串口设备。")
    else:
        for idx, p in enumerate(candidate_ports):
            print(f"  [{idx}] {p.device}  -  {p.description}")

    print("  提示: 可直接输入对应序号，或手动键入设备路径 (例如: /dev/ttyUSB1)")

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
        description="双手协同遥操控制程序 (UDP 网络直连模式，基于设备ID自动辨别左右手套)",
        formatter_class=argparse.RawTextHelpFormatter
    )
    parser.add_argument('--mode', type=str, choices=['dual', 'left', 'right'], default='dual',
                        help="运行模式:\n  dual: 双手遥操 (默认)\n  left: 仅左手 Inspire 灵巧手\n  right: 仅右手 Linker Hand")
    parser.add_argument('--host', type=str, default=DEFAULT_UDP_HOST, help=f"UDP 监听地址 (默认: {DEFAULT_UDP_HOST})")
    parser.add_argument('--port', type=int, default=DEFAULT_UDP_PORT, help=f"UDP 监听端口 (默认: {DEFAULT_UDP_PORT})")
    
    # 设备 ID 配置
    parser.add_argument('--left-dev-id', type=int, default=DEFAULT_LEFT_DEV_ID,
                        help=f"左手遥操手套设备 ID (默认: {DEFAULT_LEFT_DEV_ID})")
    parser.add_argument('--right-dev-id', type=int, default=DEFAULT_RIGHT_DEV_ID,
                        help=f"右手遥操手套设备 ID (默认: {DEFAULT_RIGHT_DEV_ID})")
    parser.add_argument('--single-glove', action='store_true',
                        help="单手套模式: 不论收到哪只手套的数据，均同时镜像驱动左右双手")

    # 左手配置 (Inspire)
    parser.add_argument('--left-hand-port', type=str, default=None, help="左手 Inspire 灵巧手串口路径 (RS485/UART)")
    parser.add_argument('--left-hand-baud', type=int, default=DEFAULT_BAUD_INSPIRE, help="左手 Inspire 灵巧手波特率 (默认 115200)")
    parser.add_argument('--calib-left', type=str, default=None, help="左手标定文件路径")

    # 右手配置 (Linker)
    parser.add_argument('--linker-type', type=str, choices=['L6', 'L10', 'L20'], default='L6', help="右手 Linker Hand 机械手型号 (默认: L6)")
    parser.add_argument('--linker-topic', type=str, default=None, help="右手 Linker 控制话题 (默认: /cb_right_hand_control_cmd)")
    parser.add_argument('--right-hand-side', type=str, default='right', help="右手侧别名称 (默认: right)")
    parser.add_argument('--calib-right', type=str, default=None, help="右手标定文件路径")
    parser.add_argument('--rate', type=float, default=30.0, help="右手 ROS 2 控制发送频率 Hz (默认 30)")
    parser.add_argument('--auto-start', action='store_true', help="自动使用现有标定直接启动遥操，跳过菜单交互")
    parser.add_argument('--plot', '--gui', action='store_true', dest='plot',
                        help="启动全链路延迟与动作示波器可视化仪表盘 (GUI 模式)")
    parser.add_argument('--wifi-iface', type=str, default='wlo1',
                        help="无线网卡接口名称 (用于空口质量监控，默认: wlo1)")

    args, ros_remaining = parser.parse_known_args()

    print("=" * 70)
    print("      双手协同遥操控制系统 (Dual Hand Teleoperation - UDP Mode)")
    print(f"      网络监听: {args.host}:{args.port}  |  运行模式: {args.mode.upper()}")
    print(f"      设备ID映射: 左手手套 ID={args.left_dev_id} | 右手手套 ID={args.right_dev_id} | 单手套共享: {args.single_glove}")
    print("=" * 70)

    need_left = args.mode in ['dual', 'left']
    need_right = args.mode in ['dual', 'right']

    if need_right and not HAS_ROS2:
        print("❌ 错误: 未检测到 ROS 2 环境，无法启动右手 Linker Hand 控制节点！")
        print("💡 请先执行: source /opt/ros/<distro>/setup.bash 并安装相应依赖。")
        sys.exit(1)

    # 1. 串口配置 (左手 Inspire 灵巧手直连)
    left_hand_port = None
    if need_left:
        if args.left_hand_port:
            left_hand_port = args.left_hand_port
        else:
            left_hand_port = choose_serial_port("左手 Inspire 灵巧手 (RS485)")

    # 2. 建立手套数据通道与 UDP 分流服务端
    left_glove_state = GloveChannelState("左手", args.left_dev_id)
    right_glove_state = GloveChannelState("右手", args.right_dev_id)

    udp_server = UdpDemuxServer(
        host=args.host,
        port=args.port,
        left_state=left_glove_state,
        right_state=right_glove_state,
        single_glove=args.single_glove
    )
    udp_server.start()

    print("\n⏳ 正在侦听 UDP 数据流，等待手套首帧接入...")
    t_wait = time.time()
    while time.time() - t_wait < 3.0:
        if (need_left and left_glove_state.is_connected()) or (need_right and right_glove_state.is_connected()):
            break
        time.sleep(0.1)

    # 3. 标定参数管理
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

    must_calibrate = (need_left and left_calib_data is None) or (need_right and right_calib_data is None)
    if must_calibrate:
        print("⚠️ 检测到缺少必要的手套标定文件，必须先执行物理标定！")

    print("\n请选择操作模式：")
    if need_left and need_right and not args.single_glove:
        print("  [C]  双手全局标定：同时标定左右两只手套 (自动按设备ID保存)")
    if need_left:
        print(f"  [CL] 左手全局标定：重新标定左手手套全部通道 (设备ID: {args.left_dev_id})")
        print(f"  [TL] 左手拇指标定：单独精细标定左手大拇指 (设备ID: {args.left_dev_id})")
    if need_right:
        print(f"  [CR] 右手全局标定：重新标定右手手套全部通道 (设备ID: {args.right_dev_id})")
        print(f"  [TR] 右手拇指标定：单独精细标定右手大拇指 (设备ID: {args.right_dev_id})")
    print("  [Enter] 直接启动遥操 (使用已有标定参数)")

    if args.auto_start or args.plot:
        if must_calibrate:
            print("⚠️ 缺少必要标定数据，进入交互标定模式...")
        else:
            print(f"🚀 {'--plot' if args.plot else '--auto-start'} 启用: 自动加载历史标定参数并直接启动遥操！")
            time.sleep(0.5)

    while True:
        try:
            if (args.auto_start or args.plot) and not must_calibrate:
                break
            choice = input("\n请输入选项 (默认 Enter 直接启动): ").strip().lower()
            if not choice:
                if must_calibrate:
                    print("❌ 当前缺少标定数据，不能直接启动，请先执行标定选项。")
                    continue
                break

            if choice == 'c' and need_left and need_right and not args.single_glove:
                res = CalibrationManager.run_calibration(
                    [left_glove_state, right_glove_state],
                    [left_calib_path, right_calib_path],
                    ["左手", "右手"]
                )
                left_calib_data, right_calib_data = res[0], res[1]
                break
            elif choice == 'cl' and need_left:
                left_calib_data = CalibrationManager.run_calibration(
                    [left_glove_state], [left_calib_path], ["左手"]
                )[0]
                break
            elif choice == 'tl' and need_left:
                left_calib_data = CalibrationManager.run_thumb_calibration(
                    left_glove_state, left_calib_data, left_calib_path, "左手"
                )
                break
            elif choice == 'cr' and need_right:
                right_calib_data = CalibrationManager.run_calibration(
                    [right_glove_state], [right_calib_path], ["右手"]
                )[0]
                break
            elif choice == 'tr' and need_right:
                right_calib_data = CalibrationManager.run_thumb_calibration(
                    right_glove_state, right_calib_data, right_calib_path, "右手"
                )
                break
            else:
                print("❌ 无效的输入选项，请重新输入。")
        except (KeyboardInterrupt, EOFError):
            print("\n🛑 退出程序。")
            udp_server.stop()
            sys.exit(0)

    # 4. 初始化 ROS 2 节点 (支持双手同时或分别发布话题供数字孪生 MuJoCo 与物理驱动接收)
    linker_node = None
    ros_thread = None
    if HAS_ROS2 and (need_right or need_left):
        rclpy.init(args=ros_remaining)
        dummy_calib = {"calib_min": [0]*20, "calib_max": [4095]*20}
        linker_node = LinkerHandTeleopNode(
            glove_state=right_glove_state if need_right else left_glove_state,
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
            raw_gloves['left'] = left_glove_state
        if need_right:
            raw_gloves['right'] = right_glove_state
        GloveRawPublisher(linker_node, raw_gloves, lambda ch: udp_server.crc_err_count)
        ros_thread = threading.Thread(target=spin_monitored, args=(rclpy, linker_node), daemon=True, name="ROS2-Spin")
        ros_thread.start()

    # 5. 初始化左手 Inspire 控制器 (硬件串口直连 + 仿真话题自动同步)
    inspire_ctrl = None
    if need_left:
        inspire_ctrl = InspireHandController(
            hand_port=left_hand_port,
            glove_state=left_glove_state,
            calib_data=left_calib_data,
            baudrate=args.left_hand_baud,
            ros_pub=linker_node.left_pub if linker_node else None,
            ros_state_pub=linker_node.left_state_pub if linker_node else None
        )
        try:
            inspire_ctrl.connect()
            inspire_ctrl.init_hand()
            inspire_ctrl.start()
        except Exception:
            inspire_ctrl.stop()
            udp_server.stop()
            if linker_node:
                rclpy.shutdown()
            raise

    # 5. 主事件循环与仪表盘刷新
    print("\n" + "=" * 70)
    print("🚀 双手遥操系统 (UDP 模式) 监控已启动；链路状态见告警，设备执行尚未确认。 (按 Ctrl+C 安全退出)")
    print("=" * 70)

    stop_event = threading.Event()

    def signal_handler(signum, frame):
        stop_event.set()

    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    monitor = TeleopHealthMonitor(
        [(name, glove) for name, glove, enabled in [
            ('左手', left_glove_state, need_left), ('右手', right_glove_state, need_right)] if enabled],
        inspire_ctrl, linker_node, ros_thread, need_right, receiver=udp_server)

    if args.plot:
        # GUI 示波仪表盘模式 (PyQt5 异步主事件循环)
        print("🖥️ [GUI 模式] 正在拉起全链路延迟与时序示波仪表盘...")
        from PyQt5.QtWidgets import QApplication
        from teleop_dashboard import TeleopDashboardWindow

        app = QApplication(sys.argv)
        dashboard = TeleopDashboardWindow(
            left_glove=left_glove_state,
            right_glove=right_glove_state,
            wifi_iface=args.wifi_iface
        )
        dashboard.show()
        try:
            sys.exit(app.exec_())
        except SystemExit:
            pass
        finally:
            print("\n\n🛑 示波仪表盘已关闭，正在清理遥操设备连接...")
            if inspire_ctrl:
                inspire_ctrl.stop()
            if linker_node:
                linker_node.destroy_node()
            if HAS_ROS2 and rclpy.ok():
                rclpy.shutdown()
            udp_server.stop()
            PERF.report(force=True)
            print("✅ 系统已安全退出。")
            sys.exit(0)
    else:
        # 纯 CLI 终端运行模式
        try:
            while not stop_event.is_set():
                monitor.poll()
                PERF.report()
                parts = []

                # 左手 Inspire 状态
                if need_left and inspire_ctrl:
                    l_conn = "🟢" if left_glove_state.is_connected() else "🔴断线"
                    l_angles = inspire_ctrl.target_angles
                    l_lat = left_glove_state.latency_ms
                    l_str = f"🖐️ [左-Inspire ID:{left_glove_state.expected_dev_id} {l_conn}] " + "|".join([f"{a:4d}" for a in l_angles]) + f" (相对到达偏差:{l_lat:+4.1f}ms)"
                    parts.append(l_str + ' 手套输入 | ' + inspire_ctrl.output_status())

                # 右手 Linker 状态
                if need_right and linker_node:
                    r_conn = "🟢" if right_glove_state.is_connected() else "🔴断线"
                    r_angles = linker_node.target_angles
                    r_lat = right_glove_state.latency_ms
                    r_str = f"🖐️ [右-Linker ID:{right_glove_state.expected_dev_id} {r_conn}] " + "|".join([f"{a:3d}" for a in r_angles]) + f" (相对到达偏差:{r_lat:+4.1f}ms)"
                    parts.append(r_str + f' 手套输入 | 目标角度 发布次数:{linker_node.publish_successes} 设备接收/运动:未知')

                # 网络统计摘要与活跃设备 ID 显示
                recent_ids = sorted([i for i, t in udp_server.active_dev_ids.items() if time.time() - t < 2.0])
                id_str = f"活跃ID:{recent_ids}" if recent_ids else "等待数据"
                unmatched = [i for i in recent_ids if i not in [left_glove_state.expected_dev_id, right_glove_state.expected_dev_id]]
                warn_str = f" ⚠️未绑定ID:{unmatched}" if (unmatched and not args.single_glove) else ""
                net_str = f"📦 [UDP:{args.port} {id_str}{warn_str}] 帧数:{udp_server.total_frames} 校验错:{udp_server.crc_err_count}"
                parts.append(net_str)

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
            udp_server.stop()
            PERF.report(force=True)
            print("✅ 系统已安全退出。")
            sys.exit(0)


if __name__ == '__main__':
    main()
