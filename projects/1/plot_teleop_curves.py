#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
双手灵巧手遥操命令与实际位置实时对比曲线工具 (示波器级高精度 + 延迟超标监控版)
(Teleop Dual-Hand Command vs Actual Trajectory Visualizer)

核心特性:
1. 延迟超标率统计 (>100ms 发生率监控):
   - 动态识别手部运动区间，基于互相关自动测算端到端物理响应滞后时间。
   - 实时统计滞后超过 100ms（门限可调）的发生率、超标次数、平均延迟及最大延迟。
   - 界面配备专属 KPI 监控横幅，支持三色健康度等级指示 (🟢良好 / 🟡注意 / 🔴超标)。
2. 高分辨率时间轴 (High-Resolution Time Scale):
   - 支持最低 0.5秒 (500ms)、1秒 (1000ms) 示波器级时间窗，跟随延迟分毫毕现。
   - 自动配备细密时间网格刻度 (10ms/20ms/50ms/100ms 网格)，直接数网格即可估测滞后。
3. 统一硬件时间基准 (Unified Clock Reference):
   - 严格采用 ROS 2 消息原生时间戳 `msg.header.stamp` 对齐绝对物理时间轴。
4. 双重时间轴对比模式:
   - 【物理绝对时间轴 (Absolute Time)】: 真实展现命令发出与机械手到位的时序因果关系。
   - 【延时补偿时移对齐 (Phase-Aligned)】: 消除滞后，直接对比波形包络、极值与幅度。
5. 数据导出 (Data Export):
   - 一键导出 10ms 统一时间步长重采样后的 CSV 数据表格。
"""

import sys
import os
import time
import csv
import threading
from collections import deque
import numpy as np

# PyQt5
from PyQt5 import QtWidgets, QtCore, QtGui
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QLabel, QPushButton, QComboBox, QGroupBox, QSplitter, QStatusBar,
    QFileDialog, QCheckBox, QSpinBox, QFrame
)
from PyQt5.QtCore import QTimer, Qt

# Matplotlib Qt5
import matplotlib
matplotlib.use('Qt5Agg')
matplotlib.rcParams['font.sans-serif'] = ['Noto Sans CJK SC', 'Noto Sans CJK TC', 'Noto Sans CJK JP', 'DejaVu Sans', 'sans-serif']
matplotlib.rcParams['axes.unicode_minus'] = False
import matplotlib.pyplot as plt
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure
from matplotlib.ticker import MultipleLocator, FormatStrFormatter

# ROS 2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import JointState

# 关节命名定义
LEFT_JOINT_NAMES = [
    "0:小指(Pinky)",
    "1:无名指(Ring)",
    "2:中指(Middle)",
    "3:食指(Index)",
    "4:拇指屈伸(Thumb Flex)",
    "5:拇指侧摆(Thumb Swivel)"
]

RIGHT_JOINT_NAMES = [
    "0:拇指屈伸(Thumb Flex)",
    "1:拇指侧摆(Thumb Swivel)",
    "2:食指(Index)",
    "3:中指(Middle)",
    "4:无名指(Ring)",
    "5:小指(Pinky)"
]

JOINT_COLORS = [
    "#00E5FF",  # 青蓝
    "#76FF03",  # 荧光绿
    "#FFD600",  # 亮黄
    "#FF6D00",  # 橙色
    "#FF1744",  # 玫红
    "#E040FB",  # 霓虹紫
]

DARK_THEME_STYLE = """
QMainWindow, QWidget {
    background-color: #1a1a24;
    color: #e0e0e0;
    font-family: 'Noto Sans CJK SC', 'Segoe UI', 'DejaVu Sans', sans-serif;
    font-size: 13px;
}
QGroupBox {
    border: 1px solid #33334d;
    border-radius: 8px;
    margin-top: 10px;
    padding-top: 12px;
    font-weight: bold;
    color: #00e5ff;
}
QGroupBox::title {
    subcontrol-origin: margin;
    subcontrol-position: top left;
    padding: 0 6px;
    left: 12px;
}
QPushButton {
    background-color: #2a2a3e;
    color: #ffffff;
    border: 1px solid #444466;
    border-radius: 5px;
    padding: 5px 12px;
    font-weight: 500;
}
QPushButton:hover {
    background-color: #3b3b57;
    border-color: #00e5ff;
}
QPushButton:pressed {
    background-color: #00b4cc;
    color: #000;
}
QPushButton#pauseBtn:checked {
    background-color: #ff9800;
    color: #111;
    font-weight: bold;
}
QComboBox, QSpinBox {
    background-color: #2a2a3e;
    color: #ffffff;
    border: 1px solid #444466;
    border-radius: 5px;
    padding: 4px 8px;
    min-width: 90px;
}
QComboBox QAbstractItemView {
    background-color: #242436;
    color: #ffffff;
    selection-background-color: #00b4cc;
}
QCheckBox {
    color: #b0c0d8;
    font-weight: 500;
}
QCheckBox::indicator {
    width: 16px;
    height: 16px;
}
QLabel {
    color: #c0c0d0;
}
QStatusBar {
    background-color: #14141d;
    color: #888899;
}
"""


class HandLatencyStats:
    """动态动作跟随延迟统计器，负责计算滞后超过特定阈值(如100ms)的发生率"""
    def __init__(self, name="Hand", threshold_ms=100.0, stroke=1000.0):
        self.name = name
        self.threshold_ms = threshold_ms
        self.stroke = stroke
        self.total_evals = 0
        self.over_threshold_evals = 0
        self.lags_history = deque(maxlen=600)
        self.last_eval_t = 0.0
        self.latest_lag_ms = 0.0
        self.max_lag_ms = 0.0

    def reset(self):
        self.total_evals = 0
        self.over_threshold_evals = 0
        self.lags_history.clear()
        self.latest_lag_ms = 0.0
        self.max_lag_ms = 0.0

    def set_threshold(self, th_ms: float):
        self.threshold_ms = th_ms

    def update(self, cmd_data, act_data, current_t):
        # 限制每 150ms 采样一次，保证计算轻量且频率合理
        if current_t - self.last_eval_t < 0.15:
            return
        if not cmd_data or not act_data:
            return
        t_c, val_c = cmd_data
        t_a, val_a = act_data
        if len(t_c) < 15 or len(t_a) < 15:
            return

        # 提取最近 1.2 秒的重叠窗口
        t_start = max(t_c[0], t_a[0], current_t - 1.2)
        t_end = min(t_c[-1], t_a[-1])
        if t_end - t_start < 0.35:
            return

        self.last_eval_t = current_t

        # 选出动态变化最显著的关节（避免静止状态时分母虚增）
        max_dyn_j = -1
        max_std = 0.0
        for j in range(6):
            std_val = float(np.std(val_c[:, j]))
            if std_val > max_std:
                max_std = std_val
                max_dyn_j = j

        # 变动阈值：关节变化幅度需超过 1.0% 全行程
        if max_std < (self.stroke * 0.010) or max_dyn_j == -1:
            return

        # 在 4ms 精细网格上插值该关节的目标与实际波形做互相关
        grid_t = np.arange(t_start, t_end, 0.004)
        if len(grid_t) < 25:
            return

        sig_c = np.interp(grid_t, t_c, val_c[:, max_dyn_j])
        sig_a = np.interp(grid_t, t_a, val_a[:, max_dyn_j])
        sig_c = sig_c - np.mean(sig_c)
        sig_a = sig_a - np.mean(sig_a)

        corr = np.correlate(sig_c, sig_a, mode='full')
        lags_arr = np.arange(-len(sig_c) + 1, len(sig_c)) * 4.0
        best_lag_ms = -lags_arr[np.argmax(corr)]

        # 过滤物理合理范围 (-20ms ~ 350ms)
        if -20.0 <= best_lag_ms <= 350.0:
            effective_lag = max(0.0, float(best_lag_ms))
            self.total_evals += 1
            if effective_lag > self.threshold_ms:
                self.over_threshold_evals += 1
            self.lags_history.append(effective_lag)
            self.latest_lag_ms = effective_lag
            if effective_lag > self.max_lag_ms:
                self.max_lag_ms = effective_lag

    def get_summary(self):
        rate = (self.over_threshold_evals / self.total_evals * 100.0) if self.total_evals > 0 else 0.0
        avg_lag = np.mean(self.lags_history) if len(self.lags_history) > 0 else 0.0
        return {
            "rate": rate,
            "over_count": self.over_threshold_evals,
            "total_count": self.total_evals,
            "latest": self.latest_lag_ms,
            "avg": avg_lag,
            "max": self.max_lag_ms
        }


class TeleopDataSubscriber(Node):
    """ROS 2 订阅节点，基于原生消息硬件时间戳对齐"""
    def __init__(self, buffer_sec=40.0):
        super().__init__('teleop_curve_visualizer')
        self.buffer_sec = buffer_sec
        self.lock = threading.Lock()
        self.global_t0 = None

        # 环形缓冲区
        self.max_pts = int(buffer_sec * 60)
        self.left_cmd_history = deque(maxlen=self.max_pts)   # (t, [6])
        self.left_act_history = deque(maxlen=self.max_pts)   # (t, [6])
        self.right_cmd_history = deque(maxlen=self.max_pts)  # (t, [6])
        self.right_act_history = deque(maxlen=self.max_pts)  # (t, [6])

        # 统计计数
        self.counts = {'left_cmd': 0, 'left_act': 0, 'right_cmd': 0, 'right_act': 0}
        self.latest_rates = {k: 0.0 for k in self.counts}
        self.last_rate_calc = time.monotonic()
        self.prev_counts = {k: 0 for k in self.counts}

        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.sub_left_cmd = self.create_subscription(
            JointState, '/cb_left_hand_control_cmd', self._left_cmd_cb, reliable_qos
        )
        self.sub_left_act = self.create_subscription(
            JointState, '/cb_left_hand_state', self._left_act_cb, reliable_qos
        )
        self.sub_right_cmd = self.create_subscription(
            JointState, '/cb_right_hand_control_cmd', self._right_cmd_cb, reliable_qos
        )
        self.sub_right_act = self.create_subscription(
            JointState, '/cb_right_hand_state', self._right_act_cb, reliable_qos
        )

    def _get_msg_time(self, msg: JointState) -> float:
        sec = msg.header.stamp.sec
        nanosec = msg.header.stamp.nanosec
        if sec > 0:
            ts = sec + nanosec * 1e-9
        else:
            ts = time.time()

        if self.global_t0 is None:
            self.global_t0 = ts
        return ts - self.global_t0

    def get_current_time(self) -> float:
        if self.global_t0 is not None:
            return time.time() - self.global_t0
        return 0.0

    def _left_cmd_cb(self, msg: JointState):
        if len(msg.position) >= 6:
            t = self._get_msg_time(msg)
            with self.lock:
                self.left_cmd_history.append((t, list(msg.position[:6])))
                self.counts['left_cmd'] += 1

    def _left_act_cb(self, msg: JointState):
        if len(msg.position) >= 6:
            t = self._get_msg_time(msg)
            with self.lock:
                self.left_act_history.append((t, list(msg.position[:6])))
                self.counts['left_act'] += 1

    def _right_cmd_cb(self, msg: JointState):
        if len(msg.position) >= 6:
            t = self._get_msg_time(msg)
            with self.lock:
                self.right_cmd_history.append((t, list(msg.position[:6])))
                self.counts['right_cmd'] += 1

    def _right_act_cb(self, msg: JointState):
        if len(msg.position) >= 6:
            t = self._get_msg_time(msg)
            with self.lock:
                self.right_act_history.append((t, list(msg.position[:6])))
                self.counts['right_act'] += 1

    def update_rates(self):
        now = time.monotonic()
        dt = now - self.last_rate_calc
        if dt >= 1.0:
            with self.lock:
                for k in self.counts:
                    self.latest_rates[k] = (self.counts[k] - self.prev_counts[k]) / dt
                    self.prev_counts[k] = self.counts[k]
                self.last_rate_calc = now

    def clear(self):
        with self.lock:
            self.global_t0 = None
            self.left_cmd_history.clear()
            self.left_act_history.clear()
            self.right_cmd_history.clear()
            self.right_act_history.clear()


class HandPlotCanvas(FigureCanvas):
    """基于 Matplotlib 的高性能单手动态曲线画布"""
    def __init__(self, title="灵巧手动态曲线", y_max=1000, joint_names=None, parent=None):
        self.figure = Figure(figsize=(7, 6), dpi=100)
        self.figure.patch.set_facecolor('#1a1a24')
        super().__init__(self.figure)
        self.setParent(parent)

        self.title_str = title
        self.y_max = y_max
        self.joint_names = joint_names or [f"Joint {i}" for i in range(6)]
        self.view_mode = "OVERVIEW"  # OVERVIEW, SINGLE, MATRIX
        self.selected_joint = 0
        self.time_window = 1.0  # 默认 1 秒示波器级窗口
        self.time_shift_ms = 0.0

        # 持久化曲线句柄
        self.lines_cmd = []
        self.lines_act = []
        self.line_err = None
        self.info_text = None

        self.setup_axes()

    def _apply_time_ticks(self, ax, is_small=False):
        """自适应设置 X 轴细密网格与刻度"""
        if self.time_window <= 0.6:
            ax.xaxis.set_major_locator(MultipleLocator(0.05))
            ax.xaxis.set_minor_locator(MultipleLocator(0.01))
            ax.xaxis.set_major_formatter(FormatStrFormatter('%.2fs'))
        elif self.time_window <= 1.2:
            ax.xaxis.set_major_locator(MultipleLocator(0.1))
            ax.xaxis.set_minor_locator(MultipleLocator(0.02))
            ax.xaxis.set_major_formatter(FormatStrFormatter('%.2fs'))
        elif self.time_window <= 2.5:
            ax.xaxis.set_major_locator(MultipleLocator(0.2))
            ax.xaxis.set_minor_locator(MultipleLocator(0.05))
            ax.xaxis.set_major_formatter(FormatStrFormatter('%.1fs'))
        elif self.time_window <= 6.0:
            ax.xaxis.set_major_locator(MultipleLocator(1.0))
            ax.xaxis.set_minor_locator(MultipleLocator(0.2))
            ax.xaxis.set_major_formatter(FormatStrFormatter('%.1fs'))
        else:
            ax.xaxis.set_major_locator(MultipleLocator(2.0 if self.time_window <= 12.0 else 5.0))
            ax.xaxis.set_minor_locator(MultipleLocator(1.0))
            ax.xaxis.set_major_formatter(FormatStrFormatter('%.0fs'))

        ax.grid(True, which='major', linestyle='-', alpha=0.35, color='#4f4f70')
        ax.grid(True, which='minor', linestyle=':', alpha=0.18, color='#3f3f58')

    def setup_axes(self):
        self.figure.clear()
        self.lines_cmd.clear()
        self.lines_act.clear()
        self.line_err = None
        self.info_text = None

        if self.view_mode == "OVERVIEW":
            self.ax_main = self.figure.add_subplot(111)
            self.ax_err = None
            self.axes_matrix = None
            self._style_axis(self.ax_main, self.title_str, 0, self.y_max)
            for j in range(6):
                c = JOINT_COLORS[j % len(JOINT_COLORS)]
                lc, = self.ax_main.plot([], [], color=c, linestyle='--', linewidth=1.5, alpha=0.85, label=f"{self.joint_names[j]} 目标")
                la, = self.ax_main.plot([], [], color=c, linestyle='-', linewidth=2.0, alpha=0.95, label=f"{self.joint_names[j]} 实际")
                self.lines_cmd.append(lc)
                self.lines_act.append(la)
            self.ax_main.text(
                0.02, 0.96, "虚线[--]: 目标命令 (Cmd)    实线[—]: 实际到达 (Act)",
                transform=self.ax_main.transAxes, color='#a0a0c0',
                fontsize=9, verticalalignment='top',
                bbox=dict(boxstyle='round,pad=0.3', facecolor='#252538', edgecolor='#444466', alpha=0.8)
            )

        elif self.view_mode == "SINGLE":
            self.ax_main = self.figure.add_subplot(211)
            self.ax_err = self.figure.add_subplot(212, sharex=self.ax_main)
            self.axes_matrix = None
            jname = self.joint_names[self.selected_joint]
            self._style_axis(self.ax_main, f"{self.title_str} - {jname}", 0, self.y_max)
            self._style_axis(self.ax_err, f"瞬时跟踪误差 e(t) = Cmd(t) - Act(t)", -self.y_max*0.3, self.y_max*0.3, is_error=True)

            lc, = self.ax_main.plot([], [], color='#00e5ff', linestyle='--', linewidth=1.8, label='目标 (Cmd)')
            la, = self.ax_main.plot([], [], color='#ff5252', linestyle='-', linewidth=2.2, label='实际 (Act)')
            self.lines_cmd.append(lc)
            self.lines_act.append(la)

            le, = self.ax_err.plot([], [], color='#ffd600', linewidth=1.6, label='误差')
            self.line_err = le

            self.info_text = self.ax_main.text(
                0.02, 0.94, "",
                transform=self.ax_main.transAxes, color='#ffffff',
                fontsize=10, verticalalignment='top', fontweight='bold',
                bbox=dict(boxstyle='round,pad=0.3', facecolor='#252538', edgecolor='#00e5ff', alpha=0.9)
            )
            self.err_text = self.ax_err.text(
                0.02, 0.92, "",
                transform=self.ax_err.transAxes, color='#ffd600',
                fontsize=9, verticalalignment='top'
            )
            self.ax_main.legend(loc='upper right', facecolor='#1a1a24', edgecolor='#444466', fontsize=8)
            self.figure.subplots_adjust(hspace=0.35)

        elif self.view_mode == "MATRIX":
            self.ax_main = None
            self.ax_err = None
            self.axes_matrix = []
            for i in range(6):
                ax = self.figure.add_subplot(3, 2, i + 1)
                self._style_axis(ax, self.joint_names[i], 0, self.y_max, is_small=True)
                self.axes_matrix.append(ax)
                lc, = ax.plot([], [], color='#00e5ff', linestyle='--', linewidth=1.2, alpha=0.85)
                la, = ax.plot([], [], color='#ff5252', linestyle='-', linewidth=1.6, alpha=0.95)
                self.lines_cmd.append(lc)
                self.lines_act.append(la)
            self.figure.subplots_adjust(hspace=0.45, wspace=0.25)

        self.figure.tight_layout()
        self.draw()

    def _style_axis(self, ax, title, y_min, y_max, is_error=False, is_small=False):
        ax.set_facecolor('#14141d')
        ax.tick_params(colors='#8888aa', labelsize=8 if is_small else 9)
        for spine in ax.spines.values():
            spine.set_color('#33334d')
        ax.set_ylim(y_min, y_max)
        title_size = 9 if is_small else 11
        title_color = '#ffb300' if is_error else '#00e5ff'
        ax.set_title(title, color=title_color, fontsize=title_size, pad=6 if is_small else 8, fontweight='bold')
        self._apply_time_ticks(ax, is_small)
        if is_error:
            ax.axhline(0, color='#888888', linestyle='--', linewidth=0.8, alpha=0.7)

    def update_data(self, cmd_data, act_data, now_t):
        """增量高效刷新曲线，支持示波器级高分辨率与时间对齐"""
        t_min = max(0, now_t - self.time_window)
        if self.time_window <= 0.6:
            margin = 0.015
        elif self.time_window <= 1.2:
            margin = 0.03
        elif self.time_window <= 2.5:
            margin = 0.06
        else:
            margin = 0.2
        t_max = now_t + margin
        shift_sec = self.time_shift_ms / 1000.0

        if self.view_mode == "OVERVIEW":
            self.ax_main.set_xlim(t_min, t_max)
            if cmd_data:
                t_c, val_c = cmd_data
                for j in range(min(6, len(self.lines_cmd))):
                    self.lines_cmd[j].set_data(t_c, val_c[:, j])
            else:
                for lc in self.lines_cmd:
                    lc.set_data([], [])

            if act_data:
                t_a, val_a = act_data
                t_shifted = t_a - shift_sec
                for j in range(min(6, len(self.lines_act))):
                    self.lines_act[j].set_data(t_shifted, val_a[:, j])
            else:
                for la in self.lines_act:
                    la.set_data([], [])

        elif self.view_mode == "SINGLE":
            j = self.selected_joint
            self.ax_main.set_xlim(t_min, t_max)
            self.ax_err.set_xlim(t_min, t_max)

            has_cmd = cmd_data and len(cmd_data[0]) > 0
            has_act = act_data and len(act_data[0]) > 0

            latest_cmd = 0.0
            latest_act = 0.0

            if has_cmd:
                t_c, val_c = cmd_data
                y_c = val_c[:, j]
                latest_cmd = y_c[-1]
                self.lines_cmd[0].set_data(t_c, y_c)
            else:
                self.lines_cmd[0].set_data([], [])

            if has_act:
                t_a, val_a = act_data
                y_a = val_a[:, j]
                latest_act = y_a[-1]
                t_shifted = t_a - shift_sec
                self.lines_act[0].set_data(t_shifted, y_a)
            else:
                self.lines_act[0].set_data([], [])

            shift_tip = f" (已补偿对齐 {self.time_shift_ms:.0f}ms)" if abs(self.time_shift_ms) > 1 else ""

            # 智能估算实测跟随延迟 (基于互相关)
            est_delay_str = ""
            if has_cmd and has_act and len(t_a) > 20:
                y_c_recent = val_c[:, j]
                y_a_recent = val_a[:, j]
                if np.std(y_c_recent) > 6.0:
                    t_common_start = max(t_c[0], t_a[0])
                    t_common_end = min(t_c[-1], t_a[-1])
                    if t_common_end - t_common_start > 0.4:
                        grid = np.arange(t_common_start, t_common_end, 0.004)
                        if len(grid) > 30:
                            sc = np.interp(grid, t_c, y_c_recent)
                            sa = np.interp(grid, t_a, y_a_recent)
                            sc = sc - np.mean(sc)
                            sa = sa - np.mean(sa)
                            corr = np.correlate(sc, sa, mode='full')
                            lags = np.arange(-len(sc) + 1, len(sc)) * 4.0
                            best_lag_ms = -lags[np.argmax(corr)]
                            if 0.0 <= best_lag_ms <= 300.0:
                                est_delay_str = f" | ⚡ 实测延迟: {best_lag_ms:.1f}ms"

            err = latest_cmd - latest_act
            status_text = f"最新命令: {latest_cmd:.1f}   实际位置: {latest_act:.1f}   瞬时差: {err:+.1f}{shift_tip}{est_delay_str}"
            self.info_text.set_text(status_text)

            if has_cmd and has_act:
                t_c, val_c = cmd_data
                t_a, val_a = act_data
                cmd_interp = np.interp(t_a, t_c, val_c[:, j])
                err_arr = cmd_interp - val_a[:, j]
                self.line_err.set_data(t_a, err_arr)
                mae = np.mean(np.abs(err_arr)) if len(err_arr) > 0 else 0.0
                self.err_text.set_text(f"当前时间窗平均跟踪误差 (MAE): {mae:.2f}")
            else:
                self.line_err.set_data([], [])
                self.err_text.set_text("")

        elif self.view_mode == "MATRIX":
            for j in range(6):
                ax = self.axes_matrix[j]
                ax.set_xlim(t_min, t_max)
                if cmd_data:
                    t_c, val_c = cmd_data
                    self.lines_cmd[j].set_data(t_c, val_c[:, j])
                else:
                    self.lines_cmd[j].set_data([], [])

                if act_data:
                    t_a, val_a = act_data
                    t_shifted = t_a - shift_sec
                    self.lines_act[j].set_data(t_shifted, val_a[:, j])
                else:
                    self.lines_act[j].set_data([], [])

        self.draw_idle()


class TeleopCurveWindow(QMainWindow):
    """主监控窗口"""
    def __init__(self, node: TeleopDataSubscriber):
        super().__init__()
        self.node = node
        self.is_paused = False

        # 初始化双手延迟超标统计器
        self.stats_left = HandLatencyStats(name="左手 Inspire", threshold_ms=100.0, stroke=1000.0)
        self.stats_right = HandLatencyStats(name="右手 Linker", threshold_ms=100.0, stroke=255.0)

        self.setWindowTitle("双手灵巧手遥操命令与实际位置同一时间轴实时对比系统 (含延迟超标监控)")
        self.resize(1550, 920)
        self.setStyleSheet(DARK_THEME_STYLE)

        self._init_ui()

        # 定时刷新图表与统计 (25 FPS)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._on_render_tick)
        self.timer.start(40)

        self.last_render_t = time.monotonic()
        self.render_count = 0
        self.fps = 0.0

    def _init_ui(self):
        central_widget = QWidget(self)
        self.setCentralWidget(central_widget)
        main_layout = QVBoxLayout(central_widget)
        main_layout.setContentsMargins(12, 10, 12, 10)
        main_layout.setSpacing(8)

        # 1. 顶部控制栏
        top_bar = QHBoxLayout()
        top_bar.setSpacing(10)

        # 视图切换
        top_bar.addWidget(QLabel("<b>显示视图:</b>"))
        self.combo_view = QComboBox()
        self.combo_view.addItems(["全关节综合概览 (Overview)", "单关节放大特写 (Single Joint)", "6手指独立矩阵 (6-Matrix)"])
        self.combo_view.currentIndexChanged.connect(self._on_view_changed)
        top_bar.addWidget(self.combo_view)

        # 单手指选择
        self.lbl_finger = QLabel("<b>关注关节:</b>")
        self.combo_finger = QComboBox()
        self._update_finger_dropdown()
        self.combo_finger.currentIndexChanged.connect(self._on_finger_changed)
        top_bar.addWidget(self.lbl_finger)
        top_bar.addWidget(self.combo_finger)
        self.lbl_finger.setVisible(False)
        self.combo_finger.setVisible(False)

        # 时间窗口切换
        top_bar.addWidget(QLabel("<b>时间窗口:</b>"))
        self.combo_time = QComboBox()
        self.combo_time.addItems([
            "0.5 秒 (500ms 示波器级)",
            "1 秒 (1000ms 延迟推荐)",
            "2 秒 (精细波形)",
            "5 秒 (标准)",
            "10 秒 (全局概览)",
            "20 秒 (长时趋势)"
        ])
        self.combo_time.setCurrentIndex(1)  # 默认 1 秒
        self.combo_time.currentIndexChanged.connect(self._on_time_window_changed)
        top_bar.addWidget(self.combo_time)

        top_bar.addSpacing(6)

        # 延迟统计门限配置
        top_bar.addWidget(QLabel("<b>延迟超标门限:</b>"))
        self.spin_delay_thresh = QSpinBox()
        self.spin_delay_thresh.setRange(30, 300)
        self.spin_delay_thresh.setValue(100)
        self.spin_delay_thresh.setSuffix(" ms")
        self.spin_delay_thresh.valueChanged.connect(self._on_thresh_changed)
        top_bar.addWidget(self.spin_delay_thresh)

        # 重置统计按钮
        self.btn_reset_stats = QPushButton("🔄 重置延迟统计")
        self.btn_reset_stats.clicked.connect(self._on_reset_stats_clicked)
        top_bar.addWidget(self.btn_reset_stats)

        top_bar.addSpacing(6)

        # ⏱️ 延迟补偿对齐选项
        self.chk_align = QCheckBox("⏱️ 延时补偿对齐")
        self.chk_align.setToolTip("将实际反馈曲线在时间轴上左移，消除物理响应滞后，便于直接对比波形包络吻合度")
        self.chk_align.toggled.connect(self._on_align_toggled)
        top_bar.addWidget(self.chk_align)

        self.lbl_shift = QLabel("补偿:")
        self.spin_shift = QSpinBox()
        self.spin_shift.setRange(0, 300)
        self.spin_shift.setValue(45)
        self.spin_shift.setSuffix(" ms")
        self.spin_shift.valueChanged.connect(self._on_shift_value_changed)
        self.lbl_shift.setVisible(False)
        self.spin_shift.setVisible(False)
        top_bar.addWidget(self.lbl_shift)
        top_bar.addWidget(self.spin_shift)

        top_bar.addSpacing(6)

        # 控制按钮
        self.btn_pause = QPushButton("⏸️ 暂停 (Pause)")
        self.btn_pause.setObjectName("pauseBtn")
        self.btn_pause.setCheckable(True)
        self.btn_pause.clicked.connect(self._on_pause_clicked)
        top_bar.addWidget(self.btn_pause)

        self.btn_clear = QPushButton("🔄 清空缓冲")
        self.btn_clear.clicked.connect(self._on_clear_clicked)
        top_bar.addWidget(self.btn_clear)

        self.btn_export = QPushButton("📊 导出CSV")
        self.btn_export.clicked.connect(self._on_export_clicked)
        top_bar.addWidget(self.btn_export)

        self.btn_save = QPushButton("📸 截图")
        self.btn_save.clicked.connect(self._on_save_clicked)
        top_bar.addWidget(self.btn_save)

        top_bar.addStretch()

        # ROS 状态提示
        self.lbl_ros_status = QLabel("🟢 硬件时间戳同步")
        self.lbl_ros_status.setStyleSheet("color: #76ff03; font-weight: bold;")
        top_bar.addWidget(self.lbl_ros_status)

        main_layout.addLayout(top_bar)

        # 2. 核心 KPI 延迟监控卡片 (双面板延迟横幅)
        kpi_frame = QFrame()
        kpi_frame.setStyleSheet("""
            QFrame {
                background-color: #12121a;
                border: 1px solid #2e2e42;
                border-radius: 8px;
                padding: 6px 12px;
            }
        """)
        kpi_layout = QHBoxLayout(kpi_frame)
        kpi_layout.setContentsMargins(8, 4, 8, 4)

        # 左手延迟状态标签
        self.lbl_kpi_left = QLabel("👈 左手(Inspire) [门限>100ms]: 发生率: 0.0% (0/0) | 最新: -- ms | 平均: -- ms | 最大: -- ms")
        self.lbl_kpi_left.setStyleSheet("color: #00e5ff; font-weight: bold; font-size: 13px;")
        kpi_layout.addWidget(self.lbl_kpi_left, stretch=1)

        # 分割竖线
        sep = QFrame()
        sep.setFrameShape(QFrame.VLine)
        sep.setStyleSheet("color: #3e3e56;")
        kpi_layout.addWidget(sep)

        # 右手延迟状态标签
        self.lbl_kpi_right = QLabel("👉 右手(Linker) [门限>100ms]: 发生率: 0.0% (0/0) | 最新: -- ms | 平均: -- ms | 最大: -- ms")
        self.lbl_kpi_right.setStyleSheet("color: #00e5ff; font-weight: bold; font-size: 13px;")
        kpi_layout.addWidget(self.lbl_kpi_right, stretch=1)

        main_layout.addWidget(kpi_frame)

        # 3. 核心图表显示区 (左右双面板)
        splitter = QSplitter(Qt.Horizontal)
        splitter.setHandleWidth(4)

        # 左手 Inspire 面板
        left_box = QGroupBox("左手: Inspire Hand (因思培 6自由度电缸 | 量程: 0 ~ 1000)")
        left_layout = QVBoxLayout(left_box)
        left_layout.setContentsMargins(6, 12, 6, 6)
        self.canvas_left = HandPlotCanvas(
            title="左手 Inspire Hand",
            y_max=1000,
            joint_names=LEFT_JOINT_NAMES,
            parent=left_box
        )
        self.canvas_left.time_window = 1.0
        left_layout.addWidget(self.canvas_left)
        splitter.addWidget(left_box)

        # 右手 Linker 面板
        right_box = QGroupBox("右手: Linker Hand (灵巧手 L6自由度 | 量程: 0 ~ 255)")
        right_layout = QVBoxLayout(right_box)
        right_layout.setContentsMargins(6, 12, 6, 6)
        self.canvas_right = HandPlotCanvas(
            title="右手 Linker Hand",
            y_max=255,
            joint_names=RIGHT_JOINT_NAMES,
            parent=right_box
        )
        self.canvas_right.time_window = 1.0
        right_layout.addWidget(self.canvas_right)
        splitter.addWidget(right_box)

        splitter.setSizes([775, 775])
        main_layout.addWidget(splitter, stretch=1)

        # 4. 底部状态栏
        self.status_bar = QStatusBar()
        self.setStatusBar(self.status_bar)
        self.status_bar.showMessage("就绪 - 时间轴窗口: 1.0s (刻度分辨率: 20ms/100ms) | 延迟统计已启用...")

    def _update_finger_dropdown(self):
        self.combo_finger.clear()
        for i in range(6):
            self.combo_finger.addItem(f"关节 {i} - 左:[{LEFT_JOINT_NAMES[i]}] | 右:[{RIGHT_JOINT_NAMES[i]}]")

    def _on_view_changed(self, idx):
        mode_map = {0: "OVERVIEW", 1: "SINGLE", 2: "MATRIX"}
        m = mode_map.get(idx, "OVERVIEW")
        self.canvas_left.view_mode = m
        self.canvas_right.view_mode = m
        self.lbl_finger.setVisible(m == "SINGLE")
        self.combo_finger.setVisible(m == "SINGLE")
        self.canvas_left.setup_axes()
        self.canvas_right.setup_axes()

    def _on_finger_changed(self, idx):
        if idx >= 0:
            self.canvas_left.selected_joint = idx
            self.canvas_right.selected_joint = idx
            if self.canvas_left.view_mode == "SINGLE":
                self.canvas_left.setup_axes()
                self.canvas_right.setup_axes()

    def _on_time_window_changed(self, idx):
        sec_map = {0: 0.5, 1: 1.0, 2: 2.0, 3: 5.0, 4: 10.0, 5: 20.0}
        sec = sec_map.get(idx, 1.0)
        self.canvas_left.time_window = sec
        self.canvas_right.time_window = sec
        self.canvas_left.setup_axes()
        self.canvas_right.setup_axes()

    def _on_thresh_changed(self, val):
        self.stats_left.set_threshold(float(val))
        self.stats_right.set_threshold(float(val))

    def _on_reset_stats_clicked(self):
        self.stats_left.reset()
        self.stats_right.reset()
        self.status_bar.showMessage("🔄 延迟超标统计已重置归零", 3000)

    def _on_align_toggled(self, checked):
        self.lbl_shift.setVisible(checked)
        self.spin_shift.setVisible(checked)
        shift = float(self.spin_shift.value()) if checked else 0.0
        self.canvas_left.time_shift_ms = shift
        self.canvas_right.time_shift_ms = shift
        tip = f"已启用延时补偿对齐 ({shift:.0f}ms)" if checked else "已恢复绝对物理时间轴 (无时间位移)"
        self.status_bar.showMessage(tip, 4000)

    def _on_shift_value_changed(self, val):
        if self.chk_align.isChecked():
            self.canvas_left.time_shift_ms = float(val)
            self.canvas_right.time_shift_ms = float(val)

    def _on_pause_clicked(self):
        self.is_paused = self.btn_pause.isChecked()
        if self.is_paused:
            self.btn_pause.setText("▶️ 恢复 (Resume)")
            self.status_bar.showMessage("⏸️ 曲线已冻结暂停，可仔细分析波形细节与延迟")
        else:
            self.btn_pause.setText("⏸️ 暂停 (Pause)")
            self.status_bar.showMessage("▶️ 恢复实时连续更新")

    def _on_clear_clicked(self):
        self.node.clear()
        self.stats_left.reset()
        self.stats_right.reset()
        self.status_bar.showMessage("🔄 缓冲区与延迟统计已清空")

    def _on_save_clicked(self):
        ts = time.strftime("%Y%m%d_%H%M%S")
        default_name = f"teleop_curves_{ts}.png"
        path, _ = QFileDialog.getSaveFileName(
            self, "保存当前曲线截图", default_name, "PNG Images (*.png);;All Files (*)"
        )
        if path:
            pixmap = self.centralWidget().grab()
            pixmap.save(path, "PNG")
            self.status_bar.showMessage(f"📸 截图已成功保存至: {path}", 5000)

    def _on_export_clicked(self):
        ts = time.strftime("%Y%m%d_%H%M%S")
        default_name = f"teleop_sync_data_{ts}.csv"
        path, _ = QFileDialog.getSaveFileName(
            self, "导出同一时间轴对齐数据表", default_name, "CSV Files (*.csv);;All Files (*)"
        )
        if not path:
            return

        with self.node.lock:
            l_cmd = list(self.node.left_cmd_history)
            l_act = list(self.node.left_act_history)
            r_cmd = list(self.node.right_cmd_history)
            r_act = list(self.node.right_act_history)

        if not l_cmd and not r_cmd:
            self.status_bar.showMessage("⚠️ 当前无足够有效数据可导出", 4000)
            return

        all_times = [p[0] for p in (l_cmd + l_act + r_cmd + r_act)]
        t_start = min(all_times)
        t_end = max(all_times)
        step = 0.01
        uniform_t = np.arange(t_start, t_end, step)

        def resample_6d(pts, grid_t):
            if not pts or len(pts) < 2:
                return np.zeros((len(grid_t), 6))
            t_orig = np.array([p[0] for p in pts])
            val_orig = np.array([p[1] for p in pts])
            res = np.zeros((len(grid_t), 6))
            for j in range(6):
                res[:, j] = np.interp(grid_t, t_orig, val_orig[:, j])
            return res

        l_c_grid = resample_6d(l_cmd, uniform_t)
        l_a_grid = resample_6d(l_act, uniform_t)
        r_c_grid = resample_6d(r_cmd, uniform_t)
        r_a_grid = resample_6d(r_act, uniform_t)

        with open(path, 'w', newline='', encoding='utf-8') as f:
            writer = csv.writer(f)
            headers = ["Time_Relative_Sec"]
            headers.extend([f"Left_Cmd_{j}" for j in range(6)])
            headers.extend([f"Left_Act_{j}" for j in range(6)])
            headers.extend([f"Left_Error_{j}" for j in range(6)])
            headers.extend([f"Right_Cmd_{j}" for j in range(6)])
            headers.extend([f"Right_Act_{j}" for j in range(6)])
            headers.extend([f"Right_Error_{j}" for j in range(6)])
            writer.writerow(headers)

            for i, t in enumerate(uniform_t):
                row = [f"{t:.3f}"]
                row.extend([f"{v:.1f}" for v in l_c_grid[i]])
                row.extend([f"{v:.1f}" for v in l_a_grid[i]])
                row.extend([f"{(l_c_grid[i][j] - l_a_grid[i][j]):.1f}" for j in range(6)])
                row.extend([f"{v:.1f}" for v in r_c_grid[i]])
                row.extend([f"{v:.1f}" for v in r_a_grid[i]])
                row.extend([f"{(r_c_grid[i][j] - r_a_grid[i][j]):.1f}" for j in range(6)])
                writer.writerow(row)

        self.status_bar.showMessage(f"📊 同步数据已导出 ({len(uniform_t)} 行): {path}", 6000)

    def _extract_history(self, deque_data, now_t, max_window):
        if not deque_data:
            return None
        min_t = max(0, now_t - max_window - 0.5)
        pts = [p for p in deque_data if p[0] >= min_t]
        if not pts:
            return None
        t_arr = np.array([p[0] for p in pts])
        val_arr = np.array([p[1] for p in pts])
        return t_arr, val_arr

    def _format_kpi_text(self, prefix: str, stats: HandLatencyStats, color_name: str) -> str:
        s = stats.get_summary()
        th = int(stats.threshold_ms)
        rate = s['rate']
        if s['total_count'] == 0:
            badge = "⚪ 等待动作"
            color_badge = "#aaaaaa"
        elif rate < 5.0:
            badge = "🟢 良好"
            color_badge = "#76ff03"
        elif rate < 15.0:
            badge = "🟡 关注"
            color_badge = "#ffd600"
        else:
            badge = "🔴 较差"
            color_badge = "#ff1744"

        txt = (
            f"<b>{prefix} [门限&gt;{th}ms]:</b> "
            f"发生率: <font color='{color_badge}'><b>{rate:.1f}%</b></font> ({s['over_count']}/{s['total_count']}次) | "
            f"最新: <b>{s['latest']:.1f}</b>ms | 平均: <b>{s['avg']:.1f}</b>ms | 最大: <b>{s['max']:.1f}</b>ms "
            f"[{badge}]"
        )
        return txt

    def _on_render_tick(self):
        if self.is_paused:
            return

        now_t = self.node.get_current_time()
        self.node.update_rates()

        with self.node.lock:
            left_cmd = self._extract_history(self.node.left_cmd_history, now_t, self.canvas_left.time_window)
            left_act = self._extract_history(self.node.left_act_history, now_t, self.canvas_left.time_window)
            right_cmd = self._extract_history(self.node.right_cmd_history, now_t, self.canvas_right.time_window)
            right_act = self._extract_history(self.node.right_act_history, now_t, self.canvas_right.time_window)

        # 延迟超标统计分析更新
        self.stats_left.update(left_cmd, left_act, now_t)
        self.stats_right.update(right_cmd, right_act, now_t)

        # 刷新顶部 KPI 横幅文本
        self.lbl_kpi_left.setText(self._format_kpi_text("👈 左手(Inspire)", self.stats_left, "#00e5ff"))
        self.lbl_kpi_right.setText(self._format_kpi_text("👉 右手(Linker)", self.stats_right, "#00e5ff"))

        # 刷新画布
        self.canvas_left.update_data(left_cmd, left_act, now_t)
        self.canvas_right.update_data(right_cmd, right_act, now_t)

        self.render_count += 1
        now_mono = time.monotonic()
        if now_mono - self.last_render_t >= 1.0:
            self.fps = self.render_count / (now_mono - self.last_render_t)
            self.render_count = 0
            self.last_render_t = now_mono

        rates = self.node.latest_rates
        time_mode_str = f"延时对齐({self.canvas_left.time_shift_ms:.0f}ms)" if self.chk_align.isChecked() else "物理绝对时间轴"
        self.status_bar.showMessage(
            f"⚡ 渲染: {self.fps:.1f} FPS | 窗口: {self.canvas_left.time_window}s | 模式: {time_mode_str} | "
            f"左手命令: {rates['left_cmd']:.1f}Hz, 实际: {rates['left_act']:.1f}Hz | "
            f"右手命令: {rates['right_cmd']:.1f}Hz, 实际: {rates['right_act']:.1f}Hz"
        )


def main():
    rclpy.init()
    node = TeleopDataSubscriber(buffer_sec=40.0)

    # 启动后台 ROS 2 Spin 线程
    ros_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    ros_thread.start()

    app = QApplication(sys.argv)
    window = TeleopCurveWindow(node)
    window.show()

    try:
        sys.exit(app.exec_())
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
