#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
双手协同遥操作系统 - 全链路延迟与微观时序示波器仪表盘 (Teleop UDP Dashboard)
================================================================================
核心特性:
1. 全链路时序解构与多级可观测性:
   - MCU 硬件生成周期 (ΔT_MCU，标称 25.0ms)
   - 上位机内核 UDP 到达间隔 (ΔT_PC，展现 50/100ms 滞后与 0ms 硬件聚合突发)
   - 瞬时排队抖动差 (Queue Jitter = ΔT_PC - ΔT_MCU)
   - 晶振抗漂移端到端单向网络延迟估算 (Estimated One-Way Latency)
   - 丢包 (Packet Loss / Sequence Jump) 与 CRC 校验统计
2. 工业级高可观测性 UI 与大字监控看板:
   - 顶部四大 KPI 指标卡片采用工业级高对比度大字看板 (22~24pt 醒目大字)
   - 示波器曲线加粗 (2.5~2.8px)，散点放大高亮 (10~11px)
   - 动态峰值毫秒 Callout 标注 (红框尖头精准指示每个大延迟峰值，免去肉眼对轴)
   - 25ms 基准周期与 50ms/75ms/100ms 积压层级线附带右侧常驻图钉徽章
3. Wi-Fi 空口物理层异步伴随诊断:
   - 实时采集信号强度 RSSI (dBm)、物理协商速率 (Rx/Tx Mbps)、信道频段
4. 零阻塞异步架构:
   - UDP 接收与控制循环运行在独立高优先级线程，通过无锁环形队列传递数据
   - GUI 线程以独立的 30fps 渲染，绝对不影响机械手控制的实时性
5. 示波器级多维图表:
   - Tab 1: 🌐【网络链路时序示波器】(到达间隔、排队抖动差、突发标记、延迟峰值标注)
   - Tab 2: 🖐️【手势遥测与灵巧手控制曲线】(6关节角度跟随与网络异常联动)
   - Tab 3: 📊【到达间隔分布直方图】(区间柱顶端标注频次与百分比，清晰体现25/50/100ms分布)
6. 证据快照导出 (Snapshot):
   - 一键将最近 30 秒的完整链路指标导出为 CSV 表格并截屏高清 PNG
================================================================================
"""

import sys
import os
import time
import csv
import re
import subprocess
import threading
from collections import deque
from datetime import datetime

# PyQt5
from PyQt5 import QtWidgets, QtCore, QtGui
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QLabel, QPushButton, QComboBox, QGroupBox, QSplitter, QStatusBar,
    QTabWidget, QFrame, QFileDialog, QSizePolicy
)
from PyQt5.QtCore import QTimer, Qt

# Matplotlib Qt5
import matplotlib
matplotlib.use('Qt5Agg')
matplotlib.rcParams['font.sans-serif'] = ['Noto Sans CJK SC', 'Noto Sans CJK TC', 'Noto Sans CJK JP', 'DejaVu Sans', 'sans-serif']
matplotlib.rcParams['axes.unicode_minus'] = False
matplotlib.rcParams['font.size'] = 12
matplotlib.rcParams['axes.titlesize'] = 14
matplotlib.rcParams['axes.labelsize'] = 12
matplotlib.rcParams['xtick.labelsize'] = 11
matplotlib.rcParams['ytick.labelsize'] = 11
matplotlib.rcParams['legend.fontsize'] = 11

from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure
from matplotlib.ticker import MultipleLocator, FormatStrFormatter

# 关节配色 (高对比度荧光霓虹色)
JOINT_COLORS = [
    "#00E5FF",  # 小指 - 青蓝
    "#76FF03",  # 无名指 - 荧光绿
    "#FFD600",  # 中指 - 亮黄
    "#FF9100",  # 食指 - 橙色
    "#FF5252",  # 拇指屈伸 - 亮红
    "#E040FB",  # 拇指侧摆 - 紫色
]

JOINT_NAMES = [
    "0:小指(Pinky)",
    "1:无名指(Ring)",
    "2:中指(Middle)",
    "3:食指(Index)",
    "4:拇指屈伸(Thumb Flex)",
    "5:拇指侧摆(Thumb Swivel)"
]

# UI 深色暗黑风格 QSS (高可观测性大字排版)
DASHBOARD_QSS = """
QMainWindow {
    background-color: #121218;
}
QWidget {
    background-color: #121218;
    color: #e0e0e0;
    font-family: "Noto Sans CJK SC", "PingFang SC", "Microsoft YaHei", "DejaVu Sans", sans-serif;
    font-size: 14px;
}
QTabWidget::pane {
    border: 1px solid #2a2a3e;
    background-color: #171722;
    border-radius: 8px;
}
QTabBar::tab {
    background-color: #1f1f2e;
    color: #9e9eb0;
    padding: 10px 24px;
    margin-right: 6px;
    border-top-left-radius: 8px;
    border-top-right-radius: 8px;
    font-weight: bold;
    font-size: 15px;
}
QTabBar::tab:selected {
    background-color: #2b2b40;
    color: #00e5ff;
    border-bottom: 3px solid #00e5ff;
}
QTabBar::tab:hover:!selected {
    background-color: #26263a;
    color: #ffffff;
}
QGroupBox {
    border: 1px solid #2c2c42;
    border-radius: 8px;
    margin-top: 14px;
    background-color: #1a1a26;
    font-weight: bold;
    font-size: 14px;
}
QGroupBox::title {
    subcontrol-origin: margin;
    subcontrol-position: top left;
    padding: 0 8px;
    left: 14px;
    color: #00e5ff;
}
QLabel {
    color: #b8b8cc;
}
QPushButton {
    background-color: #2a2a3e;
    color: #ffffff;
    border: 1px solid #444466;
    border-radius: 6px;
    padding: 8px 18px;
    font-weight: bold;
    font-size: 14px;
    min-height: 28px;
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
}
QPushButton#exportBtn {
    background-color: #1b5e20;
    border-color: #4caf50;
    color: #c8e6c9;
    font-weight: bold;
}
QPushButton#exportBtn:hover {
    background-color: #2e7d32;
    border-color: #81c784;
    color: #ffffff;
}
QComboBox {
    background-color: #242436;
    color: #ffffff;
    border: 1px solid #444466;
    border-radius: 6px;
    padding: 6px 12px;
    font-size: 14px;
    font-weight: 500;
    min-width: 140px;
    min-height: 28px;
}
QComboBox:hover {
    border-color: #00e5ff;
}
QComboBox QAbstractItemView {
    background-color: #1a1a26;
    color: #ffffff;
    font-size: 14px;
    selection-background-color: #00b4cc;
}
QStatusBar {
    background-color: #0e0e14;
    color: #a0a0b8;
    border-top: 1px solid #222230;
    font-size: 13px;
    font-weight: 500;
    padding: 6px 12px;
}
"""


# ==============================================================================
# Wi-Fi 物理空口异步监控器 (WifiLinkMonitor)
# ==============================================================================
class WifiLinkMonitor:
    """异步后台监控 Wi-Fi 物理层状态 (信号强度 RSSI、协商比特率、频段)"""
    def __init__(self, iface: str = "wlo1", interval: float = 1.0):
        self.iface = iface
        self.interval = interval
        self.signal_dbm = None
        self.rx_bitrate = None
        self.tx_bitrate = None
        self.freq_mhz = None
        self.ssid = None
        self.running = True
        self.lock = threading.Lock()
        self.thread = threading.Thread(target=self._run, daemon=True, name="WifiLinkMonitor")
        self.thread.start()

    def _run(self):
        while self.running:
            try:
                res = subprocess.run(
                    ["iw", "dev", self.iface, "link"],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.DEVNULL,
                    text=True,
                    timeout=1.5
                )
                if res.returncode == 0:
                    out = res.stdout
                    m_ssid = re.search(r"SSID:\s*(.+)", out)
                    m_freq = re.search(r"freq:\s*([0-9.]+)", out)
                    m_sig = re.search(r"signal:\s*(-?[0-9]+)\s*dBm", out)
                    m_rx = re.search(r"rx bitrate:\s*([0-9.]+)\s*MBit/s", out)
                    m_tx = re.search(r"tx bitrate:\s*([0-9.]+)\s*MBit/s", out)

                    with self.lock:
                        if m_ssid: self.ssid = m_ssid.group(1).strip()
                        if m_freq: self.freq_mhz = float(m_freq.group(1))
                        if m_sig: self.signal_dbm = int(m_sig.group(1))
                        if m_rx: self.rx_bitrate = float(m_rx.group(1))
                        if m_tx: self.tx_bitrate = float(m_tx.group(1))
            except Exception:
                pass
            time.sleep(self.interval)

    def get_snapshot(self):
        with self.lock:
            return {
                "signal_dbm": self.signal_dbm,
                "rx_bitrate": self.rx_bitrate,
                "tx_bitrate": self.tx_bitrate,
                "freq_mhz": self.freq_mhz,
                "ssid": self.ssid
            }

    def stop(self):
        self.running = False


# ==============================================================================
# Tab 1: 网络与链路延迟示波器画布 (LinkOscilloscopeCanvas)
# ==============================================================================
class LinkOscilloscopeCanvas(FigureCanvas):
    """展示 MCU 产生间隔、电脑到达间隔、排队抖动差与突发事件的双层示波器"""
    def __init__(self, parent=None):
        self.figure = Figure(figsize=(9, 6.2), dpi=100)
        self.figure.patch.set_facecolor('#171722')
        super().__init__(self.figure)
        self.setParent(parent)

        self.time_window = 2.0  # 默认 2.0 秒示波窗口
        self.peak_annotations = []
        self.setup_axes()

    def setup_axes(self):
        self.figure.clear()
        self.peak_annotations.clear()

        # 上子图: 间隔与突发时序对比
        self.ax_interval = self.figure.add_subplot(211)
        # 下子图: 排队抖动差与端到端单向延迟
        self.ax_jitter = self.figure.add_subplot(212, sharex=self.ax_interval)

        self._style_sub_axis(self.ax_interval, "【物理到达时序】MCU 硬件产生间隔 vs 电脑内核到达间隔 (ms)", 0, 140)
        self.ax_interval.set_ylabel("到达间隔 (ms)", color='#c0c0d8', fontsize=12, fontweight='bold', labelpad=6)

        self._style_sub_axis(self.ax_jitter, "【链路队列状态】瞬时排队抖动差 (ΔT_PC - ΔT_MCU) 与端到端单向延迟 (ms)", -35, 75)
        self.ax_jitter.set_ylabel("抖动 / 延迟 (ms)", color='#c0c0d8', fontsize=12, fontweight='bold', labelpad=6)
        self.ax_jitter.set_xlabel("示波时间回溯 (秒 / s, 0 表示当前最新时刻)", color='#c0c0d8', fontsize=12, fontweight='bold', labelpad=6)

        # 辅助参考线 (25ms 倍数黄金分割线与常驻徽章)
        self.ax_interval.axhline(25.0, color='#76ff03', linestyle='--', linewidth=1.8, alpha=0.85, label='25ms 基准周期')
        self.ax_interval.text(0.99, 25.0, " 25ms 标称周期 ", transform=self.ax_interval.get_yaxis_transform(),
                              ha='right', va='bottom', fontsize=10, fontweight='bold', color='#76ff03',
                              bbox=dict(boxstyle='square,pad=0.15', fc='#122212', ec='#76ff03', lw=1.0, alpha=0.85))

        self.ax_interval.axhline(50.0, color='#ffb300', linestyle=':', linewidth=1.6, alpha=0.75, label='50ms (2包合包线)')
        self.ax_interval.text(0.99, 50.0, " 50ms (2包合包) ", transform=self.ax_interval.get_yaxis_transform(),
                              ha='right', va='bottom', fontsize=10, fontweight='bold', color='#ffb300',
                              bbox=dict(boxstyle='square,pad=0.15', fc='#221c10', ec='#ffb300', lw=1.0, alpha=0.85))

        self.ax_interval.axhline(75.0, color='#ff9100', linestyle=':', linewidth=1.5, alpha=0.6)
        self.ax_interval.text(0.99, 75.0, " 75ms (3包合包) ", transform=self.ax_interval.get_yaxis_transform(),
                              ha='right', va='bottom', fontsize=10, fontweight='bold', color='#ff9100',
                              bbox=dict(boxstyle='square,pad=0.15', fc='#221610', ec='#ff9100', lw=1.0, alpha=0.85))

        self.ax_interval.axhline(100.0, color='#ff5252', linestyle=':', linewidth=1.8, alpha=0.8, label='100ms (AP信标/4包积压)')
        self.ax_interval.text(0.99, 100.0, " 100ms (AP信标/4包) ", transform=self.ax_interval.get_yaxis_transform(),
                              ha='right', va='bottom', fontsize=10, fontweight='bold', color='#ff5252',
                              bbox=dict(boxstyle='square,pad=0.15', fc='#261212', ec='#ff5252', lw=1.0, alpha=0.85))

        # 零抖动参考线
        self.ax_jitter.axhline(0.0, color='#8888aa', linestyle='--', linewidth=1.5, alpha=0.7, label='0ms 理想无排队基准')

        # 持久化曲线与散点句柄 (线宽全面升级)
        self.line_mcu, = self.ax_interval.plot([], [], color='#76ff03', linestyle='--', linewidth=2.2, alpha=0.88, label='MCU 产生间隔 (ΔT_MCU)')
        self.line_pc, = self.ax_interval.plot([], [], color='#00e5ff', linestyle='-', linewidth=2.8, alpha=0.95, label='电脑内核到达间隔 (ΔT_PC)')
        self.scatter_delays, = self.ax_interval.plot([], [], 'o', color='#ff1744', markersize=11, markeredgecolor='#ffffff', markeredgewidth=1.6, zorder=5, label='链路排队积压 (>40ms)')
        self.scatter_bursts, = self.ax_interval.plot([], [], '^', color='#e040fb', markersize=10, markeredgecolor='#ffffff', markeredgewidth=1.3, zorder=5, label='硬件聚合突发 (<3ms)')

        self.line_jitter, = self.ax_jitter.plot([], [], color='#ffd600', linestyle='-', linewidth=2.5, alpha=0.95, label='瞬时排队抖动差 (Jitter)')
        self.line_latency, = self.ax_jitter.plot([], [], color='#00b0ff', linestyle='-.', linewidth=2.0, alpha=0.85, label='端到端单向延迟估计 (ms)')

        self.ax_interval.legend(loc='upper right', facecolor='#1f1f2e', edgecolor='#444466', fontsize=11, framealpha=0.9)
        self.ax_jitter.legend(loc='upper right', facecolor='#1f1f2e', edgecolor='#444466', fontsize=11, framealpha=0.9)
        self.figure.tight_layout(pad=2.2)

    def _style_sub_axis(self, ax, title_str, y_min, y_max):
        ax.set_facecolor('#14141d')
        ax.set_title(title_str, color='#00e5ff', fontsize=13, fontweight='bold', pad=8)
        ax.set_ylim(y_min, y_max)
        ax.tick_params(colors='#c0c0d8', labelsize=11, width=1.5, length=5)
        for spine in ax.spines.values():
            spine.set_color('#33334d')
            spine.set_linewidth(1.2)
        ax.grid(True, linestyle=':', alpha=0.35, color='#4f4f70')

    def update_data(self, records: list, current_t: float):
        if not records:
            return

        t_min = current_t - self.time_window
        valid = [r for r in records if r["t_host"] >= t_min]
        if not valid:
            return

        t_rel = [r["t_host"] - current_t for r in valid]
        delta_mcu = [r["delta_mcu_ms"] for r in valid]
        delta_pc = [r["delta_pc_ms"] for r in valid]
        jitter = [r["queue_jitter_ms"] for r in valid]
        latency = [r["latency_est_ms"] for r in valid]

        # 提取延迟与突发散点
        delay_t, delay_v = [], []
        burst_t, burst_v = [], []
        for r, t in zip(valid, t_rel):
            if r["is_gap"]:
                delay_t.append(t)
                delay_v.append(r["delta_pc_ms"])
            elif r["is_burst"]:
                burst_t.append(t)
                burst_v.append(r["delta_pc_ms"])

        # 更新曲线数据
        self.line_mcu.set_data(t_rel, delta_mcu)
        self.line_pc.set_data(t_rel, delta_pc)
        self.scatter_delays.set_data(delay_t, delay_v)
        self.scatter_bursts.set_data(burst_t, burst_v)

        self.line_jitter.set_data(t_rel, jitter)
        self.line_latency.set_data(t_rel, latency)

        # X 轴动态滚轴
        self.ax_interval.set_xlim(-self.time_window, 0.05)
        self.ax_jitter.set_xlim(-self.time_window, 0.05)

        # 自适应 Y 轴动态伸缩 (防止超大延迟爆出视野)
        max_pc = max(delta_pc) if delta_pc else 50.0
        if max_pc > 130:
            self.ax_interval.set_ylim(0, min(max_pc * 1.18, 350))
        else:
            self.ax_interval.set_ylim(0, 140)

        # ----------------------------------------------------------------------
        # 核心亮点: 动态峰值数值 Callout 标注 (免去用户肉眼对齐 Y 轴)
        # ----------------------------------------------------------------------
        for ann in self.peak_annotations:
            try:
                ann.remove()
            except Exception:
                pass
        self.peak_annotations.clear()

        # 筛选窗口内的异常积压峰值 (> 40ms)
        peak_candidates = []
        for i in range(len(valid)):
            r = valid[i]
            v = r["delta_pc_ms"]
            if v >= 40.0:
                t = t_rel[i]
                # 检查局部极大值 (比前后点都大或相等)
                is_local_max = True
                if i > 0 and valid[i - 1]["delta_pc_ms"] > v:
                    is_local_max = False
                if i < len(valid) - 1 and valid[i + 1]["delta_pc_ms"] > v:
                    is_local_max = False
                if is_local_max:
                    peak_candidates.append((t, v, r["queue_jitter_ms"]))

        # 如果没有严格局部极大值，但有点大于40ms，退化为取全部 >40ms 点
        if not peak_candidates and any(r["delta_pc_ms"] >= 40.0 for r in valid):
            peak_candidates = [(t_rel[i], valid[i]["delta_pc_ms"], valid[i]["queue_jitter_ms"])
                               for i in range(len(valid)) if valid[i]["delta_pc_ms"] >= 40.0]

        # 降序排序，至多在视野内标注前 5 个最显著的大延迟峰值
        peak_candidates.sort(key=lambda x: x[1], reverse=True)
        top_peaks = peak_candidates[:5]

        for t_val, v_val, jitter_val in top_peaks:
            ann_text = f"▲ {v_val:.1f}ms\n(+{jitter_val:.1f}ms)" if jitter_val > 0 else f"▲ {v_val:.1f}ms"
            ann = self.ax_interval.annotate(
                ann_text,
                xy=(t_val, v_val),
                xytext=(0, 15),
                textcoords="offset points",
                ha="center",
                va="bottom",
                fontsize=11,
                fontweight="bold",
                color="#ffffff",
                bbox=dict(boxstyle="round,pad=0.3", fc="#3b1010", ec="#ff5252", lw=1.5, alpha=0.92),
                arrowprops=dict(arrowstyle="->", color="#ff5252", lw=1.5)
            )
            self.peak_annotations.append(ann)

        self.draw_idle()


# ==============================================================================
# Tab 2: 手势遥测与灵巧手控制曲线画布 (MotionCanvas)
# ==============================================================================
class MotionCanvas(FigureCanvas):
    """展示 6 自由度手指动作控制轨迹与网络抖动因果关联"""
    def __init__(self, parent=None):
        self.figure = Figure(figsize=(9, 6.2), dpi=100)
        self.figure.patch.set_facecolor('#171722')
        super().__init__(self.figure)
        self.setParent(parent)

        self.time_window = 2.0
        self.setup_axes()

    def setup_axes(self):
        self.figure.clear()
        self.ax_motion = self.figure.add_subplot(111)
        self.ax_motion.set_facecolor('#14141d')
        self.ax_motion.set_title("【动作跟随】6 自由度灵巧手目标控制曲线 (0 ~ 1000 行程)", color='#00e5ff', fontsize=14, fontweight='bold', pad=10)
        self.ax_motion.set_ylim(-20, 1050)
        self.ax_motion.set_ylabel("目标控制量 (0 ~ 1000)", color='#c0c0d8', fontsize=12, fontweight='bold', labelpad=6)
        self.ax_motion.set_xlabel("示波时间回溯 (秒 / s, 0 表示当前最新时刻)", color='#c0c0d8', fontsize=12, fontweight='bold', labelpad=6)
        self.ax_motion.tick_params(colors='#c0c0d8', labelsize=11, width=1.5, length=5)
        for spine in self.ax_motion.spines.values():
            spine.set_color('#33334d')
            spine.set_linewidth(1.2)
        self.ax_motion.grid(True, linestyle='-', alpha=0.25, color='#4f4f70')

        self.lines_joint = []
        for j in range(6):
            c = JOINT_COLORS[j % len(JOINT_COLORS)]
            lj, = self.ax_motion.plot([], [], color=c, linestyle='-', linewidth=2.8, alpha=0.92, label=JOINT_NAMES[j])
            self.lines_joint.append(lj)

        self.ax_motion.legend(loc='upper right', facecolor='#1f1f2e', edgecolor='#444466', fontsize=11, framealpha=0.9, ncol=2)
        self.figure.tight_layout(pad=2.2)

    def update_data(self, records: list, current_t: float):
        if not records:
            return

        t_min = current_t - self.time_window
        valid = [r for r in records if r["t_host"] >= t_min]
        if not valid:
            return

        t_rel = [r["t_host"] - current_t for r in valid]
        for j in range(6):
            angles_j = [r["target_angles"][j] if len(r["target_angles"]) > j else 0 for r in valid]
            self.lines_joint[j].set_data(t_rel, angles_j)

        self.ax_motion.set_xlim(-self.time_window, 0.05)
        self.draw_idle()


# ==============================================================================
# Tab 3: 到达间隔统计直方图画布 (HistogramCanvas)
# ==============================================================================
class HistogramCanvas(FigureCanvas):
    """实时统计电脑接收间隔分布，清晰体现 25ms 基准、50ms/100ms 积压与 0ms 突发"""
    def __init__(self, parent=None):
        self.figure = Figure(figsize=(9, 6.2), dpi=100)
        self.figure.patch.set_facecolor('#171722')
        super().__init__(self.figure)
        self.setParent(parent)
        self.setup_axes()

    def setup_axes(self):
        self.figure.clear()
        self.ax_hist = self.figure.add_subplot(111)
        self.ax_hist.set_facecolor('#14141d')
        self.ax_hist.set_title("【全时段到达间隔统计分布】(25ms标称 / 50ms合包 / 100ms信标 / 0ms突发聚集)", color='#00e5ff', fontsize=14, fontweight='bold', pad=10)
        self.ax_hist.set_xlabel("接收到达间隔区间 (毫秒 / ms)", color='#c0c0d8', fontsize=13, fontweight='bold', labelpad=8)
        self.ax_hist.set_ylabel("命中帧数 (Frames)", color='#c0c0d8', fontsize=13, fontweight='bold', labelpad=8)
        self.ax_hist.tick_params(colors='#c0c0d8', labelsize=11, width=1.5, length=5)
        for spine in self.ax_hist.spines.values():
            spine.set_color('#33334d')
            spine.set_linewidth(1.2)
        self.figure.tight_layout(pad=2.2)

    def update_data(self, records: list):
        if not records or len(records) < 10:
            return

        delays = [r["delta_pc_ms"] for r in records]
        self.ax_hist.clear()
        self.ax_hist.set_facecolor('#14141d')
        self.ax_hist.set_title("【全时段到达间隔统计分布】(25ms标称 / 50ms合包 / 100ms信标 / 0ms突发聚集)", color='#00e5ff', fontsize=14, fontweight='bold', pad=10)
        self.ax_hist.set_xlabel("接收到达间隔区间 (毫秒 / ms)", color='#c0c0d8', fontsize=13, fontweight='bold', labelpad=8)
        self.ax_hist.set_ylabel("命中帧数 (Frames)", color='#c0c0d8', fontsize=13, fontweight='bold', labelpad=8)
        self.ax_hist.tick_params(colors='#c0c0d8', labelsize=11, width=1.5, length=5)
        for spine in self.ax_hist.spines.values():
            spine.set_color('#33334d')
            spine.set_linewidth(1.2)
        self.ax_hist.grid(True, linestyle=':', alpha=0.35, color='#4f4f70')

        # 精确划分关键间隔区间
        bins = [0, 3, 15, 20, 27, 35, 45, 60, 70, 85, 95, 115, 140, 200]
        n, _, patches = self.ax_hist.hist(delays, bins=bins, rwidth=0.85, edgecolor='#222233', linewidth=1.2)

        # 上色：20~27ms 绿色(正常)，<3ms 紫色(突发)，45~65ms 橙色(50ms合包)，>65ms 红色(大延迟)
        for i, patch in enumerate(patches):
            b_left = bins[i]
            if 20 <= b_left < 27:
                patch.set_facecolor('#76ff03')  # 正常 25ms
            elif b_left < 3:
                patch.set_facecolor('#e040fb')  # 微秒聚合突发
            elif 45 <= b_left < 65:
                patch.set_facecolor('#ffb300')  # 50ms 合包积压
            elif b_left >= 65:
                patch.set_facecolor('#ff5252')  # 严重排队延迟
            else:
                patch.set_facecolor('#00b0ff')

        # ----------------------------------------------------------------------
        # 直方图柱顶数值与百分比大字标注
        # ----------------------------------------------------------------------
        total_frames = len(delays)
        max_h = max(n) if len(n) > 0 and max(n) > 0 else 1
        for i, (count, patch) in enumerate(zip(n, patches)):
            if count > 0:
                pct = (count / total_frames) * 100.0
                x_pos = patch.get_x() + patch.get_width() / 2.0
                y_pos = patch.get_height() + max_h * 0.02
                text_label = f"{int(count)}\n({pct:.1f}%)" if (count > 5 or pct >= 1.0) else f"{int(count)}"
                self.ax_hist.text(
                    x_pos, y_pos, text_label,
                    ha='center', va='bottom',
                    fontsize=10, fontweight='bold',
                    color='#ffffff'
                )

        self.ax_hist.set_ylim(0, max_h * 1.20)

        # 关键物理参考线
        self.ax_hist.axvline(25.0, color='#76ff03', linestyle='--', linewidth=2.0, alpha=0.85, label='25ms MCU标称周期')
        self.ax_hist.axvline(50.0, color='#ffb300', linestyle=':', linewidth=1.8, alpha=0.8, label='50ms (2包合包积压)')
        self.ax_hist.axvline(100.0, color='#ff5252', linestyle=':', linewidth=1.8, alpha=0.8, label='100ms (AP信标/4包积压)')
        self.ax_hist.legend(loc='upper right', facecolor='#1f1f2e', edgecolor='#444466', fontsize=11, framealpha=0.9)

        self.draw_idle()


# ==============================================================================
# 遥操示波仪表盘主窗口 (TeleopDashboardWindow)
# ==============================================================================
class TeleopDashboardWindow(QMainWindow):
    """双手协同遥操作系统 - 全链路延迟与时序示波器仪表盘"""
    def __init__(self, left_glove, right_glove, wifi_iface="wlo1", parent=None):
        super().__init__(parent)
        self.left_glove = left_glove
        self.right_glove = right_glove
        self.wifi_monitor = WifiLinkMonitor(iface=wifi_iface, interval=1.0)

        self.current_glove = self.left_glove
        self.is_paused = False
        self.current_time_window = 2.0

        self.init_ui()

        # 30Hz 异步刷新定时器 (约 33ms 一帧，极致平滑且低 CPU 占用)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.on_timer_tick)
        self.timer.start(33)

    def init_ui(self):
        self.setWindowTitle("双手协同遥操作系统 - 全链路延迟与微观时序示波仪表盘 (Teleop UDP Scope & Diagnostics)")
        self.resize(1440, 920)
        self.setStyleSheet(DASHBOARD_QSS)

        central_widget = QWidget(self)
        self.setCentralWidget(central_widget)
        main_layout = QVBoxLayout(central_widget)
        main_layout.setContentsMargins(14, 12, 14, 12)
        main_layout.setSpacing(12)

        # 1. 顶部四大工业级高对比度大字 KPI 监控看板
        top_banner = self._create_kpi_banner()
        main_layout.addWidget(top_banner)

        # 2. 中部多选项卡示波器
        self.tabs = QTabWidget()
        self.canvas_link = LinkOscilloscopeCanvas(self)
        self.canvas_motion = MotionCanvas(self)
        self.canvas_hist = HistogramCanvas(self)

        self.tabs.addTab(self.canvas_link, "🌐 网络链路时序示波器 (到达间隔 / 抖动 / 突发 / 峰值标注)")
        self.tabs.addTab(self.canvas_motion, "🖐️ 手势遥测与灵巧手控制曲线 (6 DOF 跟随)")
        self.tabs.addTab(self.canvas_hist, "📊 到达间隔全时段统计分布 (直方图 / 占比)")
        main_layout.addWidget(self.tabs, stretch=1)

        # 3. 底部控制与诊断工具栏
        bottom_toolbar = self._create_bottom_toolbar()
        main_layout.addWidget(bottom_toolbar)

        # 状态栏
        self.statusBar = QStatusBar()
        self.setStatusBar(self.statusBar)
        self.statusBar.showMessage("✅ 示波器已就绪，正在实时监听数据流...")

    def _create_kpi_card(self, title_text: str, title_color: str):
        """创建独立的工业级大字 KPI 卡片容器"""
        card = QFrame()
        card.setStyleSheet("QFrame { background-color: #181826; border: 1px solid #2e2e46; border-radius: 8px; }")
        card_layout = QVBoxLayout(card)
        card_layout.setContentsMargins(14, 10, 14, 10)
        card_layout.setSpacing(4)

        lbl_title = QLabel(title_text)
        lbl_title.setStyleSheet(f"font-weight: bold; color: {title_color}; font-size: 13px;")

        lbl_hero = QLabel("--")
        lbl_hero.setStyleSheet(f"font-weight: 900; color: {title_color}; font-size: 23px; font-family: monospace;")

        lbl_sub = QLabel("--")
        lbl_sub.setStyleSheet("color: #b0b0c8; font-family: monospace; font-size: 12px;")

        card_layout.addWidget(lbl_title)
        card_layout.addWidget(lbl_hero)
        card_layout.addWidget(lbl_sub)
        return card, lbl_title, lbl_hero, lbl_sub

    def _create_kpi_banner(self) -> QWidget:
        banner = QWidget()
        layout = QHBoxLayout(banner)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(12)

        # 4 大工业级大字 KPI 看板
        card1, self.kpi_flow_title, self.kpi_flow_hero, self.kpi_flow_sub = self._create_kpi_card("🖐️ [左手 0x0001] 数据流", "#00e5ff")
        card2, self.kpi_wifi_title, self.kpi_wifi_hero, self.kpi_wifi_sub = self._create_kpi_card("📡 Wi-Fi 物理空口指标", "#76ff03")
        card3, self.kpi_cadence_title, self.kpi_cadence_hero, self.kpi_cadence_sub = self._create_kpi_card("⏱️ 瞬时到达时序 (ΔT_PC)", "#ffd600")
        card4, self.kpi_anomaly_title, self.kpi_anomaly_hero, self.kpi_anomaly_sub = self._create_kpi_card("🚨 链路异常深度裁决", "#ff5252")

        layout.addWidget(card1, 1)
        layout.addWidget(card2, 1)
        layout.addWidget(card3, 1)
        layout.addWidget(card4, 1)

        return banner

    def _create_bottom_toolbar(self) -> QWidget:
        toolbar = QWidget()
        layout = QHBoxLayout(toolbar)
        layout.setContentsMargins(2, 4, 2, 4)
        layout.setSpacing(14)

        # 目标通道选择
        lbl_target = QLabel("🎯 观察目标:")
        lbl_target.setStyleSheet("font-size: 14px; font-weight: bold; color: #00e5ff;")
        layout.addWidget(lbl_target)

        self.combo_target = QComboBox()
        self.combo_target.addItem("左手手套 (0x0001 - Inspire)", "left")
        self.combo_target.addItem("右手手套 (0x0002 - Linker)", "right")
        self.combo_target.currentIndexChanged.connect(self.on_target_changed)
        layout.addWidget(self.combo_target)

        # 时间窗口缩放
        lbl_window = QLabel("⏱️ 示波窗口:")
        lbl_window.setStyleSheet("font-size: 14px; font-weight: bold; color: #ffd600;")
        layout.addWidget(lbl_window)

        self.combo_window = QComboBox()
        for sec in [0.5, 1.0, 2.0, 5.0, 10.0, 30.0]:
            self.combo_window.addItem(f"{sec:.1f} 秒", sec)
        self.combo_window.setCurrentIndex(2)  # 默认 2.0 秒
        self.combo_window.currentIndexChanged.connect(self.on_window_changed)
        layout.addWidget(self.combo_window)

        layout.addStretch(1)

        # 暂停/继续
        self.btn_pause = QPushButton("⏸️ 暂停监控 (Space)")
        self.btn_pause.setCheckable(True)
        self.btn_pause.setMinimumHeight(36)
        self.btn_pause.clicked.connect(self.on_pause_clicked)
        layout.addWidget(self.btn_pause)

        # 快照证据导出
        self.btn_export = QPushButton("📸 导出最近 30 秒链路证据 (CSV + 截图)")
        self.btn_export.setObjectName("exportBtn")
        self.btn_export.setMinimumHeight(36)
        self.btn_export.clicked.connect(self.export_evidence_snapshot)
        layout.addWidget(self.btn_export)

        return toolbar

    def keyPressEvent(self, event: QtGui.QKeyEvent):
        if event.key() == Qt.Key_Space:
            self.btn_pause.setChecked(not self.btn_pause.isChecked())
            self.on_pause_clicked()
        else:
            super().keyPressEvent(event)

    def on_target_changed(self, idx: int):
        data = self.combo_target.currentData()
        self.current_glove = self.left_glove if data == "left" else self.right_glove
        self.kpi_flow_title.setText(f"🖐️ [{self.current_glove.name} 0x{self.current_glove.expected_dev_id:04X}] 数据流")

    def on_window_changed(self, idx: int):
        self.current_time_window = float(self.combo_window.currentData())
        self.canvas_link.time_window = self.current_time_window
        self.canvas_motion.time_window = self.current_time_window

    def on_pause_clicked(self):
        self.is_paused = self.btn_pause.isChecked()
        self.btn_pause.setText("▶️ 继续监控 (Space)" if self.is_paused else "⏸️ 暂停监控 (Space)")
        self.statusBar.showMessage("⏸️ 监控已暂停，波形已冻结。" if self.is_paused else "▶️ 监控已恢复实时采集。")

    def on_timer_tick(self):
        # 1. 刷新 Wi-Fi 空口 KPI
        wifi_data = self.wifi_monitor.get_snapshot()
        sig_val = wifi_data['signal_dbm']
        freq_val = wifi_data['freq_mhz']
        rx_val = wifi_data['rx_bitrate']
        tx_val = wifi_data['tx_bitrate']

        sig_str = f"{sig_val} dBm" if sig_val is not None else "-- dBm"
        freq_str = f"{freq_val:.0f}MHz" if freq_val is not None else "--"
        rx_str = f"{rx_val:.1f}M" if rx_val is not None else "--"
        tx_str = f"{tx_val:.1f}M" if tx_val is not None else "--"

        self.kpi_wifi_hero.setText(sig_str)
        if sig_val is not None:
            if sig_val >= -55:
                self.kpi_wifi_hero.setStyleSheet("font-weight: 900; color: #76ff03; font-size: 23px; font-family: monospace;")
            elif sig_val >= -72:
                self.kpi_wifi_hero.setStyleSheet("font-weight: 900; color: #ffd600; font-size: 23px; font-family: monospace;")
            else:
                self.kpi_wifi_hero.setStyleSheet("font-weight: 900; color: #ff5252; font-size: 23px; font-family: monospace;")
        self.kpi_wifi_sub.setText(f"频段: {freq_str} | Rx: {rx_str} | Tx: {tx_str}")

        # 2. 获取当前手套数据
        glove = self.current_glove
        with glove.history_lock:
            records = list(glove.history_records)

        stats = glove.stats
        total = stats.get("total_frames", 0)
        lost = stats.get("lost_packets", 0)
        delays = stats.get("link_delays", 0)
        bursts = stats.get("link_bursts", 0)
        mcu_stalls = stats.get("mcu_stalls", 0)

        rate = (glove.rx_count / max(1, (time.time() - glove.host_base_time))) if glove.host_base_time else 0.0
        rate_str = f"{rate:.1f} Hz" if glove.host_base_time else "-- Hz"
        loss_pct = (lost / max(1, total + lost) * 100.0)
        delay_pct = (delays / max(1, total) * 100.0)
        burst_pct = (bursts / max(1, total) * 100.0)

        conn_badge = "🟢 在线" if glove.is_connected() else "🔴 断线"
        self.kpi_flow_hero.setText(f"{rate_str}  {conn_badge}")
        self.kpi_flow_sub.setText(f"序号: #{stats.get('last_seq', 0)} | 总帧: {total} | 丢包: {lost} ({loss_pct:.2f}%)")

        mcu_dt = stats.get('last_delta_mcu', 25.0)
        pc_dt = stats.get('last_delta_pc', 25.0)
        jitter = stats.get('last_jitter', 0.0)

        self.kpi_cadence_hero.setText(f"{pc_dt:.1f} ms")
        if pc_dt > 40.0:
            self.kpi_cadence_hero.setStyleSheet("font-weight: 900; color: #ff5252; font-size: 23px; font-family: monospace;")
        elif pc_dt < 5.0:
            self.kpi_cadence_hero.setStyleSheet("font-weight: 900; color: #e040fb; font-size: 23px; font-family: monospace;")
        else:
            self.kpi_cadence_hero.setStyleSheet("font-weight: 900; color: #76ff03; font-size: 23px; font-family: monospace;")

        mcu_status = "🟢准时" if abs(mcu_dt - 25.0) < 3.0 else f"🔴跳变({mcu_dt:.1f}ms)"
        self.kpi_cadence_sub.setText(f"MCU硬件: {mcu_dt:.1f}ms ({mcu_status}) | 抖动: {jitter:+5.2f}ms")

        total_anomalies = delays + bursts + mcu_stalls
        if total_anomalies == 0:
            self.kpi_anomaly_hero.setText("0 异常 (0.0%)")
            self.kpi_anomaly_hero.setStyleSheet("font-weight: 900; color: #76ff03; font-size: 23px; font-family: monospace;")
        else:
            self.kpi_anomaly_hero.setText(f"{delays}次积压 ({delay_pct:.1f}%)")
            if delay_pct > 3.0:
                self.kpi_anomaly_hero.setStyleSheet("font-weight: 900; color: #ff5252; font-size: 23px; font-family: monospace;")
            else:
                self.kpi_anomaly_hero.setStyleSheet("font-weight: 900; color: #ffd600; font-size: 23px; font-family: monospace;")

        self.kpi_anomaly_sub.setText(f"排队延迟: {delays}次 | 聚合突发: {bursts}次 | MCU卡顿: {mcu_stalls}")

        if self.is_paused or not records:
            return

        now = time.time()
        # 3. 驱动子图更新
        curr_tab = self.tabs.currentIndex()
        if curr_tab == 0:
            self.canvas_link.update_data(records, now)
        elif curr_tab == 1:
            self.canvas_motion.update_data(records, now)
        elif curr_tab == 2:
            self.canvas_hist.update_data(records)

    def export_evidence_snapshot(self):
        """将最近 30 秒的完整链路指标导出为 CSV，并截屏保存为高清 PNG"""
        timestamp_str = datetime.now().strftime("%Y%m%d_%H%M%S")
        csv_filename = f"teleop_link_evidence_{self.current_glove.name}_{timestamp_str}.csv"
        png_filename = f"teleop_link_scope_{self.current_glove.name}_{timestamp_str}.png"

        glove = self.current_glove
        with glove.history_lock:
            records = list(glove.history_records)

        cutoff = time.time() - 30.0
        snapshot_records = [r for r in records if r["t_host"] >= cutoff]

        # 1. 导出 CSV
        try:
            with open(csv_filename, "w", newline="", encoding="utf-8") as f:
                writer = csv.writer(f)
                writer.writerow([
                    "Host_Wall_Time", "Target_Device", "Frame_Seq", "Delta_Seq",
                    "MCU_Timestamp_ms", "Delta_MCU_ms", "Delta_PC_ms", "Queue_Jitter_ms",
                    "Latency_Est_ms", "Is_Link_Delay", "Is_Burst", "Is_Lost"
                ])
                for r in snapshot_records:
                    t_iso = datetime.fromtimestamp(r["t_host"]).strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
                    writer.writerow([
                        t_iso, glove.name, r["seq"], r["delta_seq"],
                        r["ts_ms"], f"{r['delta_mcu_ms']:.3f}", f"{r['delta_pc_ms']:.3f}",
                        f"{r['queue_jitter_ms']:.3f}", f"{r['latency_est_ms']:.3f}",
                        r["is_gap"], r["is_burst"], r["is_lost"]
                    ])
        except Exception as e:
            self.statusBar.showMessage(f"❌ 导出 CSV 失败: {e}")
            return

        # 2. 导出当前图表高清截图
        try:
            current_canvas = self.canvas_link if self.tabs.currentIndex() == 0 else (self.canvas_motion if self.tabs.currentIndex() == 1 else self.canvas_hist)
            current_canvas.figure.savefig(png_filename, dpi=180, facecolor=current_canvas.figure.get_facecolor())
        except Exception as e:
            self.statusBar.showMessage(f"⚠️ CSV 导出成功但截图保存失败: {e}")
            return

        msg = f"📸 证据快照已成功导出: {csv_filename} & {png_filename}"
        print(f"\n{msg}")
        self.statusBar.showMessage(msg, 10000)

    def closeEvent(self, event):
        self.timer.stop()
        self.wifi_monitor.stop()
        event.accept()
