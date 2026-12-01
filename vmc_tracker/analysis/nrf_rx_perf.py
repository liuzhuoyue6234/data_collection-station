#!/usr/bin/env python3
"""测试 SlimeNRF（nRF52840）动捕接收器的接收性能。

通过 SolarXR（ws://127.0.0.1:21110）订阅各无线追踪器的：
  - TPS：Server 侧实测包率（端到端，含 USB 送达）
  - status：OK / TIMED_OUT 等（约 2 s 无旋转包即超时）
  - packet_loss / packets_received / packets_lost：固件状态包上报的窗口丢包
  - RSSI：信号强度（dBm）

用来在增减外设（手套 / 相机 / 雷达等）时对照接收成功率，判断该外设对接收器的影响。
背景见 station/docs/slimevr_tracker_timeout_usb_interference.md。

前提：SlimeVR Server 已运行并占用 21110；USB 上有 1209:7690（SlimeNRF）。

用法：
  # 单次测量，结果写入 analysis/nrf_rx_runs/<时间>_<label>.json
  .venv/bin/python analysis/nrf_rx_perf.py --label baseline --duration 30

  # 加外设后再测，并与上一组对照
  .venv/bin/python analysis/nrf_rx_perf.py --label +gloves --duration 30 \\
      --compare analysis/nrf_rx_runs/<baseline>.json

  # 交互扫参：每换一组外设按回车测一次，结束后打印汇总表
  .venv/bin/python analysis/nrf_rx_perf.py --sweep --duration 20

  # 实时刷新（Ctrl+C 结束）
  .venv/bin/python analysis/nrf_rx_perf.py --live
"""

from __future__ import annotations

import argparse
import asyncio
import json
import math
import os
import statistics
import struct
import subprocess
import sys
import time
from collections import defaultdict
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Any

import flatbuffers

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from station.third_party.solarxr_py import all_generated as S  # noqa: E402

STATUS_NAME = {
    S.TrackerStatus.NONE: "NONE",
    S.TrackerStatus.DISCONNECTED: "DISCONNECTED",
    S.TrackerStatus.OK: "OK",
    S.TrackerStatus.BUSY: "BUSY",
    S.TrackerStatus.ERROR: "ERROR",
    S.TrackerStatus.OCCLUDED: "OCCLUDED",
    S.TrackerStatus.TIMED_OUT: "TIMED_OUT",
}
BODY_PARTS = {v: k for k, v in vars(S.BodyPart).items()
              if not k.startswith("_") and isinstance(v, int)}
MCU_NAME = {v: k for k, v in vars(S.McuType).items()
            if not k.startswith("_") and isinstance(v, int)}

SLIMENRF_VID_PID = "1209:7690"
DEFAULT_URL = "ws://127.0.0.1:21110"
DEFAULT_EXPECTED_HZ = 100.0
DEFAULT_OUT_DIR = ROOT / "analysis" / "nrf_rx_runs"


# --------------------------------------------------------------------------- SolarXR
def start_tracker_feed_message(min_interval_ms: int) -> bytes:
    """MessageBundle{StartDataFeed{[DataFeedConfig{device+tracker masks}]}}。"""
    b = flatbuffers.Builder(512)

    S.TrackerDataMaskStart(b)
    S.TrackerDataMaskAddInfo(b, True)
    S.TrackerDataMaskAddStatus(b, True)
    S.TrackerDataMaskAddRotation(b, True)
    S.TrackerDataMaskAddTps(b, True)
    tracker_mask = S.TrackerDataMaskEnd(b)

    S.DeviceDataMaskStart(b)
    S.DeviceDataMaskAddTrackerData(b, tracker_mask)
    S.DeviceDataMaskAddDeviceData(b, True)
    device_mask = S.DeviceDataMaskEnd(b)

    S.DataFeedConfigStart(b)
    S.DataFeedConfigAddMinimumTimeSinceLast(b, int(min_interval_ms))
    S.DataFeedConfigAddDataMask(b, device_mask)
    S.DataFeedConfigAddBoneMask(b, False)
    cfg = S.DataFeedConfigEnd(b)

    S.StartDataFeedStartDataFeedsVector(b, 1)
    b.PrependUOffsetTRelative(cfg)
    feeds = b.EndVector()
    S.StartDataFeedStart(b)
    S.StartDataFeedAddDataFeeds(b, feeds)
    start = S.StartDataFeedEnd(b)

    S.DataFeedMessageHeaderStart(b)
    S.DataFeedMessageHeaderAddMessageType(b, S.DataFeedMessage.StartDataFeed)
    S.DataFeedMessageHeaderAddMessage(b, start)
    header = S.DataFeedMessageHeaderEnd(b)

    S.MessageBundleStartDataFeedMsgsVector(b, 1)
    b.PrependUOffsetTRelative(header)
    msgs = b.EndVector()
    S.MessageBundleStart(b)
    S.MessageBundleAddDataFeedMsgs(b, msgs)
    b.Finish(S.MessageBundleEnd(b))
    return bytes(b.Output())


def _as_str(v) -> str | None:
    """FlatBuffers String 在部分环境下返回 bytes，统一成 str。"""
    if v is None:
        return None
    if isinstance(v, bytes):
        return v.decode("utf-8", errors="replace")
    return str(v)


def _tracker_key(tid) -> str:
    if tid is None:
        return "?"
    did = tid.DeviceId()
    dev = did.Id() if did is not None else "?"
    return f"{dev}/{tid.TrackerNum()}"


# FlatBuffers 访问越界时常见；Server 偶发截断帧不应让整次测量崩掉。
_FB_PARSE_ERRORS = (struct.error, IndexError, TypeError, AttributeError, ValueError)


class _CorruptFeedFrame(Exception):
    """单帧 FlatBuffers 损坏/截断。"""


def parse_tracker_update(data: bytes) -> list[dict]:
    """解析 DataFeedUpdate → 每颗物理追踪器一条快照。

    损坏或截断的帧抛 `_CorruptFeedFrame`；正常但无 IMU 更新则返回 []。
    """
    if not data or len(data) < 8:
        raise _CorruptFeedFrame("frame too short")
    out: list[dict] = []
    try:
        mb = S.MessageBundle.GetRootAs(data, 0)
        n_msgs = mb.DataFeedMsgsLength()
    except _FB_PARSE_ERRORS as exc:
        raise _CorruptFeedFrame(str(exc)) from exc

    for i in range(n_msgs):
        try:
            h = mb.DataFeedMsgs(i)
            if h is None or h.MessageType() != S.DataFeedMessage.DataFeedUpdate:
                continue
            tab = h.Message()
            if tab is None:
                continue
            upd = S.DataFeedUpdate()
            upd.Init(tab.Bytes, tab.Pos)
            n_devs = upd.DevicesLength()
        except _FB_PARSE_ERRORS as exc:
            raise _CorruptFeedFrame(str(exc)) from exc

        for j in range(n_devs):
            try:
                dev = upd.Devices(j)
                if dev is None:
                    continue
                did = dev.Id()
                device_id = int(did.Id()) if did is not None else -1
                hw = dev.HardwareInfo()
                hs = dev.HardwareStatus()
                board = None
                if hw is not None:
                    board = _as_str(hw.BoardType()) or _as_str(hw.DisplayName())
                device_meta = {
                    "device_id": device_id,
                    "device_name": _as_str(dev.CustomName()),
                    "mcu": MCU_NAME.get(hw.McuId(), str(hw.McuId())) if hw else None,
                    "hw_id": _as_str(hw.HardwareIdentifier()) if hw else None,
                    "fw": _as_str(hw.FirmwareVersion()) if hw else None,
                    "board": board,
                }
                hw_status = {}
                if hs is not None:
                    hw_status = {
                        "packet_loss": hs.PacketLoss(),
                        "packets_lost": hs.PacketsLost(),
                        "packets_received": hs.PacketsReceived(),
                        "rssi": hs.Rssi(),
                        "battery_pct": hs.BatteryPctEstimate(),
                        "battery_v": hs.BatteryVoltage(),
                        "temp_c": hs.McuTemp(),
                    }
                for k in range(dev.TrackersLength()):
                    tr = dev.Trackers(k)
                    if tr is None:
                        continue
                    info = tr.Info()
                    # 跳过合成骨 / 非 IMU（只看无线物理追踪器）
                    if info is not None and (info.IsComputed() or not info.IsImu()):
                        continue
                    body = BODY_PARTS.get(info.BodyPart(), "NONE") if info else "NONE"
                    name = None
                    if info is not None:
                        name = _as_str(info.CustomName()) or _as_str(info.DisplayName())
                    rot = tr.Rotation()
                    out.append({
                        **device_meta,
                        "key": _tracker_key(tr.TrackerId()),
                        "name": name,
                        "body_part": body,
                        "status": int(tr.Status()),
                        "status_name": STATUS_NAME.get(int(tr.Status()), str(tr.Status())),
                        "tps": tr.Tps(),
                        "rotation": (rot.X(), rot.Y(), rot.Z(), rot.W()) if rot else None,
                        **hw_status,
                    })
            except _FB_PARSE_ERRORS:
                # 单设备字段坏了：跳过该设备，继续同帧其它设备
                continue
    return out


# --------------------------------------------------------------------------- USB 环境快照
def snapshot_usb() -> dict:
    """记录当前 USB 树与 SlimeNRF 是否在线，便于对照外设组合。"""
    out: dict[str, Any] = {"slimenrf_vid_pid": SLIMENRF_VID_PID, "slimenrf_present": False}
    try:
        lsusb = subprocess.run(["lsusb"], capture_output=True, text=True, timeout=3)
        out["lsusb"] = lsusb.stdout.strip().splitlines()
        out["slimenrf_present"] = any(SLIMENRF_VID_PID in line for line in out["lsusb"])
    except (OSError, subprocess.TimeoutExpired) as exc:
        out["lsusb_error"] = str(exc)
    try:
        tree = subprocess.run(["lsusb", "-t"], capture_output=True, text=True, timeout=3)
        out["lsusb_t"] = tree.stdout.strip()
    except (OSError, subprocess.TimeoutExpired):
        pass
    return out


# --------------------------------------------------------------------------- 统计
def _pct(sorted_vals: list[float], p: float) -> float | None:
    if not sorted_vals:
        return None
    if len(sorted_vals) == 1:
        return sorted_vals[0]
    k = (len(sorted_vals) - 1) * (p / 100.0)
    f = math.floor(k)
    c = math.ceil(k)
    if f == c:
        return sorted_vals[int(k)]
    return sorted_vals[f] * (c - k) + sorted_vals[c] * (k - f)


def _stats(vals: list[float]) -> dict:
    vals = [float(v) for v in vals if v is not None and math.isfinite(float(v))]
    if not vals:
        return {"n": 0}
    s = sorted(vals)
    return {
        "n": len(s),
        "mean": round(statistics.fmean(s), 3),
        "min": round(s[0], 3),
        "p5": round(_pct(s, 5) or 0.0, 3),
        "p50": round(_pct(s, 50) or 0.0, 3),
        "p95": round(_pct(s, 95) or 0.0, 3),
        "max": round(s[-1], 3),
    }


@dataclass
class TrackerAccumulator:
    key: str
    name: str | None = None
    body_part: str = "NONE"
    hw_id: str | None = None
    mcu: str | None = None
    samples: int = 0
    status_counts: dict[str, int] = field(default_factory=lambda: defaultdict(int))
    tps: list[float] = field(default_factory=list)
    packet_loss: list[float] = field(default_factory=list)
    packets_rx: list[int] = field(default_factory=list)
    packets_lost: list[int] = field(default_factory=list)
    rssi: list[float] = field(default_factory=list)
    rot_changes: int = 0
    _last_rot: tuple | None = None

    def add(self, snap: dict) -> None:
        self.samples += 1
        self.name = snap.get("name") or self.name
        self.body_part = snap.get("body_part") or self.body_part
        self.hw_id = snap.get("hw_id") or self.hw_id
        self.mcu = snap.get("mcu") or self.mcu
        self.status_counts[snap["status_name"]] += 1
        if snap.get("tps") is not None:
            self.tps.append(float(snap["tps"]))
        if snap.get("packet_loss") is not None:
            self.packet_loss.append(float(snap["packet_loss"]))
        if snap.get("packets_received") is not None:
            self.packets_rx.append(int(snap["packets_received"]))
        if snap.get("packets_lost") is not None:
            self.packets_lost.append(int(snap["packets_lost"]))
        if snap.get("rssi") is not None:
            self.rssi.append(float(snap["rssi"]))
        rot = snap.get("rotation")
        if rot is not None:
            if self._last_rot is not None and rot != self._last_rot:
                self.rot_changes += 1
            self._last_rot = rot

    def summarize(self, expected_hz: float) -> dict:
        ok = self.status_counts.get("OK", 0)
        timed = self.status_counts.get("TIMED_OUT", 0)
        ok_ratio = (ok / self.samples) if self.samples else 0.0
        timed_ratio = (timed / self.samples) if self.samples else 0.0
        tps = _stats(self.tps)
        mean_tps = tps.get("mean", 0.0) if tps.get("n") else 0.0
        # TPS 相对期望的接收成功率（端到端）
        tps_success = min(mean_tps / expected_hz, 1.0) if expected_hz > 0 else None
        loss = _stats(self.packet_loss)
        mean_loss = loss.get("mean") if loss.get("n") else None
        # 固件窗口丢包 → 射频侧成功率
        fw_success = (1.0 - mean_loss) if mean_loss is not None else None
        return {
            "key": self.key,
            "name": self.name,
            "body_part": self.body_part,
            "hw_id": self.hw_id,
            "mcu": self.mcu,
            "samples": self.samples,
            "ok_ratio": round(ok_ratio, 4),
            "timed_out_ratio": round(timed_ratio, 4),
            "status_counts": dict(self.status_counts),
            "tps": tps,
            "tps_success_ratio": round(tps_success, 4) if tps_success is not None else None,
            "packet_loss": loss,
            "fw_success_ratio": round(fw_success, 4) if fw_success is not None else None,
            "rssi_dbm": _stats(self.rssi),
            "rotation_changes": self.rot_changes,
            "rotation_alive": self.rot_changes > 0,
        }


# --------------------------------------------------------------------------- 采集
async def collect(
    url: str,
    duration_s: float,
    interval_ms: int,
    expected_hz: float,
    label: str,
    live: bool = False,
    on_tick=None,
) -> dict:
    import websockets
    from websockets.exceptions import ConnectionClosed

    acc: dict[str, TrackerAccumulator] = {}
    feed_n = 0
    reconnects = 0
    parse_errors = 0
    binary_frames = 0
    usb = snapshot_usb()
    t0 = time.monotonic()
    deadline = None if live else (t0 + duration_s)
    feed_msg = start_tracker_feed_message(interval_ms)

    # SolarXR 可能被 Server 重启 / 卡死掐断；测量窗口内自动重连，已采数据保留。
    while True:
        if deadline is not None and time.monotonic() >= deadline:
            break
        try:
            async with websockets.connect(url, proxy=None, max_size=None,
                                          open_timeout=5, ping_interval=None) as ws:
                await ws.send(feed_msg)
                while True:
                    if deadline is not None and time.monotonic() >= deadline:
                        break
                    timeout = 1.0 if live else max(0.05, deadline - time.monotonic())
                    try:
                        raw = await asyncio.wait_for(ws.recv(), timeout=timeout)
                    except asyncio.TimeoutError:
                        if live:
                            continue
                        break
                    if isinstance(raw, str):
                        continue
                    binary_frames += 1
                    try:
                        snaps = parse_tracker_update(raw)
                    except _CorruptFeedFrame:
                        parse_errors += 1
                        continue
                    if not snaps:
                        continue
                    feed_n += 1
                    now = time.monotonic()
                    for snap in snaps:
                        key = snap["key"]
                        if key not in acc:
                            acc[key] = TrackerAccumulator(key=key)
                        acc[key].add(snap)
                    if on_tick is not None:
                        on_tick(now - t0, list(acc.values()), snaps)
                    if live and on_tick is None:
                        _print_live(now - t0, snaps)
        except ConnectionClosed as exc:
            if deadline is not None and time.monotonic() >= deadline:
                break
            reconnects += 1
            left = None if live else max(0.0, deadline - time.monotonic())
            print(f"\n警告：SolarXR 连接断开（{exc}），"
                  f"{'继续重连' if live or (left and left > 0.5) else '结束'}…"
                  + (f" 剩余约 {left:.0f}s" if left is not None else ""),
                  flush=True)
            if not live and (left is None or left <= 0.5):
                break
            await asyncio.sleep(0.5)
            continue
        except OSError as exc:
            # 首次连不上：直接抛；测量中途 Server 挂了：重连
            if feed_n == 0 and reconnects == 0:
                raise
            reconnects += 1
            left = None if live else max(0.0, deadline - time.monotonic())
            print(f"\n警告：连不上 SolarXR（{exc}），重试中…"
                  + (f" 剩余约 {left:.0f}s" if left is not None else ""),
                  flush=True)
            if not live and (left is None or left <= 0.5):
                break
            await asyncio.sleep(1.0)
            continue
        else:
            # 正常跑完窗口
            if deadline is not None and time.monotonic() >= deadline:
                break
            if not live:
                break

    if feed_n == 0:
        raise ConnectionError(
            f"测量期间没收到任何追踪器数据（url={url}，reconnects={reconnects}）。"
            "请确认 SlimeVR Server 仍在运行且追踪器已连接。"
        )

    elapsed = time.monotonic() - t0
    trackers = [a.summarize(expected_hz) for a in sorted(acc.values(), key=_sort_key)]
    summary = _overall(trackers, expected_hz)
    if reconnects:
        summary["reconnects"] = reconnects
        summary["partial"] = elapsed < duration_s * 0.9 if not live else False
    if parse_errors:
        summary["parse_errors"] = parse_errors
        summary["binary_frames"] = binary_frames
    return {
        "schema": "nrf_rx_perf.v1",
        "label": label,
        "ts": datetime.now().isoformat(timespec="seconds"),
        "url": url,
        "duration_s": round(elapsed, 2),
        "interval_ms": interval_ms,
        "expected_hz": expected_hz,
        "feed_updates": feed_n,
        "reconnects": reconnects,
        "parse_errors": parse_errors,
        "usb": usb,
        "trackers": trackers,
        "summary": summary,
    }


def _sort_key(a: TrackerAccumulator):
    order = ["CHEST", "WAIST", "LEFT_UPPER_ARM", "LEFT_LOWER_ARM", "LEFT_HAND",
             "RIGHT_UPPER_ARM", "RIGHT_LOWER_ARM", "RIGHT_HAND"]
    try:
        idx = order.index(a.body_part)
    except ValueError:
        idx = 99
    return (idx, a.body_part, a.key)


def _overall(trackers: list[dict], expected_hz: float) -> dict:
    if not trackers:
        return {"tracker_count": 0}
    ok = statistics.fmean(t["ok_ratio"] for t in trackers)
    timed = statistics.fmean(t["timed_out_ratio"] for t in trackers)
    tps_means = [t["tps"]["mean"] for t in trackers if t["tps"].get("n")]
    tps_success = [t["tps_success_ratio"] for t in trackers if t["tps_success_ratio"] is not None]
    fw_success = [t["fw_success_ratio"] for t in trackers if t["fw_success_ratio"] is not None]
    worst = min(trackers, key=lambda t: (
        t["ok_ratio"],
        t["tps_success_ratio"] if t["tps_success_ratio"] is not None else 0.0,
    ))
    return {
        "tracker_count": len(trackers),
        "mean_ok_ratio": round(ok, 4),
        "mean_timed_out_ratio": round(timed, 4),
        "mean_tps": round(statistics.fmean(tps_means), 2) if tps_means else None,
        "mean_tps_success_ratio": round(statistics.fmean(tps_success), 4) if tps_success else None,
        "mean_fw_success_ratio": round(statistics.fmean(fw_success), 4) if fw_success else None,
        "worst_tracker": {
            "key": worst["key"], "name": worst["name"], "body_part": worst["body_part"],
            "ok_ratio": worst["ok_ratio"],
            "timed_out_ratio": worst["timed_out_ratio"],
            "tps_success_ratio": worst["tps_success_ratio"],
            "fw_success_ratio": worst["fw_success_ratio"],
        },
        "expected_hz": expected_hz,
    }


# --------------------------------------------------------------------------- 打印
def _fmt_pct(x: float | None) -> str:
    if x is None:
        return "  n/a "
    return f"{100.0 * x:5.1f}%"


def _fmt_hz(x: float | None) -> str:
    if x is None:
        return "  n/a"
    return f"{x:6.1f}"


def print_report(result: dict, compare: dict | None = None) -> None:
    s = result["summary"]
    usb = result.get("usb") or {}
    print()
    print("=" * 78)
    recon = result.get("reconnects") or 0
    bad = result.get("parse_errors") or 0
    print(f"nRF52840 / SlimeNRF 接收性能  label={result['label']!r}  "
          f"{result['duration_s']}s  feed={result['feed_updates']}"
          + (f"  重连={recon}" if recon else "")
          + (f"  坏帧={bad}" if bad else ""))
    print(f"期望包率 {result['expected_hz']:g} Hz · SlimeNRF USB "
          f"{'在线' if usb.get('slimenrf_present') else '未检测到'} ({SLIMENRF_VID_PID})")
    if recon:
        print("注意：测量中 SolarXR 曾断开（多为 Server 卡顿/重启），结果可能偏短或不完整。")
    if bad:
        print(f"注意：跳过 {bad} 帧损坏/截断的 FlatBuffers（Server 偶发），已用其余帧统计。")
    print("-" * 78)
    hdr = (f"{'部位':<18} {'名称':<16} {'OK%':>6} {'超时%':>6} "
           f"{'TPS':>6} {'TPS成功率':>8} {'固件成功率':>8} {'RSSI':>6}")
    print(hdr)
    for t in result["trackers"]:
        rssi = t["rssi_dbm"].get("mean") if t["rssi_dbm"].get("n") else None
        name = (_as_str(t.get("name")) or "")[:16]
        print(f"{t['body_part']:<18} {name:<16} "
              f"{_fmt_pct(t['ok_ratio'])} {_fmt_pct(t['timed_out_ratio'])} "
              f"{_fmt_hz(t['tps'].get('mean'))} {_fmt_pct(t['tps_success_ratio'])} "
              f"{_fmt_pct(t['fw_success_ratio'])} "
              f"{(f'{rssi:.0f}' if rssi is not None else 'n/a'):>6}")
    print("-" * 78)
    print(f"汇总  追踪器 {s.get('tracker_count', 0)}  "
          f"平均 OK {_fmt_pct(s.get('mean_ok_ratio'))}  "
          f"平均超时 {_fmt_pct(s.get('mean_timed_out_ratio'))}  "
          f"平均 TPS {_fmt_hz(s.get('mean_tps'))}  "
          f"TPS成功率 {_fmt_pct(s.get('mean_tps_success_ratio'))}  "
          f"固件成功率 {_fmt_pct(s.get('mean_fw_success_ratio'))}")
    w = s.get("worst_tracker") or {}
    if w:
        print(f"最差  {w.get('body_part')} ({w.get('name')})  "
              f"OK {_fmt_pct(w.get('ok_ratio'))}  超时 {_fmt_pct(w.get('timed_out_ratio'))}  "
              f"TPS成功率 {_fmt_pct(w.get('tps_success_ratio'))}")
    if compare is not None:
        print_compare(compare, result)
    print("=" * 78)
    print("解读：TPS成功率=Server 实测包率/期望（含 USB）；"
          "固件成功率=1−固件窗口丢包（射频侧）；超时%升高通常表示丢包到触发 2 s TIMED_OUT。")


def print_compare(base: dict, cur: dict) -> None:
    print("-" * 78)
    print(f"对照  {base.get('label')!r} → {cur.get('label')!r}")
    bs, cs = base.get("summary") or {}, cur.get("summary") or {}
    keys = [
        ("mean_ok_ratio", "平均 OK%", True),
        ("mean_timed_out_ratio", "平均超时%", True),
        ("mean_tps", "平均 TPS", False),
        ("mean_tps_success_ratio", "TPS成功率", True),
        ("mean_fw_success_ratio", "固件成功率", True),
    ]
    for key, title, pct in keys:
        b, c = bs.get(key), cs.get(key)
        if b is None or c is None:
            continue
        delta = c - b
        if pct:
            print(f"  {title:<10} {_fmt_pct(b)} → {_fmt_pct(c)}   Δ {delta*100:+.1f} pp")
        else:
            print(f"  {title:<10} {_fmt_hz(b)} → {_fmt_hz(c)}   Δ {delta:+.1f}")

    bmap = {t["key"]: t for t in base.get("trackers") or []}
    for t in cur.get("trackers") or []:
        b = bmap.get(t["key"])
        if not b:
            continue
        d_ok = t["ok_ratio"] - b["ok_ratio"]
        d_to = t["timed_out_ratio"] - b["timed_out_ratio"]
        if abs(d_ok) < 0.01 and abs(d_to) < 0.01:
            continue
        print(f"  {t['body_part']:<18} OK Δ{d_ok*100:+.1f} pp  超时 Δ{d_to*100:+.1f} pp")


def print_sweep_table(runs: list[dict]) -> None:
    print()
    print("=" * 78)
    print("扫参汇总（按测量顺序）")
    print(f"{'label':<20} {'OK%':>6} {'超时%':>6} {'TPS':>6} {'TPS成功率':>8} {'固件成功率':>8}")
    for r in runs:
        s = r["summary"]
        print(f"{r['label']:<20} {_fmt_pct(s.get('mean_ok_ratio'))} "
              f"{_fmt_pct(s.get('mean_timed_out_ratio'))} {_fmt_hz(s.get('mean_tps'))} "
              f"{_fmt_pct(s.get('mean_tps_success_ratio'))} "
              f"{_fmt_pct(s.get('mean_fw_success_ratio'))}")
    print("=" * 78)


def _print_live(elapsed: float, snaps: list[dict]) -> None:
    # 单行刷新
    parts = []
    for s in sorted(snaps, key=lambda x: x.get("body_part") or ""):
        bp = (s.get("body_part") or "?")[:10]
        st = "OK" if s["status_name"] == "OK" else s["status_name"][:4]
        tps = s["tps"] if s["tps"] is not None else float("nan")
        loss = s.get("packet_loss")
        loss_s = f" loss={100*loss:.0f}%" if loss is not None else ""
        parts.append(f"{bp}:{st}/{tps:.0f}Hz{loss_s}")
    line = f"\r[{elapsed:6.1f}s] " + " | ".join(parts)
    sys.stdout.write(line[:180].ljust(180))
    sys.stdout.flush()


# --------------------------------------------------------------------------- IO
def save_result(result: dict, out_dir: Path) -> Path:
    out_dir.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    safe = "".join(c if c.isalnum() or c in "-_+" else "_" for c in result["label"]) or "run"
    path = out_dir / f"{stamp}_{safe}.json"
    path.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    return path


def load_result(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


# --------------------------------------------------------------------------- CLI
def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="测试 SlimeNRF (nRF52840) 接收性能：TPS / 超时 / 固件丢包",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__,
    )
    p.add_argument("--url", default=DEFAULT_URL, help=f"SolarXR WebSocket（默认 {DEFAULT_URL}）")
    p.add_argument("--duration", type=float, default=30.0, help="单次测量秒数（默认 30）")
    p.add_argument("--interval-ms", type=int, default=100,
                   help="数据流最小间隔 ms（默认 100；只影响采样密度，TPS 由 Server 算）")
    p.add_argument("--expected-hz", type=float, default=DEFAULT_EXPECTED_HZ,
                   help=f"期望包率，用于算 TPS 成功率（默认 {DEFAULT_EXPECTED_HZ:g}）")
    p.add_argument("--label", default="", help="本轮外设组合标签，如 baseline / +gloves / +camera")
    p.add_argument("--out-dir", type=Path, default=DEFAULT_OUT_DIR, help="JSON 输出目录")
    p.add_argument("--compare", type=Path, default=None, help="对照上一组结果 JSON")
    p.add_argument("--live", action="store_true", help="实时刷新，Ctrl+C 结束（不写文件）")
    p.add_argument("--sweep", action="store_true",
                   help="交互扫参：每换一组外设输入 label 后测量，结束打印汇总")
    p.add_argument("--no-save", action="store_true", help="不写 JSON")
    return p


async def run_once(args: argparse.Namespace, label: str, compare: dict | None) -> dict:
    print(f"连接 {args.url} …", flush=True)
    result = await collect(
        url=args.url,
        duration_s=args.duration,
        interval_ms=args.interval_ms,
        expected_hz=args.expected_hz,
        label=label,
    )
    print(f"测量完成 label={label!r}，实际 {result['duration_s']} s，"
          f"{result['summary'].get('tracker_count', 0)} 颗追踪器", flush=True)
    if not args.no_save:
        path = save_result(result, args.out_dir)
        print(f"已保存 {path}", flush=True)
    print_report(result, compare)
    return result


async def run_sweep(args: argparse.Namespace) -> None:
    runs: list[dict] = []
    compare = _load_compare(args.compare)
    print("扫参模式：每轮先接好外设，输入 label 后回车开始；空 label 结束。")
    print("建议顺序：baseline → +gloves → +camera → +lidar → 全插 → 再拔回 baseline。")
    while True:
        try:
            label = input("\n本轮 label（空=结束）> ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            break
        if not label:
            break
        try:
            result = await run_once(args, label, compare or (runs[-1] if runs else None))
        except Exception as exc:
            print(f"本轮失败：{exc}")
            continue
        runs.append(result)
        compare = result
    if runs:
        print_sweep_table(runs)
        if not args.no_save:
            summary_path = args.out_dir / f"sweep_{datetime.now().strftime('%Y%m%d_%H%M%S')}.json"
            args.out_dir.mkdir(parents=True, exist_ok=True)
            summary_path.write_text(
                json.dumps({"runs": [{"label": r["label"], "summary": r["summary"],
                                      "path_ts": r["ts"]} for r in runs]},
                           ensure_ascii=False, indent=2),
                encoding="utf-8")
            print(f"扫参汇总 {summary_path}")


def _load_compare(path: Path | None) -> dict | None:
    if path is None:
        return None
    if not path.is_file():
        raise FileNotFoundError(
            f"对照文件不存在：{path}\n"
            f"先跑一轮 baseline 生成 JSON，再用 ls analysis/nrf_rx_runs/ 看真实文件名。\n"
            f"不要照抄说明里的占位路径。"
        )
    return load_result(path)


def _is_connect_error(exc: BaseException) -> bool:
    err = str(exc).lower()
    if "connect call failed" in err or "connection refused" in err:
        return True
    if "没收到任何追踪器数据" in str(exc):
        return True
    if isinstance(exc, (ConnectionRefusedError, ConnectionError)):
        return True
    # websockets 常见包装
    if isinstance(exc, OSError) and getattr(exc, "errno", None) in (111, 61):
        return True
    try:
        from websockets.exceptions import ConnectionClosed
        if isinstance(exc, ConnectionClosed):
            return True
    except ImportError:
        pass
    return False


async def amain(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if not args.live and not args.sweep and not args.label:
        args.label = "run"

    # 快速探测
    usb = snapshot_usb()
    if not usb.get("slimenrf_present"):
        print(f"警告：lsusb 未看到 {SLIMENRF_VID_PID}（SlimeNRF），请检查接收器是否插入约定口。",
              file=sys.stderr)

    try:
        compare = _load_compare(args.compare)
    except FileNotFoundError as exc:
        print(str(exc), file=sys.stderr)
        return 2

    try:
        if args.live:
            print("实时模式 Ctrl+C 结束")
            await collect(args.url, duration_s=0, interval_ms=args.interval_ms,
                          expected_hz=args.expected_hz, label="live", live=True)
            print()
            return 0
        if args.sweep:
            await run_sweep(args)
            return 0
        await run_once(args, args.label, compare)
        return 0
    except KeyboardInterrupt:
        print("\n已中断")
        return 130
    except Exception as exc:
        if _is_connect_error(exc):
            print(f"SolarXR 不可用（{args.url}）：{exc}", file=sys.stderr)
            print("请确认 SlimeVR Server 在跑且未崩溃；可看 station 日志或 GUI 是否还在。",
                  file=sys.stderr)
            return 1
        raise


def main() -> None:
    # 保证能找到 .venv 依赖：优先用脚本指引
    if "VIRTUAL_ENV" not in os.environ:
        venv_py = ROOT / ".venv" / "bin" / "python"
        if venv_py.is_file() and Path(sys.executable).resolve() != venv_py.resolve():
            # 仅提示，不强行 re-exec（用户可能已装全局包）
            pass
    raise SystemExit(asyncio.run(amain()))


if __name__ == "__main__":
    main()
