#!/usr/bin/env python3
"""录包延迟分析：逆解原值（joint_states_raw）→ 下发命令（arm_target_q）→ 真机实测（joint_states）。

用法：python3 analysis/lag_20261018.py [bag 目录]
"""
import sys
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

BAG = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent.parent / "vmc_20261018_155656"
SDK = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_yaw", "wrist_roll", "wrist_pitch")


def sdk_names(side):
    p = side.lower() + "_"
    return [p + n + "_joint" for n in SDK]


r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=str(BAG), storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
want = {"/slimevr/joint_states_raw", "/arm_target_q", "/left/arm_target_q", "/joint_states", "/left/joint_states"}
raw = {"Left": [], "Right": []}
cmd = {"Left": [], "Right": []}
meas = {"Left": [], "Right": []}
relay = []
t0 = None
while r.has_next():
    topic, data, t = r.read_next()
    t0 = t if t0 is None else t0
    if topic not in want:
        continue
    ts = (t - t0) / 1e9
    m = deserialize_message(data, get_message(types[topic]))
    if topic == "/slimevr/joint_states_raw":
        d = dict(zip(m.name, m.position))
        for s in raw:
            if all(n in d for n in sdk_names(s)):
                raw[s].append((ts, [d[n] for n in sdk_names(s)]))
    elif topic in ("/arm_target_q", "/left/arm_target_q"):
        cmd["Right" if topic == "/arm_target_q" else "Left"].append((ts, list(m.data)))
    else:
        d = dict(zip(m.name, m.position))
        for s in meas:
            if all(n in d for n in sdk_names(s)):
                stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
                meas[s].append((ts, [d[n] for n in sdk_names(s)]))
                if topic == "/joint_states" and s == "Left":
                    relay.append((ts, stamp))


def arr(x):
    return np.array([a for a, _ in x]), np.array([b for _, b in x])


def lag_of(ta, qa, tb, qb, t_lo, t_hi, max_lag=20.0):
    """在 [t_lo, t_hi] 内找 b 相对 a 滞后多少秒时误差最小（b(t) ≈ a(t − lag)）。"""
    grid = np.arange(t_lo, t_hi, 0.02)
    qb_g = np.stack([np.interp(grid, tb, qb[:, j]) for j in range(7)], 1)
    best = (np.inf, 0.0)
    for lag in np.arange(0.0, max_lag, 0.02):
        g = grid - lag
        ok = g >= ta[0]
        if ok.sum() < 20:
            break
        qa_g = np.stack([np.interp(g[ok], ta, qa[:, j]) for j in range(7)], 1)
        e = float(np.mean(np.max(np.abs(qa_g - qb_g[ok]), axis=1)))
        best = min(best, (e, lag))
    return best[1], best[0]


for s in ("Right", "Left"):
    tr, qr = arr(raw[s])
    tc, qc = arr(cmd[s])
    tm, qm = arr(meas[s])
    print(f"===== {s}  raw {len(tr)}  cmd {len(tc)}  meas {len(tm)}")
    print("   t   | raw−cmd max|deg (joint) | cmd−meas max|deg | cmd 速度 deg/s | raw 速度 deg/s")
    for t in np.arange(0.0, tc[-1], 1.0):
        def at(tt, qq, x):
            return np.array([np.interp(x, tt, qq[:, j]) for j in range(7)])
        a, b, c = at(tr, qr, t), at(tc, qc, t), at(tm, qm, t)
        d1 = np.degrees(a - b)
        d2 = np.degrees(b - c)
        vc = np.degrees(np.abs(at(tc, qc, t + 0.1) - at(tc, qc, t - 0.1)) / 0.2).max()
        vr = np.degrees(np.abs(at(tr, qr, t + 0.1) - at(tr, qr, t - 0.1)) / 0.2).max()
        j1 = int(np.argmax(np.abs(d1)))
        print(f"{t:5.0f}  | {np.abs(d1).max():7.1f} (J{j1+1})          | {np.abs(d2).max():7.1f}         | {vc:7.1f}      | {vr:7.1f}")
    for lo, hi in ((0, 20), (20, 40), (40, 58)):
        lag, e = lag_of(tr, qr, tc, qc, lo, hi)
        lag2, e2 = lag_of(tc, qc, tm, qm, lo, hi, 3.0)
        print(f"  [{lo},{hi}] s  cmd 滞后 raw {lag:.2f} s（残差 {np.degrees(e):.1f}°）  meas 滞后 cmd {lag2:.2f} s（残差 {np.degrees(e2):.1f}°）")

if relay:
    tr = np.array(relay)
    print(f"\n左臂实测转发（spin 线程）：{len(tr)} 条")
