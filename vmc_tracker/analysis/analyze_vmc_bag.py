#!/usr/bin/env python3
"""Analyze a VMC teleop rosbag against the same checks used for VR teleop."""

from __future__ import annotations

import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation as R

sys.path.insert(0, "/home/guoen/vmc_tracker")
from vmc_receiver import (  # noqa: E402
    IK_POS_TOL_M,
    JOINT_VEL_LIMIT,
    SHOULDER_SING_EPS,
    TIP_LINKS,
    URDF_PATH,
    MarvinAnalyticIK,
    _sdk_perm,
)

BAG = Path("/media/guoen/BAG_STORAGE/vmc_20261013_115212")
OUT = Path("/home/guoen/vmc_tracker/analysis/vmc_20261013_115212")
SDK_NAMES = [
    "shoulder_pitch",
    "shoulder_roll",
    "shoulder_yaw",
    "elbow",
    "wrist_yaw",
    "wrist_roll",
    "wrist_pitch",
]


def pct(a, p):
    a = np.asarray(a, dtype=float)
    a = a[np.isfinite(a)]
    if a.size == 0:
        return float("nan")
    return float(np.percentile(a, p))


def summarize(a):
    a = np.asarray(a, dtype=float)
    a = a[np.isfinite(a)]
    if a.size == 0:
        return {}
    return {
        "n": int(a.size),
        "mean": float(np.mean(a)),
        "median": float(np.median(a)),
        "p95": pct(a, 95),
        "p99": pct(a, 99),
        "max": float(np.max(a)),
        "min": float(np.min(a)),
    }


def dedup_time(t, *arrays):
    """Drop duplicate or non-increasing stamps. Zero-dt bursts inflate mean Hz."""
    t = np.asarray(t, dtype=float)
    if t.size == 0:
        return (t, *arrays)
    keep = np.ones(len(t), dtype=bool)
    keep[1:] = np.diff(t) > 1e-4
    out = [t[keep]]
    for a in arrays:
        out.append(np.asarray(a)[keep])
    return tuple(out)


def freq_stats(t):
    t = np.asarray(t, dtype=float)
    t = t[np.isfinite(t)]
    if t.size < 2:
        return {"n": int(t.size)}
    dt = np.diff(t)
    dt = dt[dt > 1e-4]
    hz = 1.0 / dt
    return {
        "n": int(t.size),
        "span_s": float(t[-1] - t[0]),
        "count_hz": float((t.size - 1) / (t[-1] - t[0])),
        "mean_hz": float(np.mean(hz)),
        "median_hz": float(np.median(hz)),
        "max_gap_s": float(np.max(dt)),
        "p95_gap_s": float(np.percentile(dt, 95)),
        "median_gap_s": float(np.median(dt)),
    }


def nearest_idx(src_t, query_t):
    src_t = np.asarray(src_t, dtype=float)
    query_t = np.asarray(query_t, dtype=float)
    idx = np.searchsorted(src_t, query_t)
    idx = np.clip(idx, 1, len(src_t) - 1)
    left = idx - 1
    pick_right = np.abs(src_t[idx] - query_t) < np.abs(src_t[left] - query_t)
    return np.where(pick_right, idx, left)


def interp_rows(src_t, src, query_t):
    src_t = np.asarray(src_t, dtype=float)
    src = np.asarray(src, dtype=float)
    query_t = np.asarray(query_t, dtype=float)
    out = np.empty((len(query_t), src.shape[1]), dtype=float)
    for k in range(src.shape[1]):
        out[:, k] = np.interp(query_t, src_t, src[:, k])
    return out


def ang_deg(Ra, Rb):
    """Rotation angle of Ra.T @ Rb, degrees. Ra, Rb are (N,3,3)."""
    Rrel = np.einsum("nji,njk->nik", Ra, Rb)
    tr = Rrel[:, 0, 0] + Rrel[:, 1, 1] + Rrel[:, 2, 2]
    c = np.clip((tr - 1.0) * 0.5, -1.0, 1.0)
    return np.degrees(np.arccos(c))


def rpy_deg(mats):
    return R.from_matrix(mats).as_euler("xyz", degrees=True)


def sdk_to_chain(q_sdk, perm):
    q = np.empty_like(q_sdk)
    for sdk_i, chain_i in enumerate(perm):
        q[:, chain_i] = q_sdk[:, sdk_i]
    return q


def load_bag(uri: Path):
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(uri), storage_id="mcap"),
        rosbag2_py.ConverterOptions(
            input_serialization_format="cdr", output_serialization_format="cdr"
        ),
    )
    type_map = {t.name: t.type for t in reader.get_all_topics_and_types()}
    cls = {name: get_message(typ) for name, typ in type_map.items()}
    want = {
        "/slimevr/ik_target/Right",
        "/slimevr/ik_target/Left",
        "/slimevr/bone/RightHand",
        "/slimevr/bone/LeftHand",
        "/slimevr/bone/Chest",
        "/arm_target_q",
        "/left/arm_target_q",
        "/joint_states",
        "/left/joint_states",
        "/slimevr/joint_states_raw",
        "/slimevr/teleop_cmd",
        "/slimevr/teleop_state",
        "/arm_enabled",
        "/left/arm_enabled",
    }
    buckets = {k: [] for k in want}
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        if topic not in want:
            continue
        msg = deserialize_message(data, cls[topic])
        buckets[topic].append((stamp * 1e-9, msg))
    return buckets


def pose_rows(items):
    t = np.array([s for s, _ in items], dtype=float)
    xyz = np.array(
        [[m.pose.position.x, m.pose.position.y, m.pose.position.z] for _, m in items],
        dtype=float,
    )
    quat = np.array(
        [
            [
                m.pose.orientation.x,
                m.pose.orientation.y,
                m.pose.orientation.z,
                m.pose.orientation.w,
            ]
            for _, m in items
        ],
        dtype=float,
    )
    return t, xyz, quat


def split_joint_states(items, side_prefix):
    rows_t = []
    rows_q = []
    names = None
    for stamp, msg in items:
        sel = [
            (n, p)
            for n, p in zip(msg.name, msg.position)
            if n.startswith(side_prefix) and "hand" not in n and n.endswith("_joint")
        ]
        # 7 arm joints only
        sel = [sp for sp in sel if any(sp[0].endswith(s) for s in (
            "shoulder_pitch_joint",
            "shoulder_roll_joint",
            "shoulder_yaw_joint",
            "elbow_joint",
            "wrist_yaw_joint",
            "wrist_roll_joint",
            "wrist_pitch_joint",
        ))]
        if len(sel) != 7:
            continue
        if names is None:
            names = [n for n, _ in sel]
        qmap = {n: p for n, p in sel}
        rows_t.append(stamp)
        rows_q.append([qmap[n] for n in names])
    return np.asarray(rows_t), np.asarray(rows_q, dtype=float), names or []


def reorder(names_src, q_src, names_dst):
    idx = [names_src.index(n) for n in names_dst]
    return q_src[:, idx]


def deriv_abs(t, q, max_dt, min_dt=1e-3):
    """Per-sample |dq/dt| with shape (N-1, dof). Drops gaps outside [min_dt, max_dt]."""
    dt = np.diff(t)
    ok = (dt >= min_dt) & (dt < max_dt)
    dq = np.diff(q, axis=0)
    return dt[ok], np.abs(dq[ok] / dt[ok, None]), np.abs(dq[ok]), ok


def fk_batch(ik, q):
    n = len(q)
    wrist = np.empty((n, 3))
    rot = np.empty((n, 3, 3))
    for i, qi in enumerate(q):
        T, _ = ik.fk(qi)
        wrist[i] = ik.wrist_center(qi)
        rot[i] = T[:3, :3]
    return wrist, rot


def reach(ik, wrist):
    return np.linalg.norm(wrist - ik.S, axis=1)


def downsample(t0, arr, n=220):
    arr = np.asarray(arr, dtype=float)
    if arr.ndim == 1:
        arr = arr[:, None]
    if len(arr) <= n:
        idx = np.arange(len(arr))
    else:
        idx = np.linspace(0, len(arr) - 1, n).astype(int)
    rel = arr[idx, 0] * 0  # placeholder
    rel = (np.asarray(t0, dtype=float)[idx] - float(t0[0]))
    return rel, arr[idx]


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    print("reading bag...")
    bag = load_bag(BAG)
    t0 = min(items[0][0] for items in bag.values() if items)
    print("t0", t0, "duration", max(items[-1][0] for items in bag.values() if items) - t0)

    iks = {side: MarvinAnalyticIK(URDF_PATH, TIP_LINKS[side]) for side in ("Right", "Left")}
    for side, ik in iks.items():
        print(
            side,
            "joints",
            ik.joint_names,
            "L1",
            round(ik.L1, 4),
            "L2",
            round(ik.L2, 4),
            "Dmax",
            round(ik.D_max, 4),
            "S",
            np.round(ik.S, 4),
        )

    events = []
    for topic in ("/slimevr/teleop_cmd", "/slimevr/teleop_state", "/arm_enabled", "/left/arm_enabled"):
        for stamp, msg in bag[topic]:
            data = getattr(msg, "data", None)
            events.append({"t": stamp - t0, "topic": topic, "data": data if not isinstance(data, bool) else bool(data)})
            print(f"event {stamp - t0:.3f}s {topic} = {data}")

    report = {"events": events, "sides": {}}
    series = {}

    for side, prefix, cmd_topic, tgt_topic in (
        ("Right", "right_", "/arm_target_q", "/slimevr/ik_target/Right"),
        ("Left", "left_", "/left/arm_target_q", "/slimevr/ik_target/Left"),
    ):
        ik = iks[side]
        perm = _sdk_perm(ik.joint_names)
        chain_names = list(ik.joint_names)

        tgt_t, tgt_xyz, tgt_quat = pose_rows(bag[tgt_topic])
        tgt_t, tgt_xyz, tgt_quat = dedup_time(tgt_t, tgt_xyz, tgt_quat)
        ident_quat = np.linalg.norm(tgt_quat - np.array([0, 0, 0, 1]), axis=1)
        print(side, "ik_target identity quat fraction", float(np.mean(ident_quat < 1e-6)))

        raw_t, raw_q_named, raw_names = split_joint_states(bag["/slimevr/joint_states_raw"], prefix)
        raw_q = reorder(raw_names, raw_q_named, chain_names)
        raw_t, raw_q = dedup_time(raw_t, raw_q)

        meas_topic = "/joint_states" if side == "Right" else "/left/joint_states"
        meas_t, meas_q_named, meas_names = split_joint_states(bag[meas_topic], prefix)
        meas_q = reorder(meas_names, meas_q_named, chain_names)
        meas_t, meas_q = dedup_time(meas_t, meas_q)

        cmd_t = np.array([s for s, _ in bag[cmd_topic]], dtype=float)
        cmd_sdk = np.array([list(m.data) for _, m in bag[cmd_topic]], dtype=float)
        cmd_q = sdk_to_chain(cmd_sdk, perm)
        cmd_t, cmd_q = dedup_time(cmd_t, cmd_q)

        # teleop_state=run at 38.621 s. Before that the arm holds while ik_target still moves.
        run_t = t0 + 38.621
        def _cut(t, *arrs, t_min=run_t):
            m = t >= t_min
            return (t[m], *[a[m] for a in arrs])

        pre_m = (meas_t < run_t) & (meas_t >= tgt_t[0]) & (meas_t <= tgt_t[-1])
        if np.any(pre_m):
            pre_wrist, _ = fk_batch(ik, meas_q[pre_m])
            pre_tgt = interp_rows(tgt_t, tgt_xyz, meas_t[pre_m])
            pre_err = np.linalg.norm(pre_tgt - pre_wrist, axis=1)
            print(side, "PRE-RUN pos median/p95", float(np.median(pre_err)), float(np.percentile(pre_err, 95)))

        tgt_t, tgt_xyz, tgt_quat = _cut(tgt_t, tgt_xyz, tgt_quat)
        raw_t, raw_q = _cut(raw_t, raw_q)
        meas_t, meas_q = _cut(meas_t, meas_q)
        cmd_t, cmd_q = _cut(cmd_t, cmd_q)

        print(side, "counts", len(tgt_t), len(raw_t), len(cmd_t), len(meas_t))

        # Frequencies
        bone_topic = f"/slimevr/bone/{side}Hand"
        bone_t = np.array([s for s, _ in bag[bone_topic]], dtype=float)
        bone_t = dedup_time(bone_t)[0]
        bone_t = bone_t[bone_t >= run_t]

        # ik_target -> raw interval
        j = nearest_idx(tgt_t, raw_t)
        lag = (raw_t - tgt_t[j]) * 1e3  # ms
        close = np.abs(raw_t - tgt_t[j]) < 0.02

        # Position: interpolate target onto measured time
        meas_rel_ok = (meas_t >= tgt_t[0]) & (meas_t <= tgt_t[-1])
        mt = meas_t[meas_rel_ok]
        mq = meas_q[meas_rel_ok]
        tgt_at = interp_rows(tgt_t, tgt_xyz, mt)
        wrist_m, rot_m = fk_batch(ik, mq)
        pos_err = tgt_at - wrist_m
        pos_norm = np.linalg.norm(pos_err, axis=1)

        # Raw FK vs target (solver residual / clamp miss)
        raw_ok = (raw_t >= tgt_t[0]) & (raw_t <= tgt_t[-1])
        rt = raw_t[raw_ok]
        rq = raw_q[raw_ok]
        tgt_at_raw = interp_rows(tgt_t, tgt_xyz, rt)
        wrist_r, rot_r = fk_batch(ik, rq)
        raw_err = np.linalg.norm(tgt_at_raw - wrist_r, axis=1)
        miss = raw_err > IK_POS_TOL_M

        # Orientation: raw hand vs measured hand, nearest
        k = nearest_idx(rt, mt)
        ori_dt = np.abs(mt - rt[k])
        ori_ok = ori_dt < 0.025
        ang = np.full(len(mt), np.nan)
        ang[ori_ok] = ang_deg(rot_r[k[ori_ok]], rot_m[ori_ok])
        rpy_m = rpy_deg(rot_m)
        rpy_r = np.full_like(rpy_m, np.nan)
        rpy_r[ori_ok] = rpy_deg(rot_r[k[ori_ok]])

        # Joint tracking: command interpolated to measured
        cmd_at = interp_rows(cmd_t, cmd_q, mt)
        # only where measured is inside command span
        inside = (mt >= cmd_t[0]) & (mt <= cmd_t[-1])
        dq = cmd_at - mq
        l2 = np.linalg.norm(dq, axis=1)
        l2[~inside] = np.nan

        # Smoothness on raw IK and on command
        dt_r, qd_r, step_r, _ = deriv_abs(rt, rq, 0.05, min_dt=0.004)
        dt_c, qd_c, step_c, _ = deriv_abs(cmd_t, cmd_q, 0.01, min_dt=0.0015)
        dt_m, qd_m, step_m, _ = deriv_abs(mt, mq, 0.05, min_dt=0.01)
        # acceleration from speed samples; use same gap filter on the kept times
        def acc_from(t, q, max_dt, min_dt=1e-3):
            dt = np.diff(t)
            ok = (dt >= min_dt) & (dt < max_dt)
            v = np.empty_like(q[1:])
            v[ok] = np.diff(q, axis=0)[ok] / dt[ok, None]
            v[~ok] = np.nan
            pair = ok[:-1] & ok[1:]
            if not np.any(pair):
                return np.empty((0, q.shape[1]))
            dt_acc = 0.5 * (dt[:-1][pair] + dt[1:][pair])
            acc = (v[1:][pair] - v[:-1][pair]) / dt_acc[:, None]
            return np.abs(acc)

        acc_r = acc_from(rt, rq, 0.05, min_dt=0.004)
        acc_c = acc_from(cmd_t, cmd_q, 0.01, min_dt=0.0015)

        # singularity / clamp on raw
        roll_i = chain_names.index(next(n for n in chain_names if n.endswith("shoulder_roll_joint")))
        sing = np.abs(np.sin(rq[:, roll_i])) < SHOULDER_SING_EPS
        lo = ik.lower
        hi = ik.upper
        at_limit = np.any((rq <= lo + 1e-3) | (rq >= hi - 1e-3), axis=1)
        # command sitting on the software margin
        margin = 0.03
        at_margin = np.any((cmd_q <= lo + margin + 1e-3) | (cmd_q >= hi - margin - 1e-3), axis=1)

        # cartesian speed of target
        dt_t = np.diff(tgt_t)
        ok_t = (dt_t > 1e-4) & (dt_t < 0.05)
        spd = np.linalg.norm(np.diff(tgt_xyz, axis=0), axis=1) / dt_t
        spd = spd[ok_t & (dt_t >= 0.004)]

        # reach
        reach_m = reach(ik, wrist_m)
        reach_tgt = reach(ik, tgt_xyz)
        dmax = float(ik.D_max)

        # joint step max per joint (raw and command), degrees
        step_r_deg = np.degrees(step_r) if len(step_r) else np.zeros((0, 7))
        step_c_deg = np.degrees(step_c) if len(step_c) else np.zeros((0, 7))

        side_rep = {
            "freq": {
                "bone_hand": freq_stats(bone_t),
                "ik_target": freq_stats(tgt_t),
                "ik_raw": freq_stats(raw_t),
                "arm_target_q": freq_stats(cmd_t),
                "measured": freq_stats(meas_t),
                "target_to_raw_ms": summarize(lag[close] if np.any(close) else lag),
            },
            "pos_err_m": summarize(pos_norm),
            "axis_abs_m": {
                "x": summarize(np.abs(pos_err[:, 0])),
                "y": summarize(np.abs(pos_err[:, 1])),
                "z": summarize(np.abs(pos_err[:, 2])),
            },
            "ori_deg": summarize(ang),
            "raw_vs_target_m": summarize(raw_err),
            "cmd_vs_meas_l2_rad": summarize(l2),
            "cmd_vs_meas_per_joint_abs_deg": {
                SDK_NAMES[i]: summarize(np.degrees(np.abs(dq[inside, chain_i])))
                for i, chain_i in enumerate(range(7))
            },
            "raw_speed_deg_s": summarize(np.degrees(qd_r).ravel()),
            "raw_speed_maxjoint_deg_s": summarize(np.degrees(qd_r).max(axis=1) if len(qd_r) else []),
            "raw_acc_deg_s2": summarize(np.degrees(acc_r).ravel()),
            "cmd_speed_deg_s": summarize(np.degrees(qd_c).ravel()),
            "cmd_speed_maxjoint_deg_s": summarize(np.degrees(qd_c).max(axis=1) if len(qd_c) else []),
            "cmd_acc_deg_s2": summarize(np.degrees(acc_c).ravel()),
            "meas_speed_maxjoint_deg_s": summarize(np.degrees(qd_m).max(axis=1) if len(qd_m) else []),
            "miss_count": int(np.sum(miss)),
            "miss_frac": float(np.mean(miss)) if len(miss) else 0.0,
            "sing_count": int(np.sum(sing)),
            "sing_frac": float(np.mean(sing)) if len(sing) else 0.0,
            "raw_at_urdf_limit_count": int(np.sum(at_limit)),
            "cmd_at_margin_count": int(np.sum(at_margin)),
            "cmd_at_margin_frac": float(np.mean(at_margin)) if len(at_margin) else 0.0,
            "max_step_raw_deg": [float(np.max(step_r_deg[:, i])) if len(step_r_deg) else 0.0 for i in range(7)],
            "max_step_cmd_deg": [float(np.max(step_c_deg[:, i])) if len(step_c_deg) else 0.0 for i in range(7)],
            "reach_measured_m": summarize(reach_m),
            "reach_target_m": summarize(reach_tgt),
            "dmax_m": dmax,
            "reach_target_within_dmax_frac": float(np.mean(reach_tgt <= dmax + 1e-3)),
            "target_speed_m_s": summarize(spd),
            "target_speed_le_0p30_frac": float(np.mean(spd <= 0.30)) if spd.size else float("nan"),
            "pos_gt_2cm_frac": float(np.mean(pos_norm > 0.02)),
            "pos_gt_5cm_frac": float(np.mean(pos_norm > 0.05)),
            "limits_deg": {
                "lower": np.degrees(lo).round(2).tolist(),
                "upper": np.degrees(hi).round(2).tolist(),
            },
        }
        # per-joint speed vs limit on command
        cmd_over = {}
        for sdk_i, chain_i in enumerate(perm):
            v = np.degrees(qd_c[:, chain_i]) if len(qd_c) else np.array([])
            lim = float(np.degrees(JOINT_VEL_LIMIT[sdk_i]))
            cmd_over[SDK_NAMES[sdk_i]] = {
                "limit_deg_s": lim,
                "p95": pct(v, 95) if v.size else float("nan"),
                "max": float(np.max(v)) if v.size else float("nan"),
                "over_frac": float(np.mean(v > lim + 1.0)) if v.size else float("nan"),
            }
        side_rep["cmd_speed_vs_limit"] = cmd_over
        report["sides"][side] = side_rep

        # time series for plots, relative seconds
        series[side] = {
            "t_meas": mt - t0,
            "tgt_xyz": tgt_at,
            "wrist": wrist_m,
            "rpy_meas": rpy_m,
            "rpy_raw": rpy_r,
            "pos_norm": pos_norm,
            "t_raw": rt - t0,
            "qd_max": np.degrees(qd_r).max(axis=1) if len(qd_r) else np.array([]),
            "t_qd": rt[:-1][np.diff(rt) < 0.05][: len(qd_r)] - t0 if len(qd_r) else np.array([]),
            "q_raw_deg": np.degrees(rq),
            "q_meas_deg": np.degrees(mq),
            "q_cmd_deg": np.degrees(cmd_at),
            "t_cmd_spd": None,
        }
        # fix t_qd properly
        dt = np.diff(rt)
        ok = (dt >= 0.004) & (dt < 0.05)
        series[side]["t_qd"] = (rt[:-1][ok] + 0.5 * dt[ok]) - t0
        series[side]["qd"] = np.degrees(np.diff(rq, axis=0)[ok] / dt[ok, None])

        dtm = np.diff(mt)
        okm = (dtm >= 0.01) & (dtm < 0.05)
        series[side]["t_qm"] = (mt[:-1][okm] + 0.5 * dtm[okm]) - t0
        series[side]["qm"] = np.degrees(np.diff(mq, axis=0)[okm] / dtm[okm, None])
        dtp = np.diff(mt)
        dsp = np.linalg.norm(np.diff(tgt_at, axis=0), axis=1) / np.maximum(dtp, 1e-6)
        okp = (dtp >= 0.01) & (dtp < 0.05)
        err_s = pos_norm[1:][okp]
        slow = dsp[okp] < 0.10
        side_rep["pos_err_slow_m"] = summarize(err_s[slow])
        side_rep["pos_err_fast_m"] = summarize(err_s[~slow])
        tail = mt - t0 > 145.0
        if np.any(tail):
            side_rep["pos_err_after_145_m"] = summarize(pos_norm[tail])
        cmd_tail = cmd_t - t0 > 145.0
        if np.count_nonzero(cmd_tail) > 5:
            side_rep["cmd_span_after_145_deg"] = float(
                np.degrees(np.max(np.ptp(cmd_q[cmd_tail], axis=0)))
            )

        print(
            side,
            "pos median/p95/max",
            side_rep["pos_err_m"].get("median"),
            side_rep["pos_err_m"].get("p95"),
            side_rep["pos_err_m"].get("max"),
            "ori",
            side_rep["ori_deg"].get("median"),
            side_rep["ori_deg"].get("p95"),
            "miss",
            side_rep["miss_count"],
            "sing",
            side_rep["sing_count"],
        )

    # chest freq once
    chest_t = dedup_time(np.array([s for s, _ in bag["/slimevr/bone/Chest"]], dtype=float))[0]
    report["chest_freq"] = freq_stats(chest_t[chest_t >= t0 + 38.621])
    report["window"] = "teleop_state=run, t>=38.621s"
    report["duration_s"] = float(
        max(items[-1][0] for items in bag.values() if items) - t0
    )
    report["t0_ns"] = t0

    (OUT / "metrics.json").write_text(json.dumps(report, indent=2, ensure_ascii=False))
    print("wrote", OUT / "metrics.json")

    # plots
    plt.rcParams["axes.grid"] = True
    plt.rcParams["figure.facecolor"] = "white"
    labels = ["x", "y", "z"]
    rpy_labels = ["roll", "pitch", "yaw"]

    for side in ("Right", "Left"):
        s = series[side]
        fig, axes = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
        for i, ax in enumerate(axes):
            ax.plot(s["t_meas"], s["tgt_xyz"][:, i], label="ik_target wrist", lw=1.2)
            ax.plot(s["t_meas"], s["wrist"][:, i], label="measured wrist", lw=1.0, alpha=0.85)
            ax.set_ylabel(f"{labels[i]} (m)")
            ax.legend(loc="upper right", fontsize=8)
        axes[0].set_title(f"{side} wrist position in base_link: ik_target vs measured FK")
        axes[-1].set_xlabel("time (s)")
        fig.tight_layout()
        fig.savefig(OUT / f"{side.lower()}_xyz.png", dpi=140)
        plt.close(fig)

        fig, axes = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
        for i, ax in enumerate(axes):
            ax.plot(s["t_meas"], s["rpy_raw"][:, i], label="IK raw hand", lw=1.0)
            ax.plot(s["t_meas"], s["rpy_meas"][:, i], label="measured hand", lw=1.0, alpha=0.85)
            ax.set_ylabel(f"{rpy_labels[i]} (deg)")
            ax.legend(loc="upper right", fontsize=8)
        axes[0].set_title(
            f"{side} hand RPY (xyz, base_link): IK raw FK vs measured FK"
        )
        axes[-1].set_xlabel("time (s)")
        fig.tight_layout()
        fig.savefig(OUT / f"{side.lower()}_rpy.png", dpi=140)
        plt.close(fig)

        fig, axes = plt.subplots(7, 1, figsize=(11, 12), sharex=True)
        for i, ax in enumerate(axes):
            ax.plot(s["t_qm"], s["qm"][:, i], lw=0.9, color="C0")
            ax.set_ylabel(SDK_NAMES[i], fontsize=8)
        axes[0].set_title(f"{side} measured joint velocity (deg/s), RUN window")
        axes[-1].set_xlabel("time since bag start (s)")
        fig.tight_layout()
        fig.savefig(OUT / f"{side.lower()}_joint_vel.png", dpi=130)
        plt.close(fig)

        fig, axes = plt.subplots(7, 1, figsize=(11, 12), sharex=True)
        for i, ax in enumerate(axes):
            ax.plot(s["t_qd"], s["qd"][:, i], lw=0.7, color="C1")
            finite = s["qd"][:, i]
            finite = finite[np.isfinite(finite)]
            if finite.size:
                lim = max(float(np.percentile(np.abs(finite), 99)) * 1.4, 20.0)
                ax.set_ylim(-lim, lim)
            ax.set_ylabel(SDK_NAMES[i], fontsize=8)
        axes[0].set_title(
            f"{side} IK raw joint velocity (deg/s), y-axis at P99 so branch spikes do not flatten the trace"
        )
        axes[-1].set_xlabel("time since bag start (s)")
        fig.tight_layout()
        fig.savefig(OUT / f"{side.lower()}_joint_vel_raw.png", dpi=130)
        plt.close(fig)

        fig, ax = plt.subplots(figsize=(11, 3.2))
        ax.plot(s["t_meas"], s["pos_norm"] * 1000.0, lw=0.9)
        ax.set_ylabel("position error (mm)")
        ax.set_xlabel("time (s)")
        ax.set_title(f"{side} |ik_target wrist − measured wrist|")
        fig.tight_layout()
        fig.savefig(OUT / f"{side.lower()}_pos_err.png", dpi=140)
        plt.close(fig)

    # compact series for canvas
    canvas = {"duration_s": report["duration_s"], "sides": {}}
    for side in ("Right", "Left"):
        s = series[side]
        n = 240
        idx = np.linspace(0, len(s["t_meas"]) - 1, n).astype(int)
        idxv = np.linspace(0, len(s["t_qd"]) - 1, n).astype(int) if len(s["t_qd"]) else np.array([], dtype=int)
        canvas["sides"][side] = {
            "t": np.round(s["t_meas"][idx], 2).tolist(),
            "tgt": np.round(s["tgt_xyz"][idx], 4).tolist(),
            "wrist": np.round(s["wrist"][idx], 4).tolist(),
            "rpy_raw": np.round(np.nan_to_num(s["rpy_raw"][idx], nan=0.0), 2).tolist(),
            "rpy_meas": np.round(s["rpy_meas"][idx], 2).tolist(),
            "pos_mm": np.round(s["pos_norm"][idx] * 1000.0, 2).tolist(),
            "t_v": np.round(s["t_qd"][idxv], 2).tolist() if len(idxv) else [],
            "qd": np.round(s["qd"][idxv], 2).tolist() if len(idxv) else [],
            "t_m": np.round(s["t_qm"][np.linspace(0, len(s["t_qm"]) - 1, n).astype(int)], 2).tolist()
            if len(s["t_qm"])
            else [],
            "qm": np.round(
                s["qm"][np.linspace(0, len(s["qm"]) - 1, n).astype(int)], 2
            ).tolist()
            if len(s["qm"])
            else [],
        }
    (OUT / "series.json").write_text(json.dumps(canvas))
    print("wrote plots and series")


if __name__ == "__main__":
    main()
