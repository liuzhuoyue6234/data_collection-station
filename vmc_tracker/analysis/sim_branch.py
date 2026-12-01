#!/usr/bin/env python3
"""离线仿真：逆解 → 关节 One-Euro → 三次 Hermite（500 Hz）→ 正解腕心，对照目标腕心。

用法：python3 analysis/sim_branch.py [path/to/vmc_receiver.py]
不启动 ROS 节点，只执行模块里的类和函数定义。
"""
import sys
import time
from pathlib import Path

import numpy as np

SRC = Path(sys.argv[1] if len(sys.argv) > 1 else Path(__file__).resolve().parents[1] / "vmc_receiver.py")
ns = {}
exec(compile(SRC.read_text().replace('if __name__ == "__main__":\n    main()\n', ""), str(SRC), "exec"), ns)
ArmIK = ns["ArmIK"]
URDF_PATH = ns["URDF_PATH"]
OneEuroFilter = ns["OneEuroFilter"]
JointCurve = ns["JointCurve"]
plan_segment = ns["_plan_segment"]
IK_HZ = ns["IK_HZ"]
CMD_HZ = ns["CMD_HZ"]
JOINT_VEL_LIMIT = ns["JOINT_VEL_LIMIT"]
JOINT_POS_MARGIN = ns["JOINT_POS_MARGIN"]
unit = ns["unit"]


def slerp(a, b, s):
    a, b = unit(np.asarray(a, float)), unit(np.asarray(b, float))
    c = float(np.clip(np.dot(a, b), -1.0, 1.0))
    th = np.arccos(c)
    if th < 1e-6:
        return a
    return unit((np.sin((1 - s) * th) * a + np.sin(s * th) * b) / np.sin(th))


def bend_dir0(u):
    """起点的屈肘方向：小臂朝前 / 朝上弯。"""
    X, Z = np.array([1.0, 0, 0]), np.array([0, 0, 1.0])
    px = X - np.dot(X, u) * u
    return unit(px) if np.linalg.norm(px) > 0.3 else unit(Z - np.dot(Z, u) * u)


BEND_DEG = float(__import__("os").environ.get("BEND", 15.0))
# RATE=1：逆解按 120 Hz 计 q1 限速（若该版本有）。种子阶段不限速。
RATE = __import__("os").environ.get("RATE", "0") == "1"


def forearm(u, n=None, bend_deg=None):
    """人体小臂方向：大臂方向 u 朝 n 弯 bend_deg（默认 BEND_DEG，环境变量 BEND）。"""
    n = bend_dir0(u) if n is None else n
    b = np.radians(BEND_DEG if bend_deg is None else bend_deg)
    return unit(np.cos(b) * u + np.sin(b) * n)


def path_from_keys(keys, seg_s=1.0, hold_s=0.3):
    """关键方向之间按大圆插值，返回 [(t, u, f)]，120 Hz。

    屈肘方向沿路径平行移动（投影到 ⟂u 再归一化），像人一样连续，不会突然翻面。
    """
    out = []
    t = 0.0
    dt = 1.0 / IK_HZ
    u = unit(keys[0])
    n = bend_dir0(u)

    def emit(u_new):
        nonlocal t, n
        p = n - np.dot(n, u_new) * u_new
        n = unit(p) if np.linalg.norm(p) > 1e-6 else bend_dir0(u_new)
        out.append((t, u_new, forearm(u_new, n)))
        t += dt

    for _ in range(int(hold_s * IK_HZ)):
        emit(u)
    for a, b in zip(keys[:-1], keys[1:]):
        steps = int(seg_s * IK_HZ)
        for i in range(steps):
            s = (i + 1) / steps
            emit(slerp(a, b, s * s * (3 - 2 * s)))
    for _ in range(int(hold_s * IK_HZ)):
        emit(unit(keys[-1]))
    return out


def solve(arm, W, y, seed=False):
    """与 ArmIK.step 里的位置部分相同（带冗余角状态，若该版本有）。"""
    k = arm.ik
    if hasattr(k, "dt"):
        k.dt = 1.0 / IK_HZ if (RATE and not seed) else None
    if hasattr(arm, "swivel"):
        q_arm, _ = k.solve_arm(W, y, arm.q, arm.swivel)
        arm.swivel = k.swivel_out
    else:
        q_arm, _ = k.solve_arm(W, y, arm.q)
    return q_arm


def seed_arm(arm, u0, f0, branch):
    """把臂摆到第一帧目标上。branch=+1/-1 选 q2 的符号，None 用 q_home 连续。"""
    k = arm.ik
    q = k.q_home.copy()
    fwd = np.array([1.0, 0.0, 0.0])
    E, W = arm._targets(fwd, forearm(fwd))
    arm._elbow_prev = unit(E - k.S - np.dot(E - k.S, unit(W - k.S)) * unit(W - k.S))
    n = bend_dir0(fwd)
    for s in np.linspace(0.0, 1.0, 241):
        u = slerp(fwd, u0, s)
        p = n - np.dot(n, u) * u
        n = unit(p) if np.linalg.norm(p) > 1e-6 else bend_dir0(u)
        f = f0 if s == 1.0 else forearm(u, n)
        E, W = arm._targets(u, f)
        y = arm._elbow_dir(E, W)
        arm.q = q
        q[:4] = solve(arm, W, y, seed=True)
    E, W = arm._targets(u0, f0)
    if branch is not None and np.sign(q[1]) != branch:
        d1 = -np.pi if q[0] > 0 else np.pi
        q[0] += d1
        q[1] = -q[1]
        q[2] -= k.s3 * d1
        q[2] = float(np.clip(q[2], k.lower[2], k.upper[2]))
    arm.q = q.copy()
    arm.joint_filter.reset()
    return q


def run(side, samples, branch=None):
    arm = ArmIK(side, URDF_PATH)
    k = arm.ik
    lo = k.lower + JOINT_POS_MARGIN
    hi = k.upper - JOINT_POS_MARGIN
    t0, u0, f0 = samples[0]
    if ns.get("_side_deflect") is not None:
        Rs = ns["_side_deflect"](u0, side)
        if Rs is not None:
            u0, f0 = unit(Rs @ u0), unit(Rs @ f0)
    q = seed_arm(arm, u0, f0, branch)
    curve = JointCurve(q)
    curve.reset(q, t0)
    wp_q, wp_t = q.copy(), None
    rec = dict(t=[], err_raw=[], q_raw=[], flips=[], t_cmd=[], err_cmd=[], q_cmd=[])
    dt_ik = 1.0 / IK_HZ
    dt_cmd = 1.0 / CMD_HZ
    deflect = ns.get("_side_deflect")
    for t, u, f in samples:
        if deflect is not None:
            Rs = deflect(u, side)
            if Rs is not None:
                u, f = unit(Rs @ u), unit(Rs @ f)
        E, W = arm._targets(u, f)
        y = arm._elbow_dir(E, W)
        q_prev = arm.q.copy()
        t_s = time.perf_counter()
        q_arm = solve(arm, W, y)
        rec.setdefault("solve_ms", []).append((time.perf_counter() - t_s) * 1e3)
        qn = arm.q.copy()
        qn[:4] = q_arm
        arm.q = qn
        if np.sign(qn[1]) != np.sign(q_prev[1]) and np.max(np.abs(qn[:3] - q_prev[:3])) > np.pi / 2:
            rec["flips"].append((t, float(np.degrees(q_prev[1])), float(np.degrees(qn[1]))))
        rec["t"].append(t)
        rec["q_raw"].append(qn.copy())
        rec["err_raw"].append(float(np.linalg.norm(k.wrist_center(qn) - W)))
        q_pub = np.clip(arm.joint_filter.apply(qn, t=t), k.lower, k.upper)
        q_pub = np.clip(q_pub, lo, hi)
        if wp_t is not None and 1e-3 < t - wp_t < 0.2:
            v_tgt = np.clip((q_pub - wp_q) / (t - wp_t), -JOINT_VEL_LIMIT, JOINT_VEL_LIMIT)
        else:
            v_tgt = np.zeros(7)
        wp_q, wp_t = q_pub.copy(), t
        q0, v0 = curve.sample(t)
        p = plan_segment(q0, v0, q_pub, v_tgt, dt_ik)
        curve.commit(*p, t)
        for j in range(int(round(CMD_HZ / IK_HZ)) + 1):
            tc = t + j * dt_cmd
            if tc >= t + dt_ik:
                break
            qc, _ = curve.sample(tc)
            qc = np.clip(qc, lo, hi)
            curve.q = qc
            rec["t_cmd"].append(tc)
            rec["q_cmd"].append(qc.copy())
            rec["err_cmd"].append(float(np.linalg.norm(k.wrist_center(qc) - W)))
    for key in ("t", "err_raw", "q_raw", "t_cmd", "err_cmd", "q_cmd"):
        rec[key] = np.asarray(rec[key])
    return rec


def summarize(name, rec):
    e = rec["err_cmd"]
    t = rec["t_cmd"]
    bad = t[e > 0.05]
    qc = rec["q_cmd"]
    dq1 = np.abs(np.diff(qc[:, 0]))
    near = np.abs(np.sin(qc[1:, 1])) < 0.35
    q1_travel = float(np.degrees(dq1.sum()))
    q1_side = float(np.degrees(dq1[near].sum()))
    print(
        f"{name:42s} cmd err max {e.max()*1e3:5.0f} mm  >5cm {len(bad)/CMD_HZ:4.2f} s  "
        f"raw err max {rec['err_raw'].max()*1e3:5.0f} mm  flips {len(rec['flips'])}"
        + (" " + ", ".join(f"@{a:.2f}s q2 {b:+.0f}->{c:+.0f}" for a, b, c in rec["flips"]) if rec["flips"] else "")
        + f"  J1 travel {q1_travel:.0f}° (near side {q1_side:.0f}°)"
        + f"  solve p99 {np.percentile(rec['solve_ms'], 99):.1f} ms"
    )


def scenarios(side):
    sgn = 1.0 if side == "Left" else -1.0
    SIDE = np.array([0.0, sgn, 0.0])
    SIDE_UP = unit(np.array([0.05, sgn, 0.2]))
    UP = np.array([0.05, 0.0, 1.0])
    FWD = np.array([1.0, 0.0, 0.0])
    DOWN = np.array([0.05, 0.1 * sgn, -1.0])
    FWD_UP = unit(np.array([1.0, 0.0, 1.0]))
    FWD_DOWN = unit(np.array([1.0, 0.2 * sgn, -1.0]))
    SIDE_DOWN = unit(np.array([0.0, sgn, -1.0]))
    return {
        "cycle side>up>fwd>down x3": [SIDE_UP, UP, FWD, DOWN, SIDE_UP] * 3,
        "fwd>down": [FWD, DOWN],
        "up>fwd>down": [UP, FWD, DOWN],
        "up>down(via fwd 45)": [UP, FWD_UP, FWD, FWD_DOWN, DOWN],
        "fwd_up>down": [FWD_UP, FWD_DOWN, DOWN],
        "down>fwd>up>fwd>down": [DOWN, FWD, UP, FWD, DOWN],
        "side>fwd>down": [SIDE, FWD, DOWN],
        "side>down": [SIDE, SIDE_DOWN, DOWN],
        "side_down>fwd_down>down": [SIDE_DOWN, FWD_DOWN, DOWN],
        "down>side>up>fwd>down": [DOWN, SIDE_DOWN, SIDE, SIDE_UP, UP, FWD, DOWN],
    }


def cycle_variants(side):
    sgn = 1.0 if side == "Left" else -1.0
    UP = np.array([0.05, 0.0, 1.0])
    FWD = np.array([1.0, 0.0, 0.0])
    DOWN = np.array([0.05, 0.1 * sgn, -1.0])
    out = {}
    for tag, side_dir in {
        "exact": [0.0, sgn, 0.0],
        "up10": [0.0, sgn, 0.18],
        "down10": [0.0, sgn, -0.18],
        "fwd10": [0.18, sgn, 0.0],
        "back10": [-0.18, sgn, 0.0],
    }.items():
        s = unit(np.array(side_dir))
        out[f"cycle x3 side={tag}"] = [s, UP, FWD, DOWN, s] * 3
        out[f"rev cycle x3 side={tag}"] = [s, DOWN, FWD, UP, s] * 3
    return out


def bag_samples(side, t_end=20.0):
    from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    bag = str(Path(__file__).resolve().parents[1] / "slimevr_200143")
    r = SequentialReader()
    r.open(StorageOptions(uri=bag, storage_id="mcap"), ConverterOptions("cdr", "cdr"))
    types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types()}
    W, E = [], []
    t0 = None
    while r.has_next():
        topic, raw, t_ns = r.read_next()
        ts = t_ns * 1e-9
        if topic == f"/slimevr/ik_target/{side}":
            t0 = ts if t0 is None else t0
            p = deserialize_message(raw, types[topic]).pose.position
            W.append((ts, np.array([p.x, p.y, p.z])))
        elif topic == "/tf":
            for tr in deserialize_message(raw, types[topic]).transforms:
                if tr.child_frame_id == f"slimevr/elbow_target_{side}":
                    p = tr.transform.translation
                    E.append((ts, np.array([p.x, p.y, p.z])))
    tE = np.array([e[0] for e in E])
    out = []
    for ts, w in W:
        if ts - t0 > t_end:
            break
        out.append((ts - t0, E[int(np.argmin(np.abs(tE - ts)))][1], w))
    return out


def run_bag(side, branch=None):
    """录包里的目标腕心 / 肘点直接喂给逆解（跳过骨骼→方向那一步）。"""
    S = ArmIK(side, URDF_PATH).ik.S
    dirs = [(t, unit(E - S), unit(W - E)) for t, E, W in bag_samples(side)]
    return run(side, dirs, branch)


def main():
    print(f"source: {SRC}")
    which = sys.argv[2] if len(sys.argv) > 2 else "all"
    sides = (sys.argv[3],) if len(sys.argv) > 3 else ("Left", "Right")
    for side in sides:
        if which in ("all", "basic"):
            for name, keys in scenarios(side).items():
                samples = path_from_keys(keys)
                for br in (None, 1.0, -1.0):
                    tag = {None: "home", 1.0: "q2>0", -1.0: "q2<0"}[br]
                    summarize(f"{side} {name} [{tag}]", run(side, samples, br))
        if which in ("all", "cycle"):
            for name, keys in cycle_variants(side).items():
                summarize(f"{side} {name}", run(side, path_from_keys(keys), None))
        if which in ("all", "bag"):
            for br in (None, 1.0):
                tag = {None: "home", 1.0: "q2>0"}[br]
                summarize(f"{side} bag 0-20s [{tag}]", run_bag(side, br))
        print()


if __name__ == "__main__":
    main()
