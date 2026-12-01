#!/usr/bin/env python3
"""抬手动作的跟手延迟：人 → 目标 One-Euro → 逆解 → 关节 One-Euro → Hermite → 真机模型。

延迟按腕心高度对齐：找 τ 使 z_x(t) 与 z_人(t − τ) 的均方差最小。分开报：
  命令：下发命令相对人的延迟（软件：滤波 + 插补 + 逆解限速）
  真机：真机模型相对人的延迟（再加硬件限速）
  到位：人停下之后，真机腕心离最终目标 < 3 cm 还要多久
  偏离：真机大臂到人体大臂最近 4 s 路径的最小夹角

真机模型见 replay_165214.py（hw_speed_ratio = 40 时拟合：1.0 rad/s、3 rad/s²、0.07 s），
其它档按比例放大速度、加速度。

用法：python3 analysis/sim_lag.py [vmc_receiver.py ...]
  文件名后加 @short 表示把该版本的 SHOULDER_RATE 设成无穷（抄近路，逆解不限速）。
  HW=40,100 选真机档位；SEG=0.6 每段动作时长（s）。
"""
import os
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
ARGS = sys.argv[1:] or [str(HERE.parent / "vmc_receiver.py")]
SEG = float(os.environ.get("SEG", 0.6))
HWS = [int(x) for x in os.environ.get("HW", "40").split(",")]
HOLD = 3.0
sys.argv = [sys.argv[0]]
import replay_165214 as rp  # noqa: E402
import sim_branch as sb  # noqa: E402


def motions(side):
    s = 1.0 if side == "Left" else -1.0
    u = sb.unit
    DOWN = np.array([0.05, 0.1 * s, -1.0])
    FWD = np.array([1.0, 0.0, 0.0])
    UP = np.array([0.05, 0.0, 1.0])
    OUT45 = u(np.array([1.0, s, 0.0]))          # 斜前方 45°（肩胛面附近）
    OUT45_UP = u(np.array([0.5, 0.5 * s, 1.0]))
    FWD_UP = u(np.array([1.0, 0.0, 1.0]))
    return {
        "下垂→前平举": [DOWN, FWD],
        "下垂→前平举→上举": [DOWN, FWD, UP],
        "前平举→斜上 45°": [FWD, FWD_UP],
        "下垂→斜前 45°→斜上": [DOWN, OUT45, OUT45_UP],
        "上举→前平举→下垂": [UP, FWD, DOWN],
    }


def load(arg):
    src, _, tag = arg.partition("@")
    ns = rp.load(src)
    if tag == "short":
        ns["SHOULDER_RATE"] = np.inf
    return ns


def run(ns, side, keys):
    sb.ns.clear()
    sb.ns.update(ns)
    unit, deflect = ns["unit"], ns["_side_deflect"]
    samples = sb.path_from_keys(keys, seg_s=SEG, hold_s=0.5)
    t_stop = samples[-1][0]
    dt = 1.0 / ns["IK_HZ"]
    samples += [(t_stop + (i + 1) * dt, samples[-1][1], samples[-1][2]) for i in range(int(HOLD / dt))]
    arm = ns["ArmIK"](side, ns["URDF_PATH"])
    k = arm.ik
    t0, u0, f0 = samples[0]
    Rs = deflect(u0, side)
    if Rs is not None:
        u0, f0 = unit(Rs @ u0), unit(Rs @ f0)
    q0 = sb.seed_arm(arm, u0, f0, None)
    arm.q = q0.copy()
    plan, JointCurve = ns["_plan_segment"], ns["JointCurve"]
    MARGIN, VLIM, CMD_HZ = ns["JOINT_POS_MARGIN"], ns["JOINT_VEL_LIMIT"], ns["CMD_HZ"]
    lo, hi = k.lower + MARGIN, k.upper - MARGIN
    curve = JointCurve(q0)
    curve.reset(q0, t0)
    wp_q, wp_t = np.clip(q0, lo, hi), t0
    E0, W0 = arm._targets(u0, f0)
    arm.wrist_filter.reset()
    arm.elbow_filter.reset()
    t_ik, Wh, U = [], [], []
    t_cmd, q_cmd = [], []
    for i, (t, u, f) in enumerate(samples):
        Rs = deflect(u, side)
        if Rs is not None:
            u, f = unit(Rs @ u), unit(Rs @ f)
        E_raw, W_raw = arm._targets(u, f)
        if hasattr(arm, "_ik_dt"):
            arm._ik_dt(t)
        W = arm.wrist_filter.apply(W_raw, t=t)
        E = arm.elbow_filter.apply(E_raw, t=t)
        y = arm._elbow_dir(E, W)
        q_arm, _ = k.solve_arm(W, y, arm.q)
        q = np.concatenate([q_arm, q0[4:]])
        arm.q = q
        qp = np.clip(np.clip(arm.joint_filter.apply(q, t=t), k.lower, k.upper), lo, hi)
        dtw = t - wp_t
        v = np.clip((qp - wp_q) / dtw, -VLIM, VLIM) if 1e-3 < dtw < 0.2 else np.zeros(7)
        wp_q, wp_t = qp, t
        q0c, v0c = curve.sample(t)
        curve.commit(*plan(q0c, v0c, qp, v, dt), t)
        t_next = t + dt
        tc = t
        while tc < t_next - 1e-9:
            qc, _ = curve.sample(tc)
            curve.q = np.clip(qc, lo, hi)
            t_cmd.append(tc)
            q_cmd.append(curve.q.copy())
            tc += 1.0 / CMD_HZ
        t_ik.append(t)
        Wh.append(W_raw)
        U.append(unit(E_raw - k.S))
    return dict(k=k, t_ik=np.array(t_ik), Wh=np.array(Wh), U=np.array(U),
                t=np.array(t_cmd), q_cmd=np.array(q_cmd), t_stop=t_stop)


def delay(t, z, t_ref, z_ref, t_lo, t_hi):
    m = (t >= t_lo) & (t <= t_hi)
    best = (np.inf, 0.0)
    for tau in np.arange(0.0, 4.0, 0.01):
        zr = np.interp(t[m] - tau, t_ref, z_ref)
        e = float(np.mean((z[m] - zr) ** 2))
        if e < best[0]:
            best = (e, tau)
    return best[1]


def evaluate(rec, hw):
    k = rec["k"]
    t, qc = rec["t"], rec["q_cmd"]
    rp.HW_VMAX, rp.HW_AMAX = 1.0 * hw / 40.0, 3.0 * hw / 40.0
    qh = rp.hw_model(t, qc, qc[0])
    sel = slice(None, None, 5)
    zc = np.array([k.wrist_center(q)[2] for q in qc[sel]])
    Wh_hw = np.array([k.wrist_center(q) for q in qh[sel]])
    ts = t[sel]
    t_ik, Wh, U = rec["t_ik"], rec["Wh"], rec["U"]
    t_lo, t_hi = t_ik[0] + 0.5, rec["t_stop"] + 1.5
    d_cmd = delay(ts, zc, t_ik, Wh[:, 2], t_lo, t_hi)
    d_hw = delay(ts, Wh_hw[:, 2], t_ik, Wh[:, 2], t_lo, t_hi)
    err = np.linalg.norm(Wh_hw - Wh[-1], axis=1)
    bad = np.nonzero((ts > rec["t_stop"]) & (err > 0.03))[0]
    settle = (ts[bad[-1]] - rec["t_stop"]) if len(bad) else 0.0
    off = 0.0
    for i in range(0, len(ts), 4):
        Eh = k.elbow_point(qh[sel][i])
        uh = (Eh - k.S) / np.linalg.norm(Eh - k.S)
        j = min(np.searchsorted(t_ik, ts[i]), len(t_ik) - 1)
        j0 = np.searchsorted(t_ik, ts[i] - 4.0)
        off = max(off, float(np.degrees(np.arccos(np.clip(U[j0:j + 1] @ uh, -1, 1))).min()))
    return d_cmd, d_hw, settle, off


def main():
    print(f"每段 {SEG} s，真机档位 {HWS}")
    nss = [(a, load(a)) for a in ARGS]
    side = "Left"
    for name, keys in motions(side).items():
        print(f"--- {name}")
        for a, ns in nss:
            rec = run(ns, side, keys)
            cells = []
            for hw in HWS:
                d_cmd, d_hw, settle, off = evaluate(rec, hw)
                cells.append(f"[{hw}%] 命令 {d_cmd:4.2f} s 真机 {d_hw:4.2f} s 到位 {settle:4.2f} s 偏离 {off:3.0f}°")
            print(f"  {Path(a).name[-34:]:34s} " + " | ".join(cells))


if __name__ == "__main__":
    main()
