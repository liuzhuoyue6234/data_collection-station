#!/usr/bin/env python3
"""vmc_20261018_165214 回放：录包目标 → 逆解 → 关节 One-Euro → Hermite（500 Hz）→ 真机模型。

真机模型按录包拟合（arm_bridge hw_speed_ratio = 40）：每个关节独立追命令，
速度 ≤ HW_VMAX、加速度 ≤ HW_AMAX、纯延迟 HW_LAT。用录包里的 arm_target_q 驱动这个模型，
J1–J4 与实测 joint_states 中位差 < 1°，95% < 9°。

“偏离路径”：真机大臂方向到人体大臂在过去 PATH_WIN 秒里走过的方向的最小夹角。
只是落后（沿同一路径晚到）时为 0；“乱转”（比如往前甩一圈再上去）时很大。

用法：python3 analysis/replay_165214.py [vmc_receiver.py ...]
      TL=Left 另打这条臂的时间线。NPZ=... 换别的录包（先用 bag_165214.py 导出）。
      REC=... 录包时的 vmc_receiver.py（反解侧平举前推用，默认 …bak-20261018-before-q1-rate）。
先跑 analysis/bag_165214.py 生成 analysis/bag_165214.npz。
"""
import os
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
SRCS = [Path(p) for p in sys.argv[1:]] or [HERE.parent / "vmc_receiver.py"]
REC = Path(os.environ.get("REC", HERE.parent / "vmc_receiver.py.bak-20261018-before-q1-rate"))
HW_VMAX, HW_AMAX, HW_LAT = 1.0, 3.0, 0.07
PATH_WIN = 4.0


def load(src):
    ns = {}
    exec(compile(Path(src).read_text().replace('if __name__ == "__main__":\n    main()\n', ""), str(src), "exec"), ns)
    return ns


def hw_model(tc, qc, q0):
    q, v = q0.copy(), np.zeros_like(q0)
    out = np.empty_like(qc)
    lag = int(round(HW_LAT / (tc[1] - tc[0])))
    for i in range(len(tc)):
        dt = tc[i] - tc[i - 1] if i else 0.0
        e = qc[max(i - lag, 0)] - q
        vdes = np.sign(e) * np.minimum(HW_VMAX, np.sqrt(2 * HW_AMAX * np.abs(e)))
        v = v + np.clip(vdes - v, -HW_AMAX * dt, HW_AMAX * dt)
        q = q + v * dt
        out[i] = q
    return out


def human_dirs(rec_ns, side, d):
    """录包目标（已前推、已滤波）→ 反解前推，得到人体 u、f。"""
    arm = rec_ns["ArmIK"](side, rec_ns["URDF_PATH"])
    S, unit, deflect = arm.ik.S, rec_ns["unit"], rec_ns["_side_deflect"]
    tW, W, E = d[f"W_{side}_t"], d[f"W_{side}"], d[f"E_{side}"]
    n = min(len(W), len(E))
    out = []
    for i in range(n):
        u = unit(E[i] - S)
        f = unit(W[i] - E[i])
        h = u.copy()
        for _ in range(60):
            Rs = deflect(h, side)
            h = unit(h + (u - (unit(Rs @ h) if Rs is not None else h)))
        Rs = deflect(h, side)
        Rs = np.eye(3) if Rs is None else Rs
        out.append((float(tW[i]), h, unit(Rs.T @ f)))
    return out


def run(ns, side, samples, q0, q_wr):
    ArmIK, plan, JointCurve = ns["ArmIK"], ns["_plan_segment"], ns["JointCurve"]
    IK_HZ, CMD_HZ, MARGIN, VLIM = ns["IK_HZ"], ns["CMD_HZ"], ns["JOINT_POS_MARGIN"], ns["JOINT_VEL_LIMIT"]
    unit, deflect = ns["unit"], ns["_side_deflect"]
    arm = ArmIK(side, ns["URDF_PATH"])
    k = arm.ik
    lo, hi = k.lower + MARGIN, k.upper - MARGIN
    arm.q = q0.copy()
    E0, W0 = arm._targets(samples[0][1], samples[0][2])
    arm._elbow_prev = unit(k.elbow_point(q0) - k.S)
    curve = JointCurve(q0)
    curve.reset(q0, samples[0][0])
    wp_q, wp_t = np.clip(q0, lo, hi), samples[0][0]
    t_ik, q_raw, U, Wt = [], [], [], []
    t_cmd, q_cmd = [], []
    for i, (t, u, f) in enumerate(samples):
        Rs = deflect(u, side)
        if Rs is not None:
            u, f = unit(Rs @ u), unit(Rs @ f)
        E, W = arm._targets(u, f)
        y = arm._elbow_dir(E, W)
        if hasattr(arm, "_t_prev"):
            arm._ik_dt(t)
        q_arm, _ = k.solve_arm(W, y, arm.q)
        q = np.concatenate([q_arm, q_wr[min(i, len(q_wr) - 1)]])
        arm.q = q
        qp = np.clip(np.clip(arm.joint_filter.apply(q, t=t), k.lower, k.upper), lo, hi)
        dt = t - wp_t
        v = np.clip((qp - wp_q) / dt, -VLIM, VLIM) if 1e-3 < dt < 0.2 else np.zeros(7)
        wp_q, wp_t = qp, t
        q0c, v0c = curve.sample(t)
        curve.commit(*plan(q0c, v0c, qp, v, 1.0 / IK_HZ), t)
        t_next = samples[i + 1][0] if i + 1 < len(samples) else t + 1.0 / IK_HZ
        tc = t
        while tc < t_next - 1e-9:
            qc, _ = curve.sample(tc)
            curve.q = np.clip(qc, lo, hi)
            t_cmd.append(tc)
            q_cmd.append(curve.q.copy())
            tc += 1.0 / CMD_HZ
        t_ik.append(t)
        q_raw.append(q.copy())
        U.append(unit(E - k.S))
        Wt.append(W)
    t_cmd, q_cmd = np.array(t_cmd), np.array(q_cmd)
    # 均匀重采样到 500 Hz，再过真机模型
    tg = np.arange(t_cmd[0], t_cmd[-1], 1.0 / CMD_HZ)
    idx = np.clip(np.searchsorted(t_cmd, tg), 0, len(t_cmd) - 1)
    qg = q_cmd[idx]
    q_hw = hw_model(tg, qg, qg[0])
    return dict(k=k, t_ik=np.array(t_ik), q_raw=np.array(q_raw), U=np.array(U), W=np.array(Wt),
                t=tg, q_cmd=qg, q_hw=q_hw)


def metrics(rec, every=10):
    k, tg, q_hw, q_cmd = rec["k"], rec["t"], rec["q_hw"], rec["q_cmd"]
    t_ik, U, Wt = rec["t_ik"], rec["U"], rec["W"]
    rows = []
    for i in range(0, len(tg), every):
        t = tg[i]
        Eh = k.elbow_point(q_hw[i])
        uh = (Eh - k.S) / np.linalg.norm(Eh - k.S)
        j = min(np.searchsorted(t_ik, t), len(t_ik) - 1)
        j0 = np.searchsorted(t_ik, t - PATH_WIN)
        ang = np.degrees(np.arccos(np.clip(U[j0:j + 1] @ uh, -1, 1)))
        off_path = float(ang.min())
        lag_deg = float(ang[-1])
        werr = float(np.linalg.norm(k.wrist_center(q_hw[i]) - Wt[j]))
        rows.append((t, off_path, lag_deg, werr, q_hw[i], q_cmd[i]))
    return rows


def main():
    d = np.load(os.environ.get("NPZ", HERE / "bag_165214.npz"))
    rec_ns = load(REC)
    for src in SRCS:
        ns = load(src)
        print(f"===== {src}")
        for side in ("Left", "Right"):
            samples = human_dirs(rec_ns, side, d)
            raw = d[f"raw_{side}"]
            rec = run(ns, side, samples, raw[0].copy(), raw[:, 4:])
            rows = metrics(rec)
            off = np.array([r[1] for r in rows])
            lag = np.array([r[2] for r in rows])
            we = np.array([r[3] for r in rows])
            qr = rec["q_raw"]
            vr = np.degrees(np.abs(np.diff(qr[:, :3], axis=0)) / np.diff(rec["t_ik"])[:, None])
            vc = np.degrees(np.abs(np.diff(rec["q_cmd"][:, :4], axis=0)) * 500)
            print(f"{side:5s} 偏离路径 max {off.max():4.0f}°  >15° {np.mean(off > 15) * len(off) * 0.02:4.1f} s  | "
                  f"落后 max {lag.max():4.0f}°  | 真机腕心误差 max {we.max() * 1e3:4.0f} mm  >10cm {np.mean(we > 0.1) * len(we) * 0.02:4.1f} s | "
                  f"逆解 q1/q2/q3 峰值速度 {np.percentile(vr, 99.5, axis=0).round(0)} °/s  "
                  f"命令 J1-4 {np.percentile(vc, 99.9, axis=0).round(0)} °/s")
            if os.environ.get("TL") == side:
                for t, o, lg, w, qh, qc in rows[::12]:
                    print(f"   {t:5.2f} 偏离 {o:4.0f}° 落后 {lg:4.0f}° 腕 {w * 1e3:4.0f} mm  "
                          f"真机 q123 {np.degrees(qh[:3]).round(0)}  命令 {np.degrees(qc[:3]).round(0)}")


if __name__ == "__main__":
    main()
