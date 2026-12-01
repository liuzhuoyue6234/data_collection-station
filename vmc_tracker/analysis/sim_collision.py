#!/usr/bin/env python3
"""离线闭环：人体方向 → 逆解 → 关节 One-Euro → 节点的 _retarget（含防穿模）→ 500 Hz 曲线。

查三件事：下发曲线会不会穿模（最大侵入）、人退出来以后能不能跟回去（末段腕心误差）、
正常动作 / 录包里防穿模触发多少（以及旧版躯干盒子会触发多少）。

用法：python3 analysis/sim_collision.py [path/to/vmc_receiver.py]
"""
import sys
import threading
import time
import types
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
SRC = Path(sys.argv[1]) if len(sys.argv) > 1 else HERE.parent / "vmc_receiver.py"
OLD = HERE.parent / "vmc_receiver.py.bak-20261013-before-collision-removal"

ns = {}
exec(compile(SRC.read_text().replace('if __name__ == "__main__":\n    main()\n', ""), str(SRC), "exec"), ns)
ArmIK, URDF_PATH, BodyCollision, JointCurve = ns["ArmIK"], ns["URDF_PATH"], ns["BodyCollision"], ns["JointCurve"]
Node = ns["SlimeVRToJointStateNode"]
IK_HZ, CMD_HZ = ns["IK_HZ"], ns["CMD_HZ"]
JOINT_VEL_LIMIT, JOINT_POS_MARGIN = ns["JOINT_VEL_LIMIT"], ns["JOINT_POS_MARGIN"]
MARGIN = ns["COLLISION_MARGIN_M"]
unit = ns["unit"]


class Clock:
    t = 0.0

    def monotonic(self):
        return self.t

    def perf_counter(self):
        return time.perf_counter()


clock = Clock()
ns["time"] = types.SimpleNamespace(monotonic=clock.monotonic, perf_counter=clock.perf_counter)

arms = {s: ArmIK(s, URDF_PATH) for s in ("Left", "Right")}
t0 = time.perf_counter()
col = BodyCollision(arms, URDF_PATH)
print(f"build {time.perf_counter() - t0:.2f} s  {col.summary()}")

old_ns = {}
exec(compile(OLD.read_text().replace('if __name__ == "__main__":\n    main()\n', ""), str(OLD), "exec"), old_ns)


def old_blocked(side, q):
    """旧版（10-13 删掉的那版）会不会把这一拍挡住：采样点进躯干盒子 / 底座圆柱 / 过中线。"""
    return old_ns["_samples_blocked"](types.SimpleNamespace(side=side, ik=arms[side].ik), q)


def slerp(a, b, s):
    a, b = unit(np.asarray(a, float)), unit(np.asarray(b, float))
    c = float(np.clip(np.dot(a, b), -1.0, 1.0))
    th = np.arccos(c)
    if th < 1e-6:
        return a
    return unit((np.sin((1 - s) * th) * a + np.sin(s * th) * b) / np.sin(th))


def key_path(keys, seg_s=1.0, hold_s=0.4):
    """keys: [(uL, fL, uR, fR)]，相邻关键帧之间大圆插值，120 Hz。"""
    out = []
    for _ in range(int(hold_s * IK_HZ)):
        out.append(keys[0])
    for a, b in zip(keys[:-1], keys[1:]):
        n = int(seg_s * IK_HZ)
        for i in range(n):
            s = (i + 1) / n
            s = s * s * (3 - 2 * s)
            out.append(tuple(slerp(x, y, s) for x, y in zip(a, b)))
        for _ in range(int(hold_s * IK_HZ)):
            out.append(b)
    return out


def mirror(v):
    return np.array([v[0], -v[1], v[2]])


def both(uL, fL):
    return (np.array(uL, float), np.array(fL, float), mirror(uL), mirror(fL))


def run(name, frames, check=True, old=False):
    clock.t = 0.0
    fake = types.SimpleNamespace(
        _lock=threading.Lock(), _mode="run", _collider=col if check else None,
        _touch={s: 0 for s in arms}, _held={s: 0 for s in arms}, _step="ok", _in_contact=False,
        _curve={}, _wp_q={}, _wp_t={},
    )
    sim = {s: ArmIK(s, URDF_PATH) for s in arms}
    # 起点：第一帧目标先解几百次收敛，曲线停在那里。
    for side, arm in sim.items():
        k = 0 if side == "Left" else 2
        u, f = frames[0][k], frames[0][k + 1]
        for _ in range(240):
            E, W = arm._targets(unit(u), unit(f))
            y = arm._elbow_dir(E, W)
            arm.q[:4], _ = arm.ik.solve_arm(W, y, arm.q)
        fake._curve[side] = JointCurve(arm.q)
        fake._wp_q[side] = arm.q.copy()
        fake._wp_t[side] = 0.0
    lo = {s: a.ik.lower + JOINT_POS_MARGIN for s, a in sim.items()}
    hi = {s: a.ik.upper - JOINT_POS_MARGIN for s, a in sim.items()}
    worst = 0.0
    q0s = {s: fake._curve[s].q[None] for s in arms}
    start_pen = max(0.0, max(col.arm_violation(s, q0s[s]).max() for s in arms) - MARGIN,
                    col.pair_violation(q0s["Left"], q0s["Right"]).max() - MARGIN) * 1e3
    err_tail = {s: [] for s in arms}
    err_all = {s: [] for s in arms}
    old_hits = {s: 0 for s in arms}
    touch_frames = {s: 0 for s in arms}
    q_cmd_hist = []
    tick_ms = []
    n = len(frames)
    for i, fr in enumerate(frames):
        t = i / IK_HZ
        clock.t = t
        specs = {}
        W_tgt = {}
        for side, arm in sim.items():
            k = 0 if side == "Left" else 2
            u, f = unit(fr[k]), unit(fr[k + 1])
            E, W = arm._targets(u, f)
            W_tgt[side] = W
            y = arm._elbow_dir(E, W)
            qa, _ = arm.ik.solve_arm(W, y, arm.q)
            q = np.concatenate([qa, arm.q[4:]])
            arm.q = q
            qp = np.clip(arm.joint_filter.apply(q, t=t), lo[side], hi[side])
            dt = t - fake._wp_t[side]
            v = np.clip((qp - fake._wp_q[side]) / dt, -JOINT_VEL_LIMIT, JOINT_VEL_LIMIT) if 1e-3 < dt < 0.2 else np.zeros(7)
            fake._wp_q[side], fake._wp_t[side] = qp.copy(), t
            specs[side] = (qp, v)
            if old and old_blocked(side, qp):
                old_hits[side] += 1
        before = dict(fake._touch)
        ts = time.perf_counter()
        Node._retarget(fake, specs, "run")
        tick_ms.append((time.perf_counter() - ts) * 1e3)
        for side in arms:
            if fake._touch[side] > before[side]:
                touch_frames[side] += 1
        steps = int(round(CMD_HZ / IK_HZ))
        rows = {s: [] for s in arms}
        for j in range(steps):
            tc = t + j / CMD_HZ
            for side, curve in fake._curve.items():
                qc, _ = curve.sample(tc)
                qc = np.clip(qc, lo[side], hi[side])
                curve.q = qc
                rows[side].append(qc)
        QL, QR = np.array(rows["Left"]), np.array(rows["Right"])
        dL = MARGIN - col.arm_violation("Left", QL).max()
        dR = MARGIN - col.arm_violation("Right", QR).max()
        dP = MARGIN - col.pair_violation(QL, QR).max()
        worst = min(worst, dL, dR, dP)
        q_cmd_hist.append((QL[-1], QR[-1]))
        for side, Q in (("Left", QL), ("Right", QR)):
            err_all[side].append(np.linalg.norm(sim[side].ik.wrist_center(Q[-1]) - W_tgt[side]))
        if i >= n - int(0.3 * IK_HZ):
            for side, Q in (("Left", QL), ("Right", QR)):
                err_tail[side].append(np.linalg.norm(sim[side].ik.wrist_center(Q[-1]) - W_tgt[side]))
    return dict(
        pen=max(0.0, -worst) * 1e3, touch=touch_frames, held=dict(fake._held), old=old_hits, n=n,
        tail={s: float(np.mean(v)) * 1e3 for s, v in err_tail.items()}, ms=np.array(tick_ms),
        err={s: np.array(v) * 1e3 for s, v in err_all.items()},
        start_pen=start_pen,
    )


def report(name, frames, old=True):
    on = run(name, frames, check=True, old=old)
    off = run(name, frames, check=False)
    t, h, o = on["touch"], on["held"], on["old"]
    print(
        f"{name:30s} 侵入 关/开 {off['pen']:5.1f}/{on['pen']:4.1f} mm（起点 {on['start_pen']:.1f}）  "
        f"touch L/R {t['Left']}/{t['Right']}  hold {h['Left']}/{h['Right']}  "
        f"末段误差 开−关 L/R {on['tail']['Left'] - off['tail']['Left']:+.0f}/{on['tail']['Right'] - off['tail']['Right']:+.0f} mm  "
        f"全程逐拍差最大 {max(np.max(np.abs(on['err'][s] - off['err'][s])) for s in arms):.1f} mm  "
        f"retarget {on['ms'].mean():.2f}/{np.percentile(on['ms'], 99):.2f}/{on['ms'].max():.1f} ms"
        + (f"  旧版会挡 L/R {o['Left']}/{o['Right']}（共 {on['n']} 拍）" if old else "")
    )


DOWN = [0.05, 0.1, -1.0]
FWD = [1.0, 0.0, 0.0]
UP = [0.05, 0.0, 1.0]
SIDE = [0.0, 1.0, 0.0]

scen = {
    # 屈肘 90°，小臂从朝前扫到横在胸前（穿过躯干），再回来
    "小臂横扫穿过腹部": [both([0.15, 0.25, -1.0], FWD), both([0.15, 0.25, -1.0], [0.1, -1.0, 0.0]),
                     both([0.15, 0.25, -1.0], FWD)],
    # 大臂下垂贴身往里收、小臂朝里（手插进身体侧面）
    "手往身体侧面里插": [both(DOWN, [0.2, 0.3, -1.0]), both([0.0, -0.3, -1.0], [0.0, -1.0, -0.4]), both(DOWN, [0.2, 0.3, -1.0])],
    # 双手在身前合拢再交叉（两臂互碰）
    "双手身前合拢交叉": [both([1.0, 0.3, -0.3], [1.0, 0.0, 0.0]), both([1.0, 0.0, -0.3], [0.5, -0.9, 0.0]),
                     both([1.0, 0.3, -0.3], [1.0, 0.0, 0.0])],
    # 手从头顶往脑后压
    "手压头顶": [both(FWD, [0.3, 0.0, 1.0]), both([0.3, 0.3, 1.0], [-0.2, -1.0, -0.6]), both(FWD, [0.3, 0.0, 1.0])],
    # 正常动作，不该触发
    "正常：侧平举→上举→前伸→下垂": [both(SIDE, SIDE), both(UP, UP), both(FWD, FWD), both(DOWN, DOWN)],
    "正常：前伸屈肘手到胸前 10 cm": [both(FWD, FWD), both([0.6, 0.35, -0.7], [0.55, -0.6, 0.55]), both(FWD, FWD)],
    "正常：下垂屈肘端平": [both(DOWN, DOWN), both(DOWN, FWD), both(DOWN, DOWN)],
}

for name, keys in scen.items():
    report(name, key_path(keys))

try:
    sys.argv = [sys.argv[0], str(SRC)]
    sys.path.insert(0, str(HERE))
    import sim_branch as sb

    data = {s: sb.bag_samples(s, t_end=60.0) for s in arms}
    n = min(len(v) for v in data.values())
    frames = []
    for i in range(n):
        fr = []
        for side in ("Left", "Right"):
            _, E, W = data[side][i]
            S = arms[side].ik.S
            fr += [unit(E - S), unit(W - E)]
        frames.append(tuple(fr))
    print()
    report(f"录包 slimevr_200143 前 {n / IK_HZ:.0f} s", frames)
except Exception as exc:  # 没有 rosbag2_py 或录包时跳过
    print(f"录包回放跳过：{exc}")
