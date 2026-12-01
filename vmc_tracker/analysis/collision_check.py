#!/usr/bin/env python3
"""离线检查 BodyCollision：建模耗时、停靠姿态间距、随机关节角下各项触发比例、单次耗时。

用法：python3 analysis/collision_check.py [path/to/vmc_receiver.py]
"""
import sys
import time
from pathlib import Path

import numpy as np

SRC = Path(sys.argv[1] if len(sys.argv) > 1 else Path(__file__).resolve().parents[1] / "vmc_receiver.py")
ns = {}
exec(compile(SRC.read_text().replace('if __name__ == "__main__":\n    main()\n', ""), str(SRC), "exec"), ns)
ArmIK, URDF_PATH, BodyCollision = ns["ArmIK"], ns["URDF_PATH"], ns["BodyCollision"]
MARGIN = ns["COLLISION_MARGIN_M"]

arms = {s: ArmIK(s, URDF_PATH) for s in ("Left", "Right")}
t0 = time.perf_counter()
col = BodyCollision(arms, URDF_PATH)
print(f"build {time.perf_counter() - t0:.2f} s  {col.summary()}")

for side, arm in arms.items():
    Q = np.random.default_rng(5).uniform(arm.ik.lower, arm.ik.upper, size=(50, 7))
    Fb = col.chains[side].link_frames(Q)[arm.tip_link]
    err = max(float(np.abs(Fb[i] - col.chains[side].fk(Q[i])[0]).max()) for i in range(len(Q)))
    print(f"{side} link_frames 对照 fk 末端最大差 {err:.1e}")
print("躯干分层（z: x 范围, y 范围）：")
for k in range(len(col.slab_c)):
    c, e = col.slab_c[k], col.slab_e[k]
    if e[0] < 0:
        continue
    z = col.z0 + (k + 0.5) * ns["BODY_SLAB_M"]
    if z > -0.9:
        print(f"  z {z:+.2f}: x {c[0]-e[0]:+.3f}..{c[0]+e[0]:+.3f}  y {c[1]-e[1]:+.3f}..{c[1]+e[1]:+.3f}")
print("肩座盒：", [(np.round(c - e, 3).tolist(), np.round(c + e, 3).tolist()) for c, e in zip(col.mount_c, col.mount_e)])
for side in col.sph:
    print(side, "球：", {n.split("_", 1)[1]: f"{len(r)}×r≤{r.max()*1e3:.0f}mm" for n, (c, r) in col.sph[side].items()})


def clearance(side, q):
    """各连杆到躯干的最近距离、本臂远端到肩部的最近距离。"""
    F = col.chains[side].link_frames(q[None])
    out = {}
    for n, p in col.pts[side]:
        P = np.einsum("nij,mj->nmi", F[n][:, :3, :3], p) + F[n][:, None, :3, 3]
        out[n.split("_", 1)[1]] = float(col._body_sd(P).min())
    V = col.arm_violation(side, q[None])[0]
    m = sum(len(p) for _, p in col.pts[side])
    out["self"] = float(MARGIN - V[m:].max()) if V.size > m else float("nan")
    return out


for name in ("q_safe", "q_home", "zero"):
    print(f"\n{name}:")
    for side, arm in arms.items():
        q = {"q_safe": arm.q_safe, "q_home": arm.ik.q_home, "zero": np.zeros(7)}[name]
        print(f"  {side}: " + "  ".join(f"{k} {v*1e3:.0f}" for k, v in clearance(side, q).items()) + "  (mm)")
    qL = {"q_safe": arms["Left"].q_safe, "q_home": arms["Left"].ik.q_home, "zero": np.zeros(7)}[name]
    qR = {"q_safe": arms["Right"].q_safe, "q_home": arms["Right"].ik.q_home, "zero": np.zeros(7)}[name]
    print(f"  L↔R gap {(MARGIN - col.pair_violation(qL[None], qR[None]).max())*1e3:.0f} mm")

rng = np.random.default_rng(0)
N = 4000
print(f"\n随机关节角 {N} 组（限位内均匀）：")
for side, arm in arms.items():
    lo, hi = arm.ik.lower, arm.ik.upper
    Q = rng.uniform(lo, hi, size=(N, 7))
    F = col.chains[side].link_frames(Q)
    bits = []
    for n, p in col.pts[side]:
        P = np.einsum("nij,mj->nmi", F[n][:, :3, :3], p) + F[n][:, None, :3, 3]
        d = col._body_sd(P).min(axis=1)
        bits.append(f"{n.split('_', 1)[1]} {np.mean(d < MARGIN)*100:.0f}%")
    V = col.arm_violation(side, Q)
    m = sum(len(p) for _, p in col.pts[side])
    bits.append(f"self {np.mean(V[:, m:].max(axis=1) > 0)*100:.0f}%")
    bits.append(f"any {np.mean(V.max(axis=1) > 0)*100:.0f}%")
    print(f"  {side}: " + "  ".join(bits))

print("\n球筛选对照逐点（随机 4000 组）：")
for side, arm in arms.items():
    Q = rng.uniform(arm.ik.lower, arm.ik.upper, size=(N, 7))
    V = col.arm_violation(side, Q)
    F = col.chains[side].link_frames(Q)
    P = np.concatenate(
        [np.einsum("nij,mj->nmi", F[n][:, :3, :3], p) + F[n][:, None, :3, 3] for n, p in col.pts[side]], axis=1
    )
    Vx = MARGIN - col._body_sd(P)
    m = Vx.shape[1]
    hit = Vx > 0
    print(f"  {side}: 逐点触发 {hit.sum()} 列，筛选后一致 {np.all(np.abs(V[:, :m][hit] - Vx[hit]) < 1e-12)}，"
          f"逐点未触发的列筛选后也未触发 {not np.any(V[:, :m][~hit] > 0)}")

QL = rng.uniform(arms["Left"].ik.lower, arms["Left"].ik.upper, size=(N, 7))
QR = rng.uniform(arms["Right"].ik.lower, arms["Right"].ik.upper, size=(N, 7))
fast = np.array([col.pair_violation(QL[i:i + 1], QR[i:i + 1]).max() for i in range(N)])
CL, CR = col._pose("Left", QL)[3], col._pose("Right", QR)[3]
il = np.concatenate([col._sph_i["Left"][col._links["Left"][j]] for j in col._pair_j])
ir = np.concatenate([col._sph_i["Right"][col._links["Right"][j]] for j in col._pair_j])
full = (MARGIN - ns["_sphere_gap"](CL[:, il], col._sph_r["Left"][il], CR[:, ir], col._sph_r["Right"][ir])).max(axis=1)
hit = full > 0
print(f"两臂互碰：逐球触发 {hit.sum()} 组，连杆外接球筛选后触发一致 {np.array_equal(fast > 0, hit)}，"
      f"触发时数值一致 {np.allclose(fast[hit], full[hit])}")

for n_cfg in (1, 4, 26):
    QL = rng.uniform(arms["Left"].ik.lower, arms["Left"].ik.upper, size=(n_cfg, 7))
    QR = rng.uniform(arms["Right"].ik.lower, arms["Right"].ik.upper, size=(n_cfg, 7))
    reps = 50
    t0 = time.perf_counter()
    for _ in range(reps):
        col.arm_violation("Left", QL)
    ta = (time.perf_counter() - t0) / reps * 1e3
    t0 = time.perf_counter()
    for _ in range(reps):
        col.pair_violation(QL, QR)
    tp = (time.perf_counter() - t0) / reps * 1e3
    print(f"耗时 N={n_cfg}: arm {ta:.2f} ms  pair {tp:.2f} ms")
