#!/usr/bin/env python3
"""合成动作 → 逆解 → One-Euro → Hermite → 真机模型（replay_165214 里拟合的那个）。

对照不同版本 vmc_receiver.py 的“偏离路径”（真机大臂到人体大臂最近 4 s 路径的最小夹角）
和“到位时间”（动作结束后真机大臂离目标 < 5° 还要多久）。

用法：SEG=1.5 python3 analysis/sim_hw.py old.py new.py
SEG 是每段动作的时长（s），默认 1.5。
"""
import os
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
SRCS = sys.argv[1:] or [str(HERE.parent / "vmc_receiver.py")]
SEG = float(os.environ.get("SEG", 1.5))
HOLD = 4.0

sys.argv = [sys.argv[0], SRCS[0]]
import sim_branch as sb  # noqa: E402
import replay_165214 as rp  # noqa: E402


def keys_for(side):
    s = 1.0 if side == "Left" else -1.0
    u = sb.unit
    SIDE = np.array([0.0, s, 0.0])
    UP = np.array([0.05, 0.0, 1.0])
    FWD = np.array([1.0, 0.0, 0.0])
    DOWN = np.array([0.05, 0.1 * s, -1.0])
    SIDE_UP = u(np.array([0.05, s, 0.2]))
    SIDE_DOWN = u(np.array([0.0, s, -1.0]))
    SIDE_BACK = u(np.array([-0.18, s, 0.0]))
    return {
        "down>side>up": [DOWN, SIDE_DOWN, SIDE, SIDE_UP, UP],
        "up>side>down": [UP, SIDE_UP, SIDE, SIDE_DOWN, DOWN],
        "down>side(back10)>up": [DOWN, SIDE_DOWN, SIDE_BACK, SIDE_UP, UP],
        "fwd>down": [FWD, DOWN],
        "up>fwd>down": [UP, FWD, DOWN],
        "down>fwd>up": [DOWN, FWD, UP],
        "side>fwd>down": [SIDE, FWD, DOWN],
        "cycle side>up>fwd>down x2": [SIDE_UP, UP, FWD, DOWN, SIDE_UP] * 2,
        "rev cycle x2": [SIDE_UP, DOWN, FWD, UP, SIDE_UP] * 2,
        "down>side>down (wave)": [DOWN, SIDE_DOWN, SIDE, SIDE_DOWN, DOWN],
    }


def run_one(ns, side, keys):
    sb.ns.clear()
    sb.ns.update(ns)
    sb.ArmIK = ns["ArmIK"]
    samples = sb.path_from_keys(keys, seg_s=SEG, hold_s=0.3)
    t_end = samples[-1][0]
    last = samples[-1]
    dt = 1.0 / ns["IK_HZ"]
    samples += [(t_end + (i + 1) * dt, last[1], last[2]) for i in range(int(HOLD / dt))]
    arm = ns["ArmIK"](side, ns["URDF_PATH"])
    t0, u0, f0 = samples[0]
    Rs = ns["_side_deflect"](u0, side)
    if Rs is not None:
        u0, f0 = sb.unit(Rs @ u0), sb.unit(Rs @ f0)
    q0 = sb.seed_arm(arm, u0, f0, None)
    rec = rp.run(ns, side, samples, q0, np.tile(q0[4:], (len(samples), 1)))
    rows = rp.metrics(rec, every=10)
    off = np.array([r[1] for r in rows])
    lag = np.array([r[2] for r in rows])
    t = np.array([r[0] for r in rows])
    bad = np.nonzero((t > t_end) & (lag > 5.0))[0]
    settle = (t[bad[-1]] - t_end) if len(bad) else 0.0
    return off.max(), settle


def main():
    print(f"SEG = {SEG} s/段")
    nss = [rp.load(s) for s in SRCS]
    for side in ("Left", "Right"):
        for name, keys in keys_for(side).items():
            cells = []
            for ns in nss:
                off, settle = run_one(ns, side, keys)
                cells.append(f"偏离 {off:4.0f}° 到位 {settle:4.1f} s")
            print(f"{side:5s} {name:28s} | " + " | ".join(cells))


if __name__ == "__main__":
    main()
