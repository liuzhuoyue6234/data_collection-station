#!/usr/bin/env python3
"""对照：人手相对小臂（节点链路）vs joint_states_raw 的腕三轴。先跑 wrist_140311.py 生成 npz。"""
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation as R

HERE = Path(__file__).resolve().parent
SRC = HERE.parent / "vmc_receiver.py"
# 录包时的腕映射（_WRIST_B + J5 取反 + 启动第一帧当零点）在改之前的备份里。
SRC_REC = HERE.parent / "vmc_receiver.py.bak-20261019-before-wrist-hinge"


def _load(src):
    ns = {}
    exec(compile(src.read_text().replace('if __name__ == "__main__":\n    main()\n', ""), str(src), "exec"), ns)
    return ns


ns = _load(SRC)
ns_rec = _load(SRC_REC)
ArmIK, URDF_PATH = ns["ArmIK"], ns["URDF_PATH"]
WRIST_B, TW = ns_rec["_WRIST_B"], ns_rec["WRIST_TWIST_SIGN"]

d = np.load(HERE / "bag_140311.npz")
names = list(d["raw_names"])
raw_t, raw_q = d["raw_t"], d["raw_q"]


def bone(k):
    return d[f"b_{k}_t"], R.from_quat(d[f"b_{k}_q"])


def Rz(a):
    return R.from_rotvec([0, 0, a]).as_matrix()


def Ry(a):
    return R.from_rotvec([0, a, 0]).as_matrix()


def Rx(a):
    return R.from_rotvec([a, 0, 0]).as_matrix()


def series(side):
    arm = ArmIK(side, URDF_PATH)
    ik = arm.ik
    t, chest = bone("Chest")
    _, up = bone(f"{side}UpperArm")
    _, lo = bone(f"{side}LowerArm")
    _, ha = bone(f"{side}Hand")
    idx = [names.index(n) for n in arm.joint_names]
    qj = np.array([np.interp(t, raw_t, raw_q[:, i]) for i in idx]).T
    B = WRIST_B[side]
    s = TW[side]
    out = dict(t=t, q=qj, delta=[], upper=[], fore=[], hand=[], N=[])
    for k in range(len(t)):
        c, u, l, h = chest[k], up[k], lo[k], ha[k]
        U = arm._rot_to_base(arm._upper_chest(c, u))
        F = arm._rot_to_base(arm._fore_chest(c, u, l))
        H = arm._rot_to_base(arm._hand_chest(c, u, l, h))
        dl = F.inv() * H
        q5, q6, q7 = qj[k, 4:]
        M = Rz(s * q5) @ Ry(q6) @ Rx(ik.s7 * q7)
        Rd = ik.P_wr @ M @ ik.P_wr.T
        N = dl.as_matrix() @ B.T @ Rd.T @ B
        out["delta"].append(dl)
        out["upper"].append(U)
        out["fore"].append(F)
        out["hand"].append(H)
        out["N"].append(R.from_matrix(N))
    return arm, out


def twist_about_x(rot: R) -> float:
    """绕 x 轴的扭转分量（swing-twist）。"""
    x, y, z, w = rot.as_quat()
    return float(2 * np.arctan2(x, w))


if __name__ == "__main__":
    for side in ("Left", "Right"):
        arm, o = series(side)
        t = o["t"]
        Ns = R.concatenate(o["N"])
        Nm = Ns.mean()
        dev = np.degrees((Ns * Nm.inv()).magnitude())
        print(f"\n===== {side}  neutral 估计离散度: 中位 {np.median(dev):.1f}°, 95% {np.percentile(dev, 95):.1f}°")
        print("  t   | 人手相对小臂 rotvec(骨骼 X,Y,Z, deg)| 小臂扭转 | q5    q6    q7   (deg)")
        for k in range(0, len(t), 5):
            rel = Nm.inv() * o["delta"][k]
            rv = np.degrees(rel.as_rotvec())
            ft = np.degrees(twist_about_x(o["upper"][k].inv() * o["fore"][k]))
            q = np.degrees(o["q"][k, 4:])
            print(f"{t[k]:5.1f} | {rv[0]:6.1f} {rv[1]:6.1f} {rv[2]:6.1f} | {ft:6.1f} | {q[0]:6.1f} {q[1]:6.1f} {q[2]:6.1f}")
