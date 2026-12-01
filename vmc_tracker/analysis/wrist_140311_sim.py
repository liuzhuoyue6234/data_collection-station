#!/usr/bin/env python3
"""腕映射方案离线对比（录包 vmc_20261019_140311）。

物理误差（base 系，肩肘用录包 joint_states_raw 的 q1..q4）：
  指向：机械臂手的远端轴 R_hand(q)·c5 对人手远端轴 H[:,0]
  扭转：绕远端轴，机械臂手上“肘轴对应轴”对人手骨骼 Y（由肘铰链几何定标，与腕数据无关）
方案：
  rec      录包里实际下发的 q5..q7
  cur_I    现行 _WRIST_B + J5 取反，但中立取单位阵（排除启动姿态的影响）
  hinge    由肘铰链定标的 B，中立取单位阵，不做 J5 取反
"""
import numpy as np
from scipy.spatial.transform import Rotation as R

import wrist_140311_ana as A


def hinge_B(arm, o):
    ik = arm.ik
    ks = []
    for k in range(len(o["t"])):
        rv = (o["upper"][k].inv() * o["fore"][k]).as_rotvec()
        if np.linalg.norm(rv) > np.radians(25):
            ks.append(rv / np.linalg.norm(rv))
    kh = np.mean(ks, 0)
    ex = np.array([1.0, 0, 0])
    kh = kh - kh @ ex * ex
    kh /= np.linalg.norm(kh)
    kr = ik.Rh0.T @ (-ik.elbow_sign * ik.axes0[3])
    c5 = ik.P_wr[:, 2]
    kr = kr - kr @ c5 * c5
    kr /= np.linalg.norm(kr)
    return np.column_stack([c5, kr, np.cross(c5, kr)]) @ np.column_stack([ex, kh, np.cross(ex, kh)]).T


def solve(arm, o, B, N=None, twist_sign=1.0):
    ik = arm.ik
    q_prev = np.zeros(7)
    q_prev[4:] = o["q"][0, 4:]
    out = []
    for k in range(len(o["t"])):
        dl = o["delta"][k] if N is None else N.inv() * o["delta"][k]
        Rd = B @ dl.as_matrix() @ B.T
        qp = q_prev.copy()
        qp[4] *= twist_sign
        qw = ik.solve_wrist(Rd, qp)
        qw[0] *= twist_sign
        qw = np.clip(qw, ik.lower[4:], ik.upper[4:])
        q_prev[4:] = qw
        out.append(qw)
    return np.array(out)


def node_wrist(side):
    """当前 vmc_receiver.py 的 ArmIK._solve_wrist，逐帧喂录包骨骼（肩肘取录包 q1..q4）。"""
    arm = A.ArmIK(side, A.URDF_PATH)
    t, chest = A.bone("Chest")
    _, up = A.bone(f"{side}UpperArm")
    _, lo = A.bone(f"{side}LowerArm")
    _, ha = A.bone(f"{side}Hand")
    _, o = A.series(side)
    arm.q[4:] = o["q"][0, 4:]
    out = []
    for k in range(len(t)):
        arm.q[:4] = o["q"][k, :4]
        arm.q[4:] = arm._solve_wrist(chest[k], up[k], lo[k], ha[k])
        out.append(arm.q[4:].copy())
    return np.array(out)


def errors(arm, o, qw, Bref):
    ik = arm.ik
    c5 = ik.P_wr[:, 2]
    y_link = Bref[:, 1]
    e_dir, e_tw = [], []
    for k in range(len(o["t"])):
        q = np.concatenate([o["q"][k, :4], qw[k]])
        T, _ = ik.chain.fk(q)
        Rh = T[:3, :3]
        H = o["hand"][k].as_matrix()
        dr, dh = Rh @ c5, H[:, 0]
        e_dir.append(np.degrees(np.arccos(np.clip(dr @ dh, -1, 1))))
        yr, yh = Rh @ y_link, H[:, 1]
        yr = yr - yr @ dh * dh
        yh = yh - yh @ dh * dh
        e_tw.append(np.degrees(abs(np.arctan2(dh @ np.cross(yh, yr), yh @ yr))))
    return np.array(e_dir), np.array(e_tw)


SEGS = {
    "Left": [("twist", 0, 7), ("twist", 20, 26), ("flex", 53, 61), ("flex", 78, 82.5),
             ("circle", 40, 48), ("circle", 89, 114), ("rest", 62, 78)],
    "Right": [("twist", 0, 11), ("twist", 48.5, 52), ("flex", 61, 84), ("circle", 84, 114),
              ("rest", 20, 48)],
}

if __name__ == "__main__":
    for side in ("Left", "Right"):
        arm, o = A.series(side)
        t = o["t"]
        Bh = hinge_B(arm, o)
        runs = {
            "rec": o["q"][:, 4:],
            "cur_I": solve(arm, o, A.WRIST_B[side], None, A.TW[side]),
            "hinge": solve(arm, o, Bh, None, 1.0),
            "node": node_wrist(side),
        }
        print(f"\n===== {side}   指向误差 / 扭转误差（中位 / 95%，deg）   q5 q6 q7 跨度")
        for name, qw in runs.items():
            ed, et = errors(arm, o, qw, Bh)
            lim = np.mean(np.any(np.abs(qw - np.clip(qw, arm.ik.lower[4:] + 1e-3, arm.ik.upper[4:] - 1e-3)) > 0, 1))
            print(f"  {name:6s} 全程 指向 {np.median(ed):5.1f}/{np.percentile(ed, 95):5.1f}  "
                  f"扭转 {np.median(et):5.1f}/{np.percentile(et, 95):5.1f}  贴限位 {lim*100:4.1f}%")
            for lab, a, b in SEGS[side]:
                k = (t >= a) & (t < b)
                span = np.degrees(np.ptp(qw[k], 0))
                print(f"      {lab:6s} {a:5.1f}-{b:5.1f}s 指向 {np.median(ed[k]):5.1f}/{np.percentile(ed[k], 95):5.1f}"
                      f"  扭转 {np.median(et[k]):5.1f}/{np.percentile(et[k], 95):5.1f}   跨度 {span.round(0)}")
