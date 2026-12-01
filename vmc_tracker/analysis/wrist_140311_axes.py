#!/usr/bin/env python3
"""各动作段的转轴：小臂系（fore⁻¹·hand 左乘差）与中立手系（右乘差）里各是哪根轴。"""
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation as R

import wrist_140311_ana as A

SEGS = {
    "Left": [(0.0, 7.0), (7.0, 17.0), (20.0, 26.0), (40.0, 48.0), (53.0, 58.0), (58.0, 61.0),
             (78.0, 82.5), (89.0, 114.0)],
    "Right": [(0.0, 11.0), (11.0, 17.0), (48.5, 52.0), (61.0, 84.0), (84.0, 114.0)],
}


def principal_axes(rvs):
    rvs = np.asarray(rvs)
    rvs = rvs - rvs.mean(0)
    _, s, vt = np.linalg.svd(rvs, full_matrices=False)
    return s / np.sqrt(len(rvs)), vt


for side in ("Left", "Right"):
    arm, o = A.series(side)
    t = o["t"]
    Nm = R.concatenate(o["N"]).mean()
    print(f"\n===== {side}: 启动中立 N = fore⁻¹·hand 的 rotvec {np.degrees(Nm.as_rotvec()).round(1)} "
          f"（{np.degrees(Nm.magnitude()):.1f}°）")
    print(f"  N⁻¹·e_x（小臂轴在中立手系里）= {Nm.inv().apply([1, 0, 0]).round(3)}")
    for a, b in SEGS[side]:
        k = np.where((t >= a) & (t < b))[0]
        # 小臂系：delta 相对段首 delta 的左乘差 delta·delta0⁻¹，转轴在小臂坐标
        d0 = o["delta"][k[0]]
        rv_f = [np.degrees((o["delta"][i] * d0.inv()).as_rotvec()) for i in k]
        sf, vf = principal_axes(rv_f)
        # 中立手系（节点 rel = N⁻¹·delta 的 rotvec）
        rv_h = [np.degrees((Nm.inv() * o["delta"][i]).as_rotvec()) for i in k]
        sh, vh = principal_axes(rv_h)
        q = np.degrees(o["q"][k, 4:])
        print(f"  {a:5.1f}-{b:5.1f}s  小臂系主轴 σ={sf.round(0)} 轴1={vf[0].round(2)} 轴2={vf[1].round(2)}")
        print(f"               中立手系主轴 σ={sh.round(0)} 轴1={vh[0].round(2)} 轴2={vh[1].round(2)}"
              f"   q5/q6/q7 范围 {np.ptp(q, 0).round(0)}")
