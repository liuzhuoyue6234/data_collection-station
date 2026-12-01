#!/usr/bin/env python3
"""slimevr_184309 回放：录包里的目标已经过侧平举前推，先反解回人体方向，
再按给定版本的 vmc_receiver.py（含它自己的 _side_deflect）重跑逆解 + 插补。

用法：python3 analysis/replay_184309.py [vmc_receiver.py] [录包时用的 vmc_receiver.py]
第二个参数决定反解用哪个 _side_deflect（默认同第一个；录包时 SIDE_DEFLECT_DEG = 15）。
先跑 analysis/bag_184309.py 生成 /tmp/bag_184309.npz。
"""
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
SRC = Path(sys.argv[1]) if len(sys.argv) > 1 else HERE.parent / "vmc_receiver.py"
REC = Path(sys.argv[2]) if len(sys.argv) > 2 else HERE.parent / "vmc_receiver.py.bak-20261017-before-asym-deflect"

sys.argv = [sys.argv[0], str(SRC)]
sys.path.insert(0, str(HERE))
import sim_branch as sb  # noqa: E402

rec_ns = {}
exec(compile(REC.read_text().replace('if __name__ == "__main__":\n    main()\n', ""), str(REC), "exec"), rec_ns)
unit = sb.unit


def human_samples(side):
    d = np.load("/tmp/bag_184309.npz")
    key = "L" if side == "Left" else "R"
    E, W = d["E" + key], d["W" + key]
    t0 = d["qraw"][0, 0]
    S = sb.ArmIK(side, sb.URDF_PATH).ik.S
    deflect = rec_ns["_side_deflect"]
    out = []
    for i in range(len(W)):
        ts = W[i, 0]
        j = int(np.argmin(np.abs(E[:, 0] - ts)))
        u = unit(E[j, 1:] - S)
        f = unit(W[i, 1:] - E[j, 1:])
        h = u.copy()
        for _ in range(80):
            Rs = deflect(h, side)
            h = unit(h + (u - (unit(Rs @ h) if Rs is not None else h)))
        Rs = deflect(h, side)
        Rs = np.eye(3) if Rs is None else Rs
        out.append((ts - t0, h, unit(Rs.T @ f)))
    return out


def main():
    print(f"source: {SRC}\nrecorded with: {REC}")
    for side in ("Left", "Right"):
        rec = sb.run(side, human_samples(side))
        t, qc = rec["t_cmd"], rec["q_cmd"]
        m = (t > 3.0) & (t < 13.0)
        dq1 = np.degrees(np.abs(np.diff(qc[:, 0])))[m[1:]]
        qr = rec["q_raw"]
        mr = (rec["t"] > 3.0) & (rec["t"] < 13.0)
        jr = np.degrees(np.abs(np.diff(qr[:, 0])))[mr[1:]]
        s2 = np.abs(np.sin(qc[m, 1]))
        e = rec["err_cmd"][m]
        print(
            f"{side:5s} 3-13s  J1 travel {dq1.sum():6.0f}°  raw J1 max step {jr.max():5.1f}°  "
            f"J3 travel {np.degrees(np.abs(np.diff(qc[:, 2]))[m[1:]].sum()):6.0f}°  "
            f"min |q2| {np.degrees(np.arcsin(s2.min())):4.1f}°  flips {len(rec['flips'])}  "
            f"cmd err max {e.max()*1e3:4.0f} mm  >3cm {np.mean(e > 0.03)*100:4.1f}%"
        )


if __name__ == "__main__":
    main()
