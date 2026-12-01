#!/usr/bin/env python3
"""画 vmc_20261018_165214 左臂新旧对照：真机大臂偏离人体路径、J1 / J2 命令与真机模型、录包实测。

用法：python3 analysis/plot_165214.py [old.py] [new.py]  →  analysis/q1_rate_165214.png
"""
import sys
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import font_manager  # noqa: E402

HERE = Path(__file__).resolve().parent
OLD = sys.argv[1] if len(sys.argv) > 1 else str(HERE.parent / "vmc_receiver.py.bak-20261018-before-q1-rate")
NEW = sys.argv[2] if len(sys.argv) > 2 else str(HERE.parent / "vmc_receiver.py")
sys.argv = [sys.argv[0]]
sys.path.insert(0, str(HERE))
import replay_165214 as rp  # noqa: E402

for f in sorted(Path("/usr/share/fonts").rglob("NotoSansCJK-*.ttc"))[:1]:
    font_manager.fontManager.addfont(str(f))
    plt.rcParams["font.family"] = font_manager.FontProperties(fname=str(f)).get_name()
plt.rcParams["axes.unicode_minus"] = False

d = np.load(HERE / "bag_165214.npz")
rec_ns = rp.load(rp.REC)
side = "Left"
fig, ax = plt.subplots(3, 1, figsize=(11, 9), sharex=True)
for tag, src, c in (("改之前", OLD, "tab:red"), ("现在", NEW, "tab:green")):
    ns = rp.load(src)
    raw = d[f"raw_{side}"]
    rec = rp.run(ns, side, rp.human_dirs(rec_ns, side, d), raw[0].copy(), raw[:, 4:])
    rows = rp.metrics(rec, every=5)
    ax[0].plot([r[0] for r in rows], [r[1] for r in rows], c, label=f"{tag}：真机大臂偏离人体路径")
    ax[1].plot(rec["t"], np.degrees(rec["q_cmd"][:, 0]), c, ls="--", lw=1, label=f"{tag}：J1 下发命令")
    ax[1].plot(rec["t"], np.degrees(rec["q_hw"][:, 0]), c, lw=2, label=f"{tag}：J1 真机（模型）")
    ax[2].plot(rec["t"], np.degrees(rec["q_hw"][:, 1]), c, lw=2, label=f"{tag}：J2 真机（模型）")
tm, qm = d[f"meas_{side}_t"], d[f"meas_{side}"]
ax[1].plot(tm, np.degrees(qm[:, 0]), "k:", lw=1.5, label="录包实测 J1（改之前）")
ax[2].plot(tm, np.degrees(qm[:, 1]), "k:", lw=1.5, label="录包实测 J2（改之前）")
ax[0].set_ylabel("偏离 (°)")
ax[1].set_ylabel("J1 (°)")
ax[2].set_ylabel("J2 (°)")
ax[2].set_xlabel("时间 (s)")
ax[0].set_title("左臂，录包 vmc_20261018_165214：下垂 → 侧平举 → 上举（约 2 s、12 s 两次）")
for a in ax:
    a.legend(loc="upper right", fontsize=8)
    a.grid(alpha=0.3)
ax[0].set_xlim(0, 16)
plt.tight_layout()
plt.savefig(HERE / "q1_rate_165214.png", dpi=110)
