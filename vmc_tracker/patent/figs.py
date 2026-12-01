#!/usr/bin/env python3
"""交底书附图。输出到 patent/figs/。"""
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch, Circle, Arc, Rectangle

plt.rcParams["font.family"] = ["Noto Sans CJK JP", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False
OUT = Path(__file__).resolve().parent / "figs"
OUT.mkdir(exist_ok=True)


def save(fig, name):
    fig.savefig(OUT / name, dpi=200, bbox_inches="tight", facecolor="white")
    plt.close(fig)


def box(ax, x, y, w, h, text, fs=10, lw=1.2, ls="-", fc="white"):
    ax.add_patch(FancyBboxPatch((x - w / 2, y - h / 2), w, h, boxstyle="round,pad=0.02,rounding_size=0.08",
                                fc=fc, ec="black", lw=lw, ls=ls))
    ax.text(x, y, text, ha="center", va="center", fontsize=fs, wrap=True)


def diamond(ax, x, y, w, h, text, fs=9):
    ax.add_patch(plt.Polygon([[x - w / 2, y], [x, y + h / 2], [x + w / 2, y], [x, y - h / 2]],
                             fc="white", ec="black", lw=1.2))
    ax.text(x, y, text, ha="center", va="center", fontsize=fs)


def arrow(ax, p, q, text=None, fs=8, rad=0.0, off=(0.05, 0.0)):
    ax.add_patch(FancyArrowPatch(p, q, arrowstyle="-|>", mutation_scale=12, lw=1.1, color="black",
                                 connectionstyle=f"arc3,rad={rad}"))
    if text:
        ax.text((p[0] + q[0]) / 2 + off[0], (p[1] + q[1]) / 2 + off[1], text, fontsize=fs, ha="left", va="center")


def flow(name, steps, width=6.4, bw=5.2, bh=0.62, gap=0.32, fs=9.5):
    """竖直流程图。steps: [(文字, 'box'|'end')]"""
    n = len(steps)
    H = n * (bh + gap) + 0.4
    fig, ax = plt.subplots(figsize=(width, H * 0.95))
    ax.set_xlim(0, width)
    ax.set_ylim(0, H)
    ax.axis("off")
    ys = [H - 0.4 - i * (bh + gap) - bh / 2 for i in range(n)]
    for i, (t, kind) in enumerate(steps):
        box(ax, width / 2, ys[i], bw, bh, t, fs=fs, fc="#f2f2f2" if kind == "end" else "white")
        if i:
            arrow(ax, (width / 2, ys[i - 1] - bh / 2), (width / 2, ys[i] + bh / 2))
    save(fig, name)


# =============================================================================
# 专利一
# =============================================================================
def p1_system():
    fig, ax = plt.subplots(figsize=(10, 5.2))
    ax.set_xlim(0, 10)
    ax.set_ylim(0, 5.2)
    ax.axis("off")
    box(ax, 1.1, 4.3, 1.9, 1.1, "惯性追踪器 ×N\n胸、大臂、小臂、手\n（100）", 9)
    box(ax, 1.1, 2.6, 1.9, 0.8, "无线接收器\n（110）", 9)
    box(ax, 1.1, 1.0, 1.9, 1.0, "动捕服务器\n姿态融合、骨架解算\n（120）", 9)
    arrow(ax, (1.1, 3.75), (1.1, 3.0), "2.4 GHz")
    arrow(ax, (1.1, 2.2), (1.1, 1.5), "USB")
    ax.add_patch(Rectangle((2.6, 0.3), 5.0, 4.6, fill=False, ls="--", lw=1.0))
    ax.text(5.1, 4.72, "遥操作控制器（200）", ha="center", fontsize=10)
    box(ax, 3.9, 4.0, 2.2, 0.62, "数据接收与逐骨骼校验\n（210）", 8.5)
    box(ax, 3.9, 3.05, 2.2, 0.62, "坐标对齐与方向提取\n（220）", 8.5)
    box(ax, 3.9, 2.1, 2.2, 0.62, "目标肘点 / 腕心构造\n（230）", 8.5)
    box(ax, 3.9, 1.15, 2.2, 0.62, "期望肘方向确定\n（240）", 8.5)
    box(ax, 6.3, 1.15, 2.2, 0.62, "闭式逆解 q1–q7\n（250）", 8.5)
    box(ax, 6.3, 2.1, 2.2, 0.62, "腕部姿态映射\n（260）", 8.5)
    box(ax, 6.3, 3.05, 2.2, 0.62, "轨迹生成 120→500 Hz\n（270）", 8.5)
    box(ax, 6.3, 4.0, 2.2, 0.62, "启停 / 对齐 / 安全\n（280）", 8.5)
    arrow(ax, (2.05, 1.0), (2.8, 3.9), rad=-0.2)
    ax.text(1.95, 2.05, "OSC/UDP\n骨骼局部\n旋转", fontsize=8, ha="left")
    for a, b in [((3.9, 3.69), (3.9, 3.36)), ((3.9, 2.74), (3.9, 2.41)), ((3.9, 1.79), (3.9, 1.46)),
                 ((5.0, 1.15), (5.2, 1.15)), ((6.3, 1.46), (6.3, 1.79)), ((6.3, 2.41), (6.3, 2.74)),
                 ((6.3, 3.36), (6.3, 3.69))]:
        arrow(ax, a, b)
    box(ax, 8.85, 3.05, 1.9, 1.0, "机械臂控制器\n关节阻抗 500 Hz\n（300）", 9)
    box(ax, 8.85, 1.2, 1.9, 1.0, "7 自由度双臂\nS-R-S 偏置肘\n（310）", 9)
    arrow(ax, (7.4, 3.05), (7.9, 3.05))
    arrow(ax, (8.85, 2.55), (8.85, 1.7))
    ax.add_patch(FancyArrowPatch((9.9, 3.3), (7.42, 4.0), arrowstyle="-|>", mutation_scale=12, lw=1.1,
                                 connectionstyle="arc3,rad=0.35"))
    ax.text(8.5, 4.55, "实测关节角（启动对齐）", fontsize=8)
    save(fig, "p1_fig1_system.png")


def p1_flow():
    flow("p1_fig2_flow.png", [
        ("S0  从机械臂模型提取肩心 S、腕心 W、等效连杆 L1/L2、零位角 φ0", "end"),
        ("S1  接收各骨骼局部旋转；逐骨骼校验，异常丢弃 / 分肢降级", "box"),
        ("S2  在胸部坐标系下计算大臂方向 u、小臂方向 f，并对齐到机器人基座系", "box"),
        ("S3  构造目标肘点 E* = S + L1·u，目标腕心 W* = E* + L2·f；分别滤波", "box"),
        ("S4  E* 投影到垂直于 SW 的平面得 n；按 |n| 门控混合，得期望肘方向 ŷ", "box"),
        ("S5  |SW| → q4（余弦定理）；双标架匹配得 R_A → 肩三轴 q1 q2 q3", "box"),
        ("S6  手相对小臂的旋转 → 肘铰链定标换系 → 腕三轴 q5 q6 q7", "box"),
        ("S7  关节滤波 → 路点 → 限速插补 → 500 Hz 下发机械臂", "end"),
    ], width=7.6, bw=7.2)


def p1_similar():
    fig, axs = plt.subplots(1, 2, figsize=(9.5, 4.2))
    # 人体
    ax = axs[0]
    S, E, W = np.array([0, 0]), np.array([0.25, -0.75]), np.array([0.95, -0.95])
    ax.plot(*zip(S, E, W), "k-", lw=3)
    for P, t in [(S, "肩"), (E, "肘"), (W, "腕")]:
        ax.add_patch(Circle(P, 0.04, fc="white", ec="k", zorder=3))
        ax.text(P[0] - 0.13, P[1] + 0.05, t, fontsize=11)
    ax.annotate("", xy=S + 0.4 * (E - S) / np.linalg.norm(E - S), xytext=S,
                arrowprops=dict(arrowstyle="-|>", lw=2, color="tab:blue"))
    ax.text(0.17, -0.25, "u", color="tab:blue", fontsize=13, style="italic")
    ax.annotate("", xy=E + 0.4 * (W - E) / np.linalg.norm(W - E), xytext=E,
                arrowprops=dict(arrowstyle="-|>", lw=2, color="tab:red"))
    ax.text(0.45, -0.72, "f", color="tab:red", fontsize=13, style="italic")
    ax.text(0.05, -0.45, "l₁（人体，未知）", fontsize=9, ha="right")
    ax.text(0.5, -1.05, "l₂（人体，未知）", fontsize=9)
    ax.set_title("（a）操作者手臂：只取方向 u、f", fontsize=11)
    ax.set_xlim(-0.4, 1.3)
    ax.set_ylim(-1.3, 0.3)
    ax.set_aspect("equal")
    ax.axis("off")
    # 机器人
    ax = axs[1]
    u = (E - S) / np.linalg.norm(E - S)
    f = (W - E) / np.linalg.norm(W - E)
    L1, L2 = 0.62, 0.68
    Er = S + L1 * u
    Wr = Er + L2 * f
    ax.plot(*zip(S, Er, Wr), "k-", lw=6, solid_capstyle="round", alpha=0.25)
    ax.plot(*zip(S, Er, Wr), "k--", lw=1.2)
    for P, t in [(S, "S 肩心"), (Er, "E* 目标肘点"), (Wr, "W* 目标腕心")]:
        ax.add_patch(Circle(P, 0.035, fc="black", ec="k", zorder=3))
        ax.text(P[0] + 0.06, P[1] + 0.03, t, fontsize=10)
    ax.text(-0.02, -0.45, "L1", fontsize=11, ha="right")
    ax.text(0.5, -0.86, "L2", fontsize=11)
    ax.text(0.0, -1.3, "E* = S + L1·u\nW* = E* + L2·f\nL1、L2 为机械臂自身等效连杆长度", fontsize=9.5)
    ax.set_title("（b）机械臂：三角形 S-E*-W* 与人体相似", fontsize=11)
    ax.set_xlim(-0.4, 1.3)
    ax.set_ylim(-1.55, 0.3)
    ax.set_aspect("equal")
    ax.axis("off")
    save(fig, "p1_fig3_similar.png")


def p1_armangle():
    fig, axs = plt.subplots(1, 2, figsize=(10, 4.8))
    ax = axs[0]
    S, W = np.array([0.0, 0.0]), np.array([0.0, -2.4])
    E = np.array([0.9, -1.0])
    C = np.array([0.0, E[1]])
    ax.plot(*zip(S, W), "k-", lw=1.2)
    ax.plot(*zip(S, E, W), color="tab:blue", lw=2.5)
    ax.add_patch(matplotlib.patches.Ellipse(C, 1.8, 0.45, fill=False, ls=":", lw=1))
    ax.annotate("", xy=E, xytext=C, arrowprops=dict(arrowstyle="-|>", lw=2, color="tab:red"))
    ax.text(0.4, -0.9, "n", color="tab:red", fontsize=13, style="italic")
    for P, t, o in [(S, "S 肩心", (0.1, 0.05)), (W, "W* 目标腕心", (0.1, -0.1)), (E, "E* 目标肘点", (0.08, 0.05)),
                    (C, "C", (-0.25, 0.05))]:
        ax.plot(*P, "ko", ms=5)
        ax.text(P[0] + o[0], P[1] + o[1], t, fontsize=9.5)
    ax.annotate("", xy=(-0.5, -1.8), xytext=(-0.5, -0.6), arrowprops=dict(arrowstyle="-|>", lw=1.2))
    ax.text(-0.95, -1.3, "d̂", fontsize=12)
    ax.text(-1.2, -3.05, "d̂ = (W* − S)/|W* − S|\nn = (E* − S) − ((E* − S)·d̂)·d̂\n肘只能落在以 SW 为轴的圆上（虚线）", fontsize=9)
    ax.set_title("（a）侧视：人体肘点投影到垂直于 SW 的平面", fontsize=10)
    ax.set_xlim(-1.3, 2.0)
    ax.set_ylim(-3.2, 0.4)
    ax.set_aspect("equal")
    ax.axis("off")

    ax = axs[1]
    t = np.linspace(0, 2 * np.pi, 300)
    ax.plot(np.cos(t), np.sin(t), "k:", lw=1)
    ax.plot(0, 0, "ko")
    ax.text(0.05, -0.15, "C（d̂ 指向纸内）", fontsize=9)
    a_n, a_p, g = np.radians(20), np.radians(110), 0.6
    a_y = a_p + g * (a_n - a_p)
    for a, c, lab, lw in [(a_n, "tab:red", "n̂：人体肘方向（本帧）", 2), (a_p, "gray", "p̂：上一帧肘方向（平行移动到本帧平面）", 1.6),
                          (a_y, "tab:green", "ŷ = Rot(d̂, g·Δψ)·p̂：输出肘方向", 2.6)]:
        ax.annotate("", xy=(np.cos(a), np.sin(a)), xytext=(0, 0), arrowprops=dict(arrowstyle="-|>", lw=lw, color=c))
        ax.text(1.08 * np.cos(a) + (0.0 if a < 1.5 else -0.1), 1.08 * np.sin(a), lab, color=c, fontsize=8.5,
                ha="left" if np.cos(a) > 0.2 else "right")
    ax.add_patch(Arc((0, 0), 0.7, 0.7, theta1=np.degrees(a_n), theta2=np.degrees(a_p)))
    ax.text(0.33 * np.cos((a_n + a_p) / 2) - 0.05, 0.33 * np.sin((a_n + a_p) / 2) + 0.05, "Δψ", fontsize=10)
    ax.text(-1.3, -1.45, "g = smoothstep((|n| − LO)/(HI − LO))，ψ_new = ψ_prev + g·(ψ_human − ψ_prev)", fontsize=9)
    ax.set_title("（b）沿 SW 轴观察：臂角混合", fontsize=10)
    ax.set_xlim(-1.5, 2.3)
    ax.set_ylim(-1.6, 1.4)
    ax.set_aspect("equal")
    ax.axis("off")
    save(fig, "p1_fig4_armangle.png")


def p1_gain():
    lo, hi = 1.5, 5.0
    x = np.linspace(0, 8, 400)
    s = np.clip((x - lo) / (hi - lo), 0, 1)
    g = s * s * (3 - 2 * s)
    fig, ax = plt.subplots(figsize=(6.4, 3.4))
    ax.plot(x, g, "k-", lw=2)
    ax.axvline(lo, color="gray", ls="--", lw=1)
    ax.axvline(hi, color="gray", ls="--", lw=1)
    ax.text(lo / 2, 0.5, "完全保持\n上一帧", ha="center", fontsize=9)
    ax.text((lo + hi) / 2, 0.5, "平滑过渡", ha="center", fontsize=9)
    ax.text(6.5, 0.5, "完全跟随\n操作者肘", ha="center", fontsize=9)
    ax.set_xlabel("|n|：人体肘点到 SW 轴的距离（cm）")
    ax.set_ylabel("混合增益 g")
    ax.set_xticks([0, lo, hi, 8])
    ax.set_xticklabels(["0", "LO=1.5\n(屈肘≈6°)", "HI=5\n(屈肘≈20°)", "8"])
    ax.set_ylim(-0.05, 1.1)
    ax.grid(alpha=0.3)
    save(fig, "p1_fig5_gain.png")


def p1_offset_elbow():
    fig, ax = plt.subplots(figsize=(6.8, 4.6))
    S = np.array([0.0, 0.0])
    W = np.array([3.4, -0.4])
    E = np.array([1.5, -1.9])
    J = E + np.array([0.18, 0.12]) * 1.4
    ax.plot(*zip(S, E, W), "k-", lw=2)
    ax.plot(*zip(S, W), "k--", lw=1)
    ax.add_patch(Circle(J, 0.12, fc="white", ec="k", lw=1.5))
    ax.plot(*J, "k+", ms=10)
    ax.plot(*zip(J, E), "k:", lw=1.2)
    ax.text(J[0] + 0.18, J[1] + 0.05, "肘关节 J4 轴（垂直纸面）", fontsize=9)
    ax.annotate("偏置 ≈18 mm（示意放大）", xy=((J[0] + E[0]) / 2, (J[1] + E[1]) / 2), xytext=(2.3, -2.2),
                fontsize=8.5, arrowprops=dict(arrowstyle="-", lw=0.8))
    for P, t, o in [(S, "S（肩三轴交点）", (-0.2, 0.18)), (W, "W（腕三轴交点）", (-0.4, 0.2)),
                    (E, "E（S 在 J4 轴上的投影）", (-1.6, -0.35))]:
        ax.add_patch(Circle(P, 0.07, fc="black"))
        ax.text(P[0] + o[0], P[1] + o[1], t, fontsize=9.5)
    ax.text(0.45, -1.1, "L1 = |SE|", fontsize=10)
    ax.text(2.55, -1.3, "L2 = |EW|", fontsize=10)
    ax.text(1.4, 0.05, "D = |SW|", fontsize=10)
    ax.add_patch(Arc(E, 0.8, 0.8, theta1=np.degrees(np.arctan2(*(W - E)[::-1])),
                     theta2=np.degrees(np.arctan2(*(S - E)[::-1])), lw=1.2))
    ax.text(E[0] - 0.05, E[1] + 0.5, "θ", fontsize=12)
    ax.text(-0.3, -2.75, "θ = arccos((L1² + L2² − D²)/(2·L1·L2))      φ(q4) = φ0 + q4，|φ| = θ\n"
                         "⇒ q4 = wrap(σ·θ − φ0)，σ 取人肘弯曲方向对应的主分支", fontsize=9.5)
    ax.set_xlim(-0.6, 4.3)
    ax.set_ylim(-3.0, 0.6)
    ax.set_aspect("equal")
    ax.axis("off")
    save(fig, "p1_fig6_offset_elbow.png")


def p1_frames():
    fig, axs = plt.subplots(1, 2, figsize=(9.6, 4.0))
    for k, (ax, title, lab) in enumerate([
        (axs[0], "（a）连杆 3 坐标系 A 中：由 q4 确定的机械臂三角形", ("x_l = S→W 方向", "y_l = S→E 去掉沿 x_l 的分量", "z_l = x_l × y_l")),
        (axs[1], "（b）基座系中：目标 SW 与期望肘方向", ("x_b = d̂（目标 S→W）", "y_b = ŷ（期望肘方向）", "z_b = x_b × y_b")),
    ]):
        rot = 0.0 if k == 0 else -0.6
        Rm = np.array([[np.cos(rot), -np.sin(rot)], [np.sin(rot), np.cos(rot)]])
        S = np.array([0, 0])
        W = Rm @ np.array([2.2, 0])
        E = Rm @ np.array([1.0, -0.8])
        ax.plot(*zip(S, E, W), "k-", lw=2)
        ax.plot(*zip(S, W), "k--", lw=1)
        x = Rm @ np.array([0.9, 0])
        y = Rm @ np.array([0, -0.9])
        ax.annotate("", xy=x, xytext=S, arrowprops=dict(arrowstyle="-|>", lw=2, color="tab:red"))
        ax.annotate("", xy=y, xytext=S, arrowprops=dict(arrowstyle="-|>", lw=2, color="tab:green"))
        ax.plot(0, 0, "o", mfc="white", mec="tab:blue", ms=10)
        ax.plot(0, 0, ".", color="tab:blue")
        ax.text(*(x + Rm @ np.array([0.0, 0.15])), lab[0], color="tab:red", fontsize=9)
        ax.text(*(y + Rm @ np.array([-0.2, -0.2])), lab[1], color="tab:green", fontsize=9)
        ax.text(-0.9, 0.35, lab[2], color="tab:blue", fontsize=9)
        ax.text(*(E + np.array([0.05, -0.2])), "E", fontsize=10)
        ax.text(*(W + np.array([0.05, 0.05])), "W", fontsize=10)
        ax.text(-0.15, -0.25, "S", fontsize=10)
        ax.set_title(title, fontsize=10)
        ax.set_xlim(-1.2, 2.8)
        ax.set_ylim(-2.3, 0.9)
        ax.set_aspect("equal")
        ax.axis("off")
    fig.text(0.5, 0.02, "R_A = [x_b  y_b  z_b] · [x_l  y_l  z_l]ᵀ      G = Pᵀ·(R_A·R_A0ᵀ)·P = Rz(q1)·Ry(q2)·Rz(s3·q3)",
             ha="center", fontsize=10.5)
    save(fig, "p1_fig7_frames.png")


def p1_mocap_state():
    fig, ax = plt.subplots(figsize=(9.6, 4.6))
    ax.set_xlim(0, 10)
    ax.set_ylim(0, 4.8)
    ax.axis("off")
    box(ax, 1.2, 3.9, 2.0, 0.7, "新样本到达", 9.5, fc="#f2f2f2")
    box(ax, 3.9, 3.9, 2.6, 0.9, "格式 / NaN / 四元数模长 /\n位置 / 骨长 检查", 9)
    box(ax, 7.2, 3.9, 2.6, 0.9, "跳变检查\nΔ角 ≤ max(θmin, ω·dt)\nΔ位 ≤ max(pmin, v·dt)", 8.5)
    box(ax, 3.9, 2.2, 2.6, 0.8, "丢弃，保持上一帧\n计入异常统计", 9)
    box(ax, 7.2, 2.2, 2.6, 0.8, "候选新基准\n自洽 ≥ 0.2 s 则重新锚定", 8.5)
    box(ax, 9.0, 0.8, 1.8, 0.8, "接受样本", 9.5, fc="#f2f2f2")
    box(ax, 4.6, 0.75, 4.6, 1.0, "骨骼可用性判定：0.25 s 无合格样本 → 掉线；\n恢复后观察 0.3 s。胸 / 大臂 / 小臂异常 → 该臂原地保持；\n手异常 → 仅冻结腕三轴", 8.5)
    arrow(ax, (2.2, 3.9), (2.6, 3.9))
    arrow(ax, (5.2, 3.9), (5.9, 3.9), "合格", off=(-0.15, 0.18))
    arrow(ax, (3.9, 3.45), (3.9, 2.6), "不合格")
    arrow(ax, (7.2, 3.45), (7.2, 2.6), "超限")
    arrow(ax, (8.5, 3.6), (9.0, 1.2), "未超限", off=(0.0, 0.3))
    arrow(ax, (5.9, 2.2), (5.2, 2.2), "未自洽", off=(-0.3, 0.2))
    arrow(ax, (8.0, 1.8), (8.6, 1.2), "自洽")
    save(fig, "p1_fig8_mocap.png")


# =============================================================================
# 专利二
# =============================================================================
def p2_shoulder():
    fig, axs = plt.subplots(1, 2, figsize=(10, 4.4))
    ax = axs[0]
    ax.add_patch(Rectangle((-0.6, -0.4), 1.2, 0.8, fill=False, lw=1.5))
    ax.add_patch(Circle((0.0, 0.0), 0.25, fill=False))
    ax.text(0, -0.65, "躯干与头部（俯视）", ha="center", fontsize=9)
    ax.plot([-2.6, 2.6], [0.0, 0.0], "k-.", lw=1)
    ax.text(-2.6, 0.55, "J1、J3 共线轴（侧平举方向，q2 = 0）", fontsize=8.5)
    for sx in (-0.6, 0.6):
        ax.add_patch(Circle((sx, 0.0), 0.06, fc="black"))
    ax.annotate("", xy=(2.0, 0.0), xytext=(0.6, 0.0), arrowprops=dict(arrowstyle="-|>", lw=3))
    ax.text(0.9, -0.3, "大臂沿 J1 轴：肩奇异", fontsize=8.5)
    ax.text(0.45, 0.15, "S", fontsize=10)
    ax.annotate("前方 +X", xy=(-2.3, 1.3), xytext=(-2.3, 0.6), arrowprops=dict(arrowstyle="-|>"), fontsize=9, ha="center")
    ax.set_title("（a）肩部奇异位置：T 姿态", fontsize=10)
    ax.set_xlim(-2.8, 2.8)
    ax.set_ylim(-1.2, 1.5)
    ax.set_aspect("equal")
    ax.axis("off")

    ax = axs[1]
    th = np.linspace(0, 2 * np.pi, 300)
    ax.plot(np.cos(th), np.sin(th), "k-", lw=1)
    ax.plot(0, 0, "ko")
    ax.text(0.05, 0.08, "J1 轴（指向纸外）", fontsize=8.5)
    ax.annotate("", xy=(0, 1.0), xytext=(0, 0), arrowprops=dict(arrowstyle="-|>", color="tab:green", lw=2))
    ax.text(0.05, 1.05, "前伸", fontsize=9)
    ax.text(-0.12, -1.15, "后方", fontsize=9, ha="right")
    ax.plot([0, 0], [-1.0, -1.25], color="tab:green", lw=4)
    ax.text(0.12, -1.42, "首选支接缝 q1 = ±178°\n（身体正后方，常用动作碰不到）", color="tab:green", fontsize=8.5)
    ax.plot([0, 0], [1.0, 1.25], color="tab:red", lw=4, ls=":")
    ax.text(0.12, 1.25, "另一支接缝（正好在前伸方向）", color="tab:red", fontsize=8.5)
    ax.text(-1.85, 0.0, "大臂绕 J1 轴\n的方位角", fontsize=9)
    ax.set_title("（b）两组等价肩部解的限位接缝位置", fontsize=10)
    ax.set_xlim(-2.0, 2.2)
    ax.set_ylim(-1.8, 1.6)
    ax.set_aspect("equal")
    ax.axis("off")
    save(fig, "p2_fig1_shoulder.png")


def _deflect(px, py, C=15.0, R=90.0, K=1.0, s=4.0):
    a = np.hypot(px, py)
    r = a / R
    b = s * (np.logaddexp(0.0, -px / s) - np.log(2.0))
    push = np.where(r < 1.0, (C + K * b) * (1 - r * r) ** 2, 0.0)
    return px + push, py


def p2_deflect_grid():
    fig, axs = plt.subplots(1, 2, figsize=(10, 4.8))
    lines = np.linspace(-80, 80, 17)
    t = np.linspace(-80, 80, 400)
    for ax, title, fn in [(axs[0], "（a）映射前：以侧平举方向为中心的等距方位投影", lambda x, y: (x, y)),
                          (axs[1], "（b）映射后：J1 轴附近整体推向前方", _deflect)]:
        for v in lines:
            x, y = fn(np.full_like(t, v), t)
            ax.plot(x, y, color="gray", lw=0.6)
            x, y = fn(t, np.full_like(t, v))
            ax.plot(x, y, color="gray", lw=0.6)
        ax.add_patch(Circle((0, 0), 90, fill=False, ls="--"))
        ax.plot(0, 0, "k*", ms=12)
        ax.text(3, -8, "J1 轴\n（侧平举）", fontsize=9)
        path = np.linspace(-60, 60, 200)
        x, y = fn(np.full_like(path, -12.0), path)
        ax.plot(x, y, color="tab:red", lw=2.2)
        ax.text(x[-1] - 40, y[-1] + 6, "人体：偏后 12° 经过侧平举", color="tab:red", fontsize=8.5)
        ax.set_xlabel("px：前(+) / 后(−)  (°)")
        ax.set_ylabel("py：上(+) / 下(−)  (°)")
        ax.set_xlim(-95, 95)
        ax.set_ylim(-95, 95)
        ax.set_aspect("equal")
        ax.set_title(title, fontsize=10)
    save(fig, "p2_fig2_deflect_grid.png")


def p2_deflect_curve():
    px = np.linspace(-40, 40, 400)
    fig, ax = plt.subplots(figsize=(6.4, 3.6))
    out, _ = _deflect(px, np.zeros_like(px))
    ax.plot(px, out, "k-", lw=2, label="前推后的机械臂方位 px'")
    ax.plot(px, px, "k:", lw=1, label="不处理（px' = px）")
    ax.axhline(0, color="tab:red", lw=1)
    ax.text(-39, 1.5, "J1 轴（px' = 0）", color="tab:red", fontsize=9)
    ax.set_xlabel("人体大臂相对侧平举的前后偏角 px（°），py = 0")
    ax.set_ylabel("机械臂 px'（°）")
    ax.legend(fontsize=9, loc="upper left")
    ax.grid(alpha=0.3)
    save(fig, "p2_fig3_deflect_curve.png")


def p2_flow():
    flow("p2_fig4_flow.png", [
        ("输入：连杆 3 目标姿态 R_A、上一帧关节角 q_prev", "end"),
        ("ZYZ 分解得 |sin q2|、两支精确解 q1e", "box"),
        ("上一帧在首选支？是 → 只生成首选支候选；否 → 两支都生成", "box"),
        ("奇异区：q1 = q1_prev + w·(q1e − q1_prev)，w = min(1, (|sin q2|/ε)²)", "box"),
        ("接缝区（|sin q2| < 0.35）：q1e 越过 ±178° 超过 8° → 改走限位内表示，每帧 ≤ 0.35 rad", "box"),
        ("对每个 q1：Paden–Kahan 子问题 2 精确求 (q2, q3)；q3 侵入余量时补 q1 候选", "box"),
        ("非首选支且 |sin q2| ∈ [0.05, 0.30]：加入首选支孪生解", "box"),
        ("每个候选截断到限位，按代价计价：腕心误差 + 跳变 + 换支 + 肘偏离 + 余量 + 非首选", "box"),
        ("连续候选腕心误差 ≤ 3 cm → 取连续最优；否则才允许换进首选支", "end"),
    ], width=8.4, bw=8.0, fs=9)


def p2_weight():
    s = np.linspace(0, 0.4, 300)
    w = np.minimum(1.0, (s / 0.15) ** 2)
    fig, ax = plt.subplots(figsize=(6.0, 3.2))
    ax.plot(s, w, "k-", lw=2)
    ax.axvline(0.15, color="gray", ls="--")
    ax.axvspan(0.05, 0.30, color="tab:green", alpha=0.12)
    ax.text(0.175, 0.55, "换支窗口\n[0.05, 0.30]", fontsize=9, color="tab:green")
    ax.axvline(0.35, color="tab:red", ls=":")
    ax.text(0.352, 0.15, "接缝区边界 0.35", fontsize=8.5, color="tab:red")
    ax.set_xlabel("|sin q2|")
    ax.set_ylabel("q1 更新权重 w")
    ax.set_xticks([0, 0.05, 0.15, 0.30, 0.35])
    ax.grid(alpha=0.3)
    save(fig, "p2_fig5_weight.png")


# =============================================================================
# 专利三
# =============================================================================
def p3_arch():
    fig, ax = plt.subplots(figsize=(10, 4.4))
    ax.set_xlim(0, 10)
    ax.set_ylim(0, 4.4)
    ax.axis("off")
    box(ax, 1.3, 3.4, 2.2, 0.9, "逆解线程 120 Hz\n输出路点 (q*, v*)", 9)
    box(ax, 4.2, 3.4, 2.6, 0.9, "规划（锁外执行）\nt_plan 处取 (q0, v0)\nHermite + 时长拉伸", 8.5)
    box(ax, 7.4, 3.4, 2.6, 0.9, "碰撞防护\n直线前瞻截断 / 曲线复核 /\n末速度置零 / 停住", 8.5)
    box(ax, 7.4, 1.3, 2.6, 0.9, "当前曲线（共享）\nq(t), v(t)", 9, fc="#f2f2f2")
    box(ax, 4.2, 1.3, 2.6, 0.9, "下发线程 500 Hz\n按 now 采样曲线\n限位内缩 0.03 rad", 8.5)
    box(ax, 1.3, 1.3, 2.2, 0.9, "机械臂控制器\n关节阻抗", 9)
    arrow(ax, (2.4, 3.4), (2.9, 3.4))
    arrow(ax, (5.5, 3.4), (6.1, 3.4))
    arrow(ax, (7.4, 2.95), (7.4, 1.75), "提交：从 t_plan 起的新一段", off=(0.08, 0))
    arrow(ax, (6.1, 1.3), (5.5, 1.3))
    arrow(ax, (2.9, 1.3), (2.4, 1.3))
    arrow(ax, (6.6, 1.75), (4.6, 2.95), "采样 (q0, v0)", rad=-0.2, off=(-0.6, 0.1))
    save(fig, "p3_fig1_arch.png")


def p3_flow_duration():
    flow("p3_fig2_duration.png", [
        ("输入：起点 (q0, v0)、路点 (q1, v1)、最短时长 T = 1/逆解频率", "end"),
        ("v0、v1 夹到关节速度上限", "box"),
        ("在 s ∈ [0,1] 的 25 个点上求三次 Hermite 的 q̇、q̈", "box"),
        ("sv = max|q̇|/v_max，sa = √(max|q̈|/a_max)，k = max(1, sv, sa)", "box"),
        ("k < 1.02 → 结束；否则 T ← k·T，最多 8 次", "box"),
        ("末速度变化夹到 a_max·T，再按上述方法求一次 T", "box"),
        ("输出该段 (q0, v0, q1, v1, T)", "end"),
    ], width=7.0, bw=6.6)


def p3_timeline():
    fig, ax = plt.subplots(figsize=(9.0, 3.8))
    t = np.linspace(0, 1.0, 400)
    old = 0.6 * np.sin(2.2 * t)
    ax.plot(t, old, color="gray", lw=2, label="旧曲线")
    tp, tc = 0.42, 0.5
    q0 = 0.6 * np.sin(2.2 * tp)
    v0 = 0.6 * 2.2 * np.cos(2.2 * tp)
    T = 0.35
    s = np.linspace(0, 1, 100)
    q1, v1 = 0.2, -0.4
    h00, h10, h01, h11 = 2 * s ** 3 - 3 * s ** 2 + 1, s ** 3 - 2 * s ** 2 + s, -2 * s ** 3 + 3 * s ** 2, s ** 3 - s ** 2
    new = h00 * q0 + h10 * T * v0 + h01 * q1 + h11 * T * v1
    ax.plot(tp + s * T, new, color="black", lw=2.2, label="新一段（从 t_plan 起计时）")
    ax.axvline(tp, color="tab:blue", ls="--")
    ax.axvline(tc, color="tab:red", ls="--")
    ax.text(tp - 0.005, -0.75, "t_plan\n取 (q0, v0)", color="tab:blue", ha="right", fontsize=9)
    ax.text(tc + 0.005, -0.75, "提交时刻\n下发线程切换", color="tab:red", fontsize=9)
    ax.axvspan(tp, tc, color="orange", alpha=0.15)
    ax.text((tp + tc) / 2, 0.75, "规划耗时\n下发仍走旧曲线", ha="center", fontsize=8.5)
    ax.plot(tp + T, q1, "ko")
    ax.text(tp + T + 0.01, q1, "路点 (q1, v1)", fontsize=9)
    ax.set_xlabel("时间")
    ax.set_ylabel("关节角")
    ax.set_ylim(-0.9, 0.95)
    ax.legend(loc="upper left", fontsize=9)
    ax.grid(alpha=0.3)
    save(fig, "p3_fig3_timeline.png")


def p3_deeper():
    fig, ax = plt.subplots(figsize=(8.0, 3.8))
    t = np.linspace(0, 1, 200)
    a = -0.02 + 0.05 * t
    b = 0.012 - 0.02 * t
    c = 0.012 + 0.0 * t + 0.003 * np.sin(8 * t)
    ax.plot(t, a * 1e3, "tab:red", lw=2, label="列 A：起点未接触，走着走着侵入 → 拦截")
    ax.plot(t, b * 1e3, "tab:green", lw=2, label="列 B：起点已贴住，向外离开 → 放行")
    ax.plot(t, np.minimum(c, 0.012) * 1e3, "tab:blue", lw=2, label="列 C：起点已贴住，沿表面滑动不加深 → 放行")
    ax.axhline(0, color="k", lw=1)
    ax.text(0.01, 1.0, "V = 余量 − 间距 = 0", fontsize=8.5)
    idx = np.argmax(a > 0)
    ax.plot(t[idx], 0, "kx", ms=10, mew=2)
    ax.text(t[idx] + 0.01, -5, "截断点（细分到约 3 mm）", fontsize=8.5)
    ax.set_xlabel("沿规划路径的参数 t（第 0 行为起点）")
    ax.set_ylabel("侵入量 V（mm）")
    ax.legend(fontsize=8.5, loc="lower right")
    ax.grid(alpha=0.3)
    ax.set_title("判据：某行任一列 V > max(V起点, 0) 即为“更深”", fontsize=10)
    save(fig, "p3_fig5_deeper.png")


def p3_flow_collision():
    flow("p3_fig6_collision_flow.png", [
        ("输入：两臂起点 q0（t_plan 处曲线值）、目标路点 q1、已规划的 Hermite 段", "end"),
        ("快速判定：直线前瞻 0.5 rad + Hermite 前 3 拍，一批算完；全部不更深 → 直接提交", "box"),
        ("否则：两臂按同一比例 t 沿关节空间直线，每 0.02 rad 采样，分块加倍搜索第一处“更深”", "box"),
        ("在碰撞格内细分 4 份，取最后一个安全点作为截断目标，末速度置 0 并重新规划", "box"),
        ("复核每段 Hermite 在 horizon 内是否更深；不通过 → 末速度置 0 再复核", "box"),
        ("仍不通过的臂（两臂互碰则两臂）停在当前曲线位置；其余提交", "end"),
    ], width=8.4, bw=8.0, fs=9)


def p3_stairs():
    rng = np.random.default_rng(3)
    t_fine = np.arange(0, 0.5, 1 / 500)
    target = lambda t: 0.8 * np.sin(2 * np.pi * 1.2 * t)
    t60 = np.arange(0, 0.5, 1 / 60)
    step = 0.06
    q = 0.0
    old = []
    for tt in t60:
        q += np.clip(target(tt) - q, -step, step)
        old.append(q)
    old_fine = np.array(old)[np.minimum((t_fine * 60).astype(int), len(old) - 1)]
    t120 = np.arange(0, 0.5 + 1e-9, 1 / 120)
    wp = target(t120) + rng.normal(0, 0.002, len(t120))
    v = np.gradient(wp, t120)
    new = np.zeros_like(t_fine)
    for i, tt in enumerate(t_fine):
        k = min(int(tt * 120), len(t120) - 2)
        T = t120[k + 1] - t120[k]
        s = (tt - t120[k]) / T
        h00, h10, h01, h11 = 2 * s ** 3 - 3 * s ** 2 + 1, s ** 3 - 2 * s ** 2 + s, -2 * s ** 3 + 3 * s ** 2, s ** 3 - s ** 2
        new[i] = h00 * wp[k] + h10 * T * v[k] + h01 * wp[k + 1] + h11 * T * v[k + 1]
    fig, ax = plt.subplots(figsize=(8.0, 3.6))
    ax.plot(t_fine, target(t_fine), "k:", lw=1, label="逆解目标")
    ax.step(t_fine, old_fine, where="post", color="tab:red", lw=1.3, label="对比：60 Hz 限速器，总线上为台阶")
    ax.plot(t_fine, new, color="tab:blue", lw=1.8, label="本方案：120 Hz 路点 + Hermite，500 Hz 采样")
    ax.plot(t120, wp, "o", ms=3, color="tab:blue")
    ax.set_xlabel("时间（s）")
    ax.set_ylabel("关节角（rad）")
    ax.legend(fontsize=8.5)
    ax.grid(alpha=0.3)
    save(fig, "p3_fig7_stairs.png")


BENT_SDK = {
    "Right": [-1.606, -0.611, 1.309, -1.553, 0.977, -0.227, 0.017],
    "Left": [1.606, -0.610, -1.309, -1.553, -0.977, -0.227, -0.017],
}


def p3_geometry():
    """用真实 URDF 网格画躯干分层包围盒和手臂切片球（侧视 x-z）。"""
    import sys
    src = Path("/home/guoen/vmc_tracker/vmc_receiver.py")
    ns = {}
    code = src.read_text().replace('if __name__ == "__main__":\n    main()\n', "")
    exec(compile(code, str(src), "exec"), ns)
    arms = {s: ns["ArmIK"](s, ns["URDF_PATH"]) for s in ("Left", "Right")}
    col = ns["BodyCollision"](arms, ns["URDF_PATH"])
    fig, axs = plt.subplots(1, 2, figsize=(10, 5.4))
    full = col.slab_e[:, 0] >= 0
    BS = ns["BODY_SLAB_M"]
    for ax, (i, j, xl, yl, title) in zip(axs, [(0, 2, "x 前（m）", "z 上（m）", "（a）侧视"), (1, 2, "y 左（m）", "z 上（m）", "（b）正视")]):
        for k in np.flatnonzero(full):
            c, e = col.slab_c[k], col.slab_e[k]
            z0 = col.z0 + k * BS
            ax.add_patch(Rectangle((c[i] - e[i], z0), 2 * e[i], BS, fill=False, lw=0.5, ec="gray"))
        for c, e in zip(col.mount_c, col.mount_e):
            ax.add_patch(Rectangle((c[i] - e[i], c[j] - e[j]), 2 * e[i], 2 * e[j], fill=False, lw=1.2, ec="k"))
        for side in ("Left", "Right"):
            q_sdk = np.array(BENT_SDK[side])
            q = np.zeros(7)
            q[arms[side].sdk_perm] = q_sdk
            _, _, _, C = col._pose(side, q[None, :])
            r = col._sph_r[side]
            for cc, rr in zip(C[0], r):
                ax.add_patch(Circle((cc[i], cc[j]), rr, fill=False, ec="tab:blue", lw=0.6))
        ax.set_xlabel(xl)
        ax.set_ylabel(yl)
        ax.set_aspect("equal")
        ax.autoscale_view()
        ax.set_title(title, fontsize=10)
        ax.grid(alpha=0.2)
    fig.suptitle("躯干 2 cm 分层包围盒（灰）、肩座包围盒（黑）、手臂连杆切片球（蓝，屈肘前伸姿态）", fontsize=10)
    axs[0].set_xlim(-0.3, 0.6)
    axs[1].set_xlim(-0.75, 0.75)
    for ax in axs:
        ax.set_ylim(col.z0 - 0.05, col.z0 + len(col.slab_c) * BS + 0.1)
    save(fig, "p3_fig4_geometry.png")
    return col.summary()


if __name__ == "__main__":
    p1_system(); p1_flow(); p1_similar(); p1_armangle(); p1_gain(); p1_offset_elbow(); p1_frames(); p1_mocap_state()
    p2_shoulder(); p2_deflect_grid(); p2_deflect_curve(); p2_flow(); p2_weight()
    p3_arch(); p3_flow_duration(); p3_timeline(); p3_deeper(); p3_flow_collision(); p3_stairs()
    print(p3_geometry())
    import shutil
    shutil.copy("/home/guoen/vmc_tracker/analysis/q1_rate_165214.png", OUT / "p2_fig6_bag.png")
    print("ok")
