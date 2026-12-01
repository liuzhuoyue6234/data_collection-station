"""SlimeVR 骨骼 → base_link 的几何换算（STATION_DESIGN.md 7.1、7.2）。只依赖 numpy。

SlimeVR 全局坐标 Y 上；ROS base_link X 前、Y 左、Z 上。骨骼单位旋转时尾端指向 −Y（schema bone.fbs）。
换算 p_base = Rz(yaw) · M · p_slime。M 写在配置里（默认按 OpenVR 约定：SlimeVR −Z 前、+X 右），
yaw 是每次 Mounting reset 时按 T 姿两臂连线求出的朝向修正（人面朝哪都不影响机械臂：
vmc_receiver 用的是相对胸口的方向）。
"""

from __future__ import annotations

import math

import numpy as np

DEFAULT_M = [[0.0, 0.0, -1.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]
TAIL = np.array([0.0, -1.0, 0.0])

LEFT_PREFIXES = ("LEFT_",)
RIGHT_PREFIXES = ("RIGHT_",)


def quat_to_mat(q) -> np.ndarray:
    x, y, z, w = (float(v) for v in q)
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def mat_to_quat(m: np.ndarray) -> tuple[float, float, float, float]:
    m = np.asarray(m, dtype=float)
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w, x, y, z = 0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        w, x, y, z = (m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        w, x, y, z = (m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        w, x, y, z = (m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s
    return (x, y, z, w)


def rot_z(theta: float) -> np.ndarray:
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def unit(v) -> np.ndarray:
    v = np.asarray(v, dtype=float)
    n = float(np.linalg.norm(v))
    return v / n if n > 1e-9 else v


def angle_deg(a, b) -> float:
    a, b = unit(a), unit(b)
    return math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(a, b))))))


def side_of(part: str) -> str:
    if part.startswith(LEFT_PREFIXES):
        return "left"
    if part.startswith(RIGHT_PREFIXES):
        return "right"
    return "center"


class SlimeFrame:
    """SlimeVR 全局 → base_link 方向（不含摆放平移）。"""

    def __init__(self, m=None, yaw_deg: float = 0.0):
        self.m0 = np.asarray(m if m is not None else DEFAULT_M, dtype=float)
        if abs(abs(np.linalg.det(self.m0)) - 1.0) > 1e-3:
            raise ValueError("slimevr_to_base 必须是正交矩阵")
        self.yaw_deg = float(yaw_deg)

    @property
    def m(self) -> np.ndarray:
        return rot_z(math.radians(self.yaw_deg)) @ self.m0

    def convert(self, bones: list[dict]) -> dict[str, dict]:
        """→ {部位: {head, rot, dir, length, tail, side}}，都在 base_link 方向下（位置是 SlimeVR 原点平移后）。"""
        m = self.m
        out = {}
        for b in bones:
            r_s = quat_to_mat(b["q"])
            d = m @ (r_s @ TAIL)
            head = m @ np.asarray(b["head"], dtype=float)
            length = float(b["length"])
            out[b["part"]] = {"head": head, "rot": m @ r_s @ m.T, "rot_s": r_s, "dir": unit(d),
                              "length": length, "tail": head + length * unit(d), "side": side_of(b["part"])}
        return out

    def chest_relative(self, bones: dict[str, dict], part: str, chest: str = "CHEST") -> np.ndarray | None:
        """某根骨骼相对胸口的方向，换到 base_link（与 vmc_receiver 的 /slimevr/human_dirs 同一含义）。"""
        if part not in bones or chest not in bones:
            return None
        r_c = bones[chest]["rot_s"]
        d_s = bones[part]["rot_s"] @ TAIL
        return unit(self.m0 @ (r_c.T @ d_s))


def heading_correction_deg(left_dir, right_dir) -> float | None:
    """T 姿两臂（左臂方向 − 右臂方向）的水平投影应指向 +Y。返回需要加到 yaw 上的修正角（度）。"""
    v = unit(left_dir) - unit(right_dir)
    h = np.array([v[0], v[1]])
    if np.linalg.norm(h) < 0.5:
        return None
    return math.degrees(math.atan2(1.0, 0.0) - math.atan2(h[1], h[0]))


def placement(bones: dict[str, dict], mode: str, robot_shoulders: dict, side_offset) -> tuple[np.ndarray, float, np.ndarray]:
    """火柴人摆放：返回 (人体参考点, 缩放, slimevr_world 原点 in base_link)。

    参考点是两肩（两根大臂的骨骼头）中点。
    side：原点 = 机器人两肩中点 + side_offset，缩放 1（看人体姿态本身）；
    overlay：原点 = 机器人两肩中点，按肩宽缩放（直接对比人臂和机械臂的方向）。
    显示位置 = 原点 + 缩放 × (骨骼位置 − 参考点)。
    """
    lr, rr = np.asarray(robot_shoulders["left"], float), np.asarray(robot_shoulders["right"], float)
    robot_mid = (lr + rr) / 2
    lu, ru = bones.get("LEFT_UPPER_ARM"), bones.get("RIGHT_UPPER_ARM")
    if lu is None or ru is None:
        ref = bones.get("CHEST", {}).get("head", np.zeros(3))
        return np.asarray(ref, float), 1.0, robot_mid + np.asarray(side_offset, float)
    ref = (lu["head"] + ru["head"]) / 2
    if mode == "overlay":
        human_w = float(np.linalg.norm(lu["head"] - ru["head"]))
        scale = float(np.linalg.norm(lr - rr)) / human_w if human_w > 0.05 else 1.0
        return ref, scale, robot_mid
    return ref, 1.0, robot_mid + np.asarray(side_offset, float)