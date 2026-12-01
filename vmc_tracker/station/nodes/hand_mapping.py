"""手的原始量 → URDF 关节角、安装位姿换算（STATION_DESIGN.md 8.4）。只依赖标准库和 PyYAML。

hand_state_adapter（ROS 节点）、hands_viz.launch.py 和后端的手套标定预览都用这里，
保证同一份 hands.yaml 只有一种解释。
"""

from __future__ import annotations

import math
import os

import yaml


def _deep_merge(base: dict, over: dict) -> dict:
    out = dict(base)
    for k, v in over.items():
        out[k] = _deep_merge(out[k], v) if isinstance(v, dict) and isinstance(out.get(k), dict) else v
    return out


def load_hands_yaml(path: str) -> dict:
    """hands.yaml（含同目录 hands.local.yaml 覆盖）→ 整个文件的字典。"""
    def read(p: str) -> dict:
        if not os.path.isfile(p):
            return {}
        with open(p, encoding="utf-8") as f:
            return yaml.safe_load(f) or {}

    data = read(path)
    local = read(path[:-5] + ".local.yaml" if path.endswith(".yaml") else path + ".local")
    return _deep_merge(data, local) if local else data


def map_joint(value: float, spec: dict) -> float:
    """in 两端线性映射到 out 两端，超出部分夹住。"""
    a, b = (float(x) for x in spec["in"])
    lo, hi = (float(x) for x in spec["out"])
    if b == a:
        return lo
    s = (float(value) - a) / (b - a)
    s = min(1.0, max(0.0, s))
    return lo + s * (hi - lo)


def map_values(viz: dict, values: list[float]) -> tuple[list[str], list[float]]:
    names, positions = [], []
    for name, spec in (viz.get("joints") or {}).items():
        i = int(spec["from"])
        if i >= len(values):
            continue
        names.append(name)
        positions.append(map_joint(values[i], spec))
    return names, positions


def rest_values(viz: dict) -> list[float]:
    """还没有任何输入时用的原始量：每个关节取 in 的第一端（张开）。"""
    n = 1 + max((int(s["from"]) for s in (viz.get("joints") or {}).values()), default=-1)
    out = [0.0] * n
    for spec in (viz.get("joints") or {}).values():
        out[int(spec["from"])] = float(spec["in"][0])
    return out


def quat_from_rpy(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    """URDF 约定的 rpy（固定轴 X、Y、Z 依次转，R = Rz·Ry·Rx）→ (x, y, z, w)。"""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def mount_transform(hand: dict) -> dict:
    """{parent, child, xyz, quat}，安装静态 TF 用。"""
    xyz_rpy = [float(v) for v in (hand.get("mount_xyz_rpy") or [0, 0, 0, 0, 0, 0])]
    return {"parent": hand["mount_parent"], "child": hand["urdf"]["root_link"],
            "xyz": xyz_rpy[:3], "quat": quat_from_rpy(*xyz_rpy[3:6])}
