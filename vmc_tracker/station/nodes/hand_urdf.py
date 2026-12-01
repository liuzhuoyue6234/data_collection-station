"""两只灵巧手的 URDF 处理（STATION_DESIGN.md 8.4），只依赖标准库。

urdf_asset_server.py（给 Foxglove 的 HTTP URDF）和 station/launch/hands_viz.launch.py
（robot_state_publisher 的 robot_description）都从这里取，保证两边的连杆名一致。

- 去掉厂家演示用的 world 根（world → *_hand_base_link），改由安装 TF 挂到机械臂末端。
- prefix 给所有连杆和关节加前缀。Linker 的连杆名（hand_base_link、index_proximal …）太通用，
  加 linker_ 免得和别的模型撞名；因时左手本身就带 L_，不加。
- mesh 路径统一成 package://<package>/<相对 package_root 的路径>，
  urdf_asset_server 按 package → package_root 的表直接从源码目录读，不需要编译安装。
"""

from __future__ import annotations

import os
import xml.etree.ElementTree as ET


def load_hand_urdf(path: str, package: str, package_root: str, prefix: str = "",
                   strip_world: bool = True) -> str:
    root = ET.parse(path).getroot()
    if strip_world:
        for link in list(root.findall("link")):
            if link.get("name") == "world":
                root.remove(link)
        for joint in list(root.findall("joint")):
            parent = joint.find("parent")
            if parent is not None and parent.get("link") == "world":
                root.remove(joint)
    if prefix:
        for link in root.findall("link"):
            link.set("name", prefix + link.get("name"))
        for joint in root.findall("joint"):
            joint.set("name", prefix + joint.get("name"))
            for tag in ("parent", "child"):
                el = joint.find(tag)
                if el is not None:
                    el.set("link", prefix + el.get("link"))
            mimic = joint.find("mimic")
            if mimic is not None and mimic.get("joint"):
                mimic.set("joint", prefix + mimic.get("joint"))
    urdf_dir = os.path.dirname(os.path.abspath(path))
    pkg_root = os.path.abspath(package_root)
    for mesh in root.iter("mesh"):
        fn = mesh.get("filename") or ""
        if fn.startswith("package://"):
            rest = fn[len("package://"):]
            _, _, rel = rest.partition("/")
        else:
            rel = os.path.relpath(os.path.normpath(os.path.join(urdf_dir, fn)), pkg_root)
        mesh.set("filename", f"package://{package}/{rel}")
    return ET.tostring(root, encoding="unicode")


def hand_urdf_from_config(hand: dict) -> str:
    """hands.yaml 里一只手的 urdf 段 → URDF 字符串。"""
    u = hand["urdf"]
    return load_hand_urdf(u["path"], u["package"], u["package_root"], u.get("prefix", ""),
                          bool(u.get("strip_world", True)))


def joint_names(urdf_xml: str, include_mimic: bool = False) -> list[str]:
    root = ET.fromstring(urdf_xml)
    out = []
    for j in root.findall("joint"):
        if j.get("type") == "fixed":
            continue
        if not include_mimic and j.find("mimic") is not None:
            continue
        out.append(j.get("name"))
    return out
