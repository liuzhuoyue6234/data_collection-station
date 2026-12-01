#!/usr/bin/env python3
"""发布外参 / 灵巧手安装静态 TF（P3 方案 A）。

  python3 extrinsics_tf.py --config station/config/extrinsics.yaml \
      --overrides station/data/extrinsics_overrides.yaml \
      --hands-yaml station/config/hands.yaml

每隔 reload_s 重读 overrides；改完界面即时生效，不必重启。
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import time
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from hand_mapping import load_hands_yaml, mount_transform  # noqa: E402


def rpy_to_quat(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def xyz_rpy_tf(parent: str, child: str, xyz_rpy: list[float], stamp) -> TransformStamped:
    x, y, z, roll, pitch, yaw = [float(v) for v in xyz_rpy]
    t = TransformStamped()
    t.header.stamp = stamp
    t.header.frame_id = parent
    t.child_frame_id = child
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, z
    qx, qy, qz, qw = rpy_to_quat(roll, pitch, yaw)
    t.transform.rotation.x, t.transform.rotation.y = qx, qy
    t.transform.rotation.z, t.transform.rotation.w = qz, qw
    return t


class ExtrinsicsTf(Node):
    def __init__(self, config: Path, overrides: Path, hands_yaml: Path, reload_s: float = 0.5):
        super().__init__("station_extrinsics_tf")
        self.config_path, self.overrides_path, self.hands_yaml = config, overrides, hands_yaml
        self.broadcaster = StaticTransformBroadcaster(self)
        self._sig = None
        self.create_timer(reload_s, self._publish)
        self._publish()

    def _load_yaml(self, path: Path) -> dict:
        if not path.is_file():
            return {}
        try:
            return yaml.safe_load(path.read_text(encoding="utf-8")) or {}
        except Exception as exc:
            self.get_logger().warning(f"读 {path} 失败：{exc}")
            return {}

    def _frames(self) -> list[dict]:
        base = self._load_yaml(self.config_path)
        over = self._load_yaml(self.overrides_path)
        frames = []
        for fid, spec in (base.get("frames") or {}).items():
            o = (over.get("frames") or {}).get(fid) or {}
            xyz = o.get("xyz_rpy", spec.get("xyz_rpy"))
            parent = o.get("parent", spec.get("parent"))
            child = o.get("child", spec.get("child"))
            if xyz and parent and child:
                frames.append({"id": fid, "parent": parent, "child": child, "xyz_rpy": list(xyz)})
        hands = load_hands_yaml(str(self.hands_yaml)).get("hands", {}) or {}
        hand_over = over.get("hands") or {}
        for hid in base.get("hands") or []:
            h = hands.get(hid) or {}
            if not h.get("urdf") or not h.get("mount_parent"):
                continue
            o = hand_over.get(hid) or {}
            if o.get("xyz_rpy"):
                frames.append({
                    "id": f"hand_{hid}",
                    "parent": o.get("parent") or h["mount_parent"],
                    "child": o.get("child") or h["urdf"]["root_link"],
                    "xyz_rpy": list(o["xyz_rpy"]),
                })
            else:
                m = mount_transform(h)
                frames.append({
                    "id": f"hand_{hid}",
                    "parent": m["parent"], "child": m["child"],
                    "xyz_rpy": list(h.get("mount_xyz_rpy") or [0, 0, 0, 0, 0, 0]),
                    "_quat": m["quat"], "_xyz": m["xyz"],
                })
        return frames

    def _publish(self) -> None:
        frames = self._frames()
        sig = "|".join(f"{f['id']}:{f['parent']}:{f['child']}:{f['xyz_rpy']}" for f in frames)
        if sig == self._sig:
            return
        self._sig = sig
        stamp = self.get_clock().now().to_msg()
        tfs = []
        for f in frames:
            if "_quat" in f:
                t = TransformStamped()
                t.header.stamp = stamp
                t.header.frame_id = f["parent"]
                t.child_frame_id = f["child"]
                t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = f["_xyz"]
                (t.transform.rotation.x, t.transform.rotation.y,
                 t.transform.rotation.z, t.transform.rotation.w) = f["_quat"]
                tfs.append(t)
            else:
                tfs.append(xyz_rpy_tf(f["parent"], f["child"], f["xyz_rpy"], stamp))
        if tfs:
            self.broadcaster.sendTransform(tfs)
            self.get_logger().info(f"已发 {len(tfs)} 条静态 TF：" +
                                   ", ".join(f"{f['parent']}→{f['child']}" for f in frames))


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", required=True)
    parser.add_argument("--overrides", required=True)
    parser.add_argument("--hands-yaml", required=True)
    parser.add_argument("--reload-s", type=float, default=0.5)
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = ExtrinsicsTf(Path(args.config), Path(args.overrides), Path(args.hands_yaml), args.reload_s)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
