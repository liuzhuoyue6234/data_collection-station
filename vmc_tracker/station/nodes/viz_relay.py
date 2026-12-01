#!/usr/bin/env python3
"""按配置把传感器话题降帧转发到 /viz/...（STATION_DESIGN.md 10.2）。

  python3 viz_relay.py --config station/data/run/viz_relays.yaml

配置示例：
  relays:
    - id: head_camera.color
      max_hz: 10
      topics:
        - {src: /head_camera/color/image_raw/compressed, dst: /viz/head_camera/color}
        - {src: /head_camera/color/camera_info, dst: /viz/head_camera/color/camera_info}

每隔 reload_s 重读配置：关掉的流退订（不占带宽），新开的流立刻订阅。
用系统 python3 + ROS，不依赖 station 包。
"""

from __future__ import annotations

import argparse
import time
from pathlib import Path

import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message


def _qos_sensor() -> QoSProfile:
    return QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                      history=HistoryPolicy.KEEP_LAST, depth=1,
                      durability=DurabilityPolicy.VOLATILE)


def _qos_latched() -> QoSProfile:
    return QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                      history=HistoryPolicy.KEEP_LAST, depth=1,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Relay:
    def __init__(self, node: Node, src: str, dst: str, max_hz: float):
        self.src, self.dst, self.max_hz = src, dst, max_hz
        self.min_dt = 1.0 / max_hz if max_hz > 0 else 0.0
        self.last_t = 0.0
        self.sub = self.pub = None
        self.type_name = None
        self._node = node

    def start(self) -> bool:
        types = dict(self._node.get_topic_names_and_types()).get(self.src) or []
        if not types:
            return False
        self.type_name = types[0]
        try:
            cls = get_message(self.type_name)
        except Exception as exc:
            self._node.get_logger().warning(f"无法加载 {self.type_name}（{self.src}）：{exc}")
            return False
        qos = _qos_latched() if "camera_info" in self.src or self.type_name.endswith("CameraInfo") else _qos_sensor()
        self.pub = self._node.create_publisher(cls, self.dst, qos)
        self.sub = self._node.create_subscription(cls, self.src, self._cb, qos)
        self._node.get_logger().info(f"{self.src} → {self.dst} ≤ {self.max_hz:g} Hz（{self.type_name}）")
        return True

    def _cb(self, msg) -> None:
        now = time.monotonic()
        if self.min_dt > 0 and now - self.last_t < self.min_dt:
            return
        self.last_t = now
        self.pub.publish(msg)

    def stop(self) -> None:
        if self.sub is not None:
            self._node.destroy_subscription(self.sub)
            self.sub = None
        if self.pub is not None:
            self._node.destroy_publisher(self.pub)
            self.pub = None


class VizRelayNode(Node):
    def __init__(self, config_path: Path, reload_s: float = 0.5):
        super().__init__("station_viz_relay")
        self.path = config_path
        self.reload_s = reload_s
        self.active: dict[str, Relay] = {}
        self._want_sig = ""
        self.create_timer(reload_s, self._reload)
        self.create_timer(1.0, self._retry_pending)
        self._pending: list[tuple[str, str, str, float]] = []
        self._reload()

    def _load(self) -> list[dict]:
        if not self.path.is_file():
            return []
        try:
            data = yaml.safe_load(self.path.read_text(encoding="utf-8")) or {}
        except Exception as exc:
            self.get_logger().warning(f"读配置失败：{exc}")
            return []
        return list(data.get("relays") or [])

    def _sig(self, relays: list[dict]) -> str:
        parts = []
        for r in relays:
            for t in r.get("topics") or []:
                parts.append(f"{r.get('id')}|{t.get('src')}|{t.get('dst')}|{r.get('max_hz')}")
        return "\n".join(sorted(parts))

    def _reload(self) -> None:
        relays = self._load()
        sig = self._sig(relays)
        if sig == self._want_sig and not self._pending:
            return
        self._want_sig = sig
        want: dict[str, tuple[str, str, float]] = {}
        for r in relays:
            hz = float(r.get("max_hz") or 10)
            for t in r.get("topics") or []:
                src, dst = t.get("src"), t.get("dst")
                if src and dst:
                    want[f"{src}->{dst}"] = (src, dst, hz)
        for key in list(self.active):
            if key not in want:
                self.active.pop(key).stop()
                self.get_logger().info(f"停 {key}")
        self._pending = []
        for key, (src, dst, hz) in want.items():
            cur = self.active.get(key)
            if cur is not None and abs(cur.max_hz - hz) < 1e-6:
                continue
            if cur is not None:
                cur.stop()
                del self.active[key]
            self._pending.append((key, src, dst, hz))
        self._retry_pending()

    def _retry_pending(self) -> None:
        still = []
        for key, src, dst, hz in self._pending:
            if key in self.active:
                continue
            rel = Relay(self, src, dst, hz)
            if rel.start():
                self.active[key] = rel
            else:
                still.append((key, src, dst, hz))
        self._pending = still


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", required=True)
    parser.add_argument("--reload-s", type=float, default=0.5)
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = VizRelayNode(Path(args.config), args.reload_s)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        for r in list(node.active.values()):
            r.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
