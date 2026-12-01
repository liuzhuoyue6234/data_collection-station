#!/usr/bin/env python3
"""两只灵巧手的状态 → URDF 关节角（STATION_DESIGN.md 8.4），由 hands_viz.launch.py 拉起。

每只手（hands.yaml 里带 viz 段的）：
  输入  viz.topic（因时手：命令 /cb_left_hand_control_cmd；Linker：实测 /cb_right_hand_state），
        viz.fallback_topic（主输入 0.5 s 没来时用），
        /station/hand_preview/<手>（后端手套标定预览，原始量；有就优先，不驱动真手）
  输出  viz.output（JointState，URDF 关节名），30 Hz；还没有任何输入时按张开姿态发，模型先能显示
        <viz.output 去掉 /joint_states>/joint_states_source（String，transient_local）：
        command / state / preview / fallback / none，说明当前显示的是什么
另发两只手的安装静态 TF（mount_parent → urdf.root_link）。
"""

from __future__ import annotations

import argparse
import os
import sys
import time

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from hand_mapping import load_hands_yaml, map_values, mount_transform, rest_values  # noqa: E402

FRESH_S = 0.5
RATE_HZ = 30.0


class HandChannel:
    def __init__(self, node: Node, name: str, hand: dict):
        self.name = name
        self.viz = hand["viz"]
        self.values = rest_values(self.viz)
        self.inputs: dict[str, tuple[float, list[float]]] = {}
        self.source = None
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        out = self.viz["output"]
        self.pub = node.create_publisher(JointState, out, 10)
        base = out[: -len("/joint_states")] if out.endswith("/joint_states") else out
        self.src_pub = node.create_publisher(String, f"{base}/joint_states_source", latched)
        primary = self.viz.get("source", "command")
        topics = [(primary, self.viz["topic"])]
        if self.viz.get("fallback_topic"):
            topics.append(("fallback", self.viz["fallback_topic"]))
        topics.append(("preview", f"/station/hand_preview/{name}"))
        self.order = ["preview", primary, "fallback"]
        for kind, topic in topics:
            # 驱动和遥操脚本有 reliable 也有 best effort，按 sensor_data（best effort）订阅都能收。
            node.create_subscription(JointState, topic, lambda m, k=kind: self._on(k, m), qos_profile_sensor_data)

    def _on(self, kind: str, msg: JointState) -> None:
        if msg.position:
            self.inputs[kind] = (time.monotonic(), list(msg.position))

    def tick(self, stamp) -> None:
        now = time.monotonic()
        source = "none"
        for kind in self.order:
            got = self.inputs.get(kind)
            if got and now - got[0] < FRESH_S:
                self.values = got[1]
                source = kind
                break
        if source != self.source:
            self.source = source
            self.src_pub.publish(String(data=source))
        names, positions = map_values(self.viz, self.values)
        msg = JointState()
        msg.header.stamp = stamp
        msg.name = names
        msg.position = positions
        self.pub.publish(msg)


class HandStateAdapter(Node):
    def __init__(self, hands: dict):
        super().__init__("hand_state_adapter")
        self.channels = [HandChannel(self, name, h) for name, h in hands.items() if h.get("viz")]
        self.static = StaticTransformBroadcaster(self)
        tfs = []
        for name, h in hands.items():
            if not h.get("urdf") or not h.get("mount_parent"):
                continue
            m = mount_transform(h)
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = m["parent"]
            t.child_frame_id = m["child"]
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = m["xyz"]
            (t.transform.rotation.x, t.transform.rotation.y,
             t.transform.rotation.z, t.transform.rotation.w) = m["quat"]
            tfs.append(t)
            self.get_logger().info(f"{name}: 安装 TF {m['parent']} → {m['child']} xyz={m['xyz']}")
        if tfs:
            self.static.sendTransform(tfs)
        self.create_timer(1.0 / RATE_HZ, self._tick)
        self.get_logger().info("手状态转换已启动：" + "，".join(
            f"{c.name} {c.viz['topic']} → {c.viz['output']}" for c in self.channels))

    def _tick(self) -> None:
        stamp = self.get_clock().now().to_msg()
        for c in self.channels:
            c.tick(stamp)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--hands-yaml", required=True)
    args, ros_args = parser.parse_known_args()
    hands = load_hands_yaml(args.hands_yaml).get("hands", {}) or {}
    rclpy.init(args=ros_args)
    node = HandStateAdapter(hands)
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
