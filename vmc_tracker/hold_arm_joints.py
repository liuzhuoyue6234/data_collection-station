#!/usr/bin/env python3
"""use_gui:=false 时把双臂停靠姿态发到 /joint_states。

robot_state_publisher 没收到活动关节角，就不会发肩肘腕的 TF，RViz 里只剩躯干，
RobotModel 报 No transform ... to base_link。

vmc_receiver 或 arm_bridge 也开始发 /joint_states 之后本进程退出，避免两家抢话题。
停靠角与 vmc_receiver.py 的 Q_SAFE_RAD 一致。
"""

from __future__ import annotations

import math
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

URDF = (
    "/home/guoen/ros2_ws_src/src/tianji_robot_description/urdf/new_wheel_urdf.urdf"
)

# SDK 顺序：肩 pitch、肩 roll、肩 yaw、肘、腕 yaw、腕 roll、腕 pitch。
Q_SAFE = {
    "right": [math.radians(d) for d in (0, -45, 0, 0, 90, 0, 0)],
    "left": [math.radians(d) for d in (0, -45, 0, 0, -90, 0, 0)],
}
SUFFIXES = (
    "shoulder_pitch_joint",
    "shoulder_roll_joint",
    "shoulder_yaw_joint",
    "elbow_joint",
    "wrist_yaw_joint",
    "wrist_roll_joint",
    "wrist_pitch_joint",
)


def _arm_positions(joint_names):
    positions = [0.0] * len(joint_names)
    for side, q in Q_SAFE.items():
        for value, suffix in zip(q, SUFFIXES):
            hits = [
                i
                for i, name in enumerate(joint_names)
                if name.replace(" ", "").startswith(side)
                and name.replace(" ", "").endswith(suffix)
            ]
            if len(hits) != 1:
                raise SystemExit(f"{side} *{suffix}: expected one joint, got {hits}")
            positions[hits[0]] = value
    return positions


class HoldArmJoints(Node):
    def __init__(self):
        super().__init__("hold_arm_joints")
        root = ET.parse(URDF).getroot()
        self._names = [
            joint.get("name")
            for joint in root.findall("joint")
            if joint.get("type") == "revolute"
        ]
        self._positions = _arm_positions(self._names)
        self._pub = self.create_publisher(JointState, "/joint_states", 10)
        self._started = time.monotonic()
        self._timer = self.create_timer(0.05, self._tick)
        self.get_logger().info(
            "RViz 停靠姿态已发到 /joint_states。"
            "vmc_receiver 或 arm_bridge 开始发关节角后，本节点退出。"
        )

    def _tick(self):
        # 自己算一个。别的节点也在发时退出，把话题让出去。
        # 启动后留半秒，避免发布器计数还没加上就误判。
        others = self.count_publishers("/joint_states") - 1
        if others > 0 and (time.monotonic() - self._started) > 0.5:
            self.get_logger().info("已有其他 /joint_states 发布者，停止停靠姿态。")
            rclpy.shutdown()
            return
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self._names
        msg.position = self._positions
        self._pub.publish(msg)


def main():
    rclpy.init()
    node = HoldArmJoints()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
