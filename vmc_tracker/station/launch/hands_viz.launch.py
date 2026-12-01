"""两只灵巧手的可视化（STATION_DESIGN.md 8.4）：robot_state_publisher ×2 + 手状态转换 + 安装 TF。

  ros2 launch station/launch/hands_viz.launch.py hands_yaml:=station/config/hands.yaml

每只手（hands.yaml 里带 urdf 和 viz 段的）一个 robot_state_publisher，订阅 viz.output，
robot_description 发到 /<hand>/robot_description（不占用全局 /robot_description）。
关节角和安装 TF 由 station/nodes/hand_state_adapter.py 发。
"""

import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NODES = os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(__file__))), "nodes")
sys.path.insert(0, NODES)
from hand_mapping import load_hands_yaml  # noqa: E402
from hand_urdf import hand_urdf_from_config  # noqa: E402

DEFAULT_HANDS = os.path.join(os.path.dirname(NODES), "config", "hands.yaml")


def _setup(context):
    path = LaunchConfiguration("hands_yaml").perform(context)
    hands = load_hands_yaml(path).get("hands", {}) or {}
    actions = []
    for name, hand in hands.items():
        if not hand.get("urdf") or not hand.get("viz"):
            continue
        actions.append(Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name=f"{name}_hand_state_publisher",
            output="screen",
            parameters=[{
                "robot_description": hand_urdf_from_config(hand),
                "ignore_timestamp": True,
                "publish_frequency": 30.0,
            }],
            remappings=[
                ("joint_states", hand["viz"]["output"]),
                ("robot_description", f"/{name}_hand/robot_description"),
            ],
        ))
    actions.append(ExecuteProcess(
        cmd=["python3", "-u", os.path.join(NODES, "hand_state_adapter.py"), "--hands-yaml", path],
        name="hand_state_adapter", output="screen",
    ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("hands_yaml", default_value=DEFAULT_HANDS),
        OpaqueFunction(function=_setup),
    ])
