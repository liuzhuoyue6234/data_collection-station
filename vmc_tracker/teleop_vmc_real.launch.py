"""VMC / SlimeVR 动捕接到天机双臂真机。

链路：
  SlimeVR VMC 127.0.0.1:39539
    → vmc_receiver.py（解析解，drive_real）
    → /arm_target_q（右，弧度）和 /left/arm_target_q（左，弧度）
    → arm_bridge → 天机 SDK

RViz 显示 arm_bridge 的实测关节角。vmc_receiver 不往 /joint_states 写命令，
避免和实测抢话题。左臂实测在 /left/joint_states，由接收器转发到 /joint_states，
robot_state_publisher 才能同时画出两条臂。

启动后双臂停在当前姿态。对齐到实测关节角之前不下发目标。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc_pkg = get_package_share_directory("tianji_robot_description")
    receiver = "/home/guoen/vmc_tracker/vmc_receiver.py"

    return LaunchDescription([
        DeclareLaunchArgument("use_rviz", default_value="true"),
        # 与 VR 真机同一档硬件限速。软件侧关节速度仍由 vmc_receiver 的 JOINT_VEL_LIMIT 卡住。
        DeclareLaunchArgument("hw_speed_ratio", default_value="40"),
        DeclareLaunchArgument("hw_acc_ratio", default_value="40"),
        DeclareLaunchArgument("impedance_kp", default_value="25.0"),
        DeclareLaunchArgument("impedance_kd", default_value="0.5"),
        # 与 vmc_receiver 的 CMD_HZ 对齐。20 ms 会把插补曲线又切成台阶。
        DeclareLaunchArgument("cmd_hz", default_value="500"),

        LogInfo(msg=(
            "VMC 真机已启动：双臂保持当前姿态，对齐反馈后才接受跟随。"
            " 开始: ros2 topic pub --once /slimevr/teleop_cmd std_msgs/msg/String \"{data: start}\""
            " 停止: \"{data: stop}\"  回停靠姿态: \"{data: home}\""
            " SlimeVR 的 VMC 指到 127.0.0.1:39539，并关掉 Enforce Constraints。"
        )),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(desc_pkg, "launch", "rviz_display.launch.py")
            ),
            launch_arguments={
                "use_gui": "false",
                "use_rviz": LaunchConfiguration("use_rviz"),
            }.items(),
        ),

        Node(
            package="arm_bridge",
            executable="arm_bridge",
            name="arm_bridge_node",
            output="screen",
            respawn=True,
            respawn_delay=2.0,
            parameters=[{
                "hw_speed_ratio": ParameterValue(
                    LaunchConfiguration("hw_speed_ratio"), value_type=int
                ),
                "hw_acc_ratio": ParameterValue(
                    LaunchConfiguration("hw_acc_ratio"), value_type=int
                ),
                "impedance_kp": ParameterValue(
                    LaunchConfiguration("impedance_kp"), value_type=float
                ),
                "impedance_kd": ParameterValue(
                    LaunchConfiguration("impedance_kd"), value_type=float
                ),
                "cmd_hz": ParameterValue(
                    LaunchConfiguration("cmd_hz"), value_type=int
                ),
            }],
        ),

        ExecuteProcess(
            cmd=["python3", receiver, "--ros-args", "-p", "drive_real:=true"],
            output="screen",
        ),
    ])
