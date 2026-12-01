#!/usr/bin/env bash
# 一次 source 因时手、机械臂、雷达、两个相机的工作空间，再拉起 VMC 遥操和外设。
# 各工作空间的 setup.bash 会把前缀链重置成「自己 + 编译时的 underlay」，
# 这里在 source 过 ROS 之后只用 local_setup.bash，前缀才会叠在一起。
set -euo pipefail
set +u
source /opt/ros/jazzy/setup.bash
source /home/guoen/projects/1/inspire_hand_485_ros2/install/local_setup.bash
source /home/guoen/ros2_ws_src/install/local_setup.bash
source /home/guoen/projects/airy_ws/install/local_setup.bash
source /home/guoen/projects/realsense_ws/install/local_setup.bash
source /home/guoen/projects/Orbbec_ws/install/local_setup.bash
set -u
exec ros2 launch /home/guoen/vmc_tracker/bringup_vmc_devices.launch.py "$@"
