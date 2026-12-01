#!/usr/bin/env bash
# 本机 VMC 动捕 → 天机双臂。先 source ROS 和工作空间，再拉起 RViz、arm_bridge、接收器。
set -euo pipefail
# ROS / colcon 的 setup 会读取可选变量（AMENT_TRACE_SETUP_FILES、COLCON_TRACE）。
# set -u 下这些变量未赋值会直接报错，source 期间先关掉 nounset。
set +u
source /opt/ros/jazzy/setup.bash
source /home/guoen/ros2_ws_src/install/setup.bash
set -u
exec ros2 launch /home/guoen/vmc_tracker/teleop_vmc_real.launch.py "$@"
