# 统一启动脚本改动说明 — 移除舞肌手、加入因时手 + 天机双臂机械臂

- **文件**：`/home/guoen/projects/bringup_all_devices.launch.py`
- **日期**：2026-08-12
- **原脚本备份**：`bringup_all_devices.launch.py.bak-20260812-before-inspire-arm`（同目录）

---

## 一、本次改了什么

| 动作 | 对象 | 说明 |
|------|------|------|
| ❌ 删除 | **舞肌手** `wujihand_bringup`（`wujihand.launch.py`） | 灵巧手 C++ 驱动 |
| ❌ 删除 | **ADC 遥控手套** `teleop.launch.py`（`adc_hand_controller`） | 随舞肌手一起移除，含 `hand_port/hand_mode/adc_start_delay` 等参数 |
| ✅ 新增 | **因时手** `inspire_hand`（`Hand_control_node`） | 来自 `/home/guoen/projects/inspire_hand_485_ros2`，以 `Node` 直接启动 |
| ✅ 新增 | **天机双臂 VR 遥操机械臂** `tianji_robot_description`（`teleop_real.launch.py`） | 整个 launch 文件被 `IncludeLaunchDescription` 引入 |
| 🔷 保留不变 | RoboSense 激光雷达 `rslidar_sdk` | — |
| 🔷 保留不变 | RealSense 腕部相机 `realsense2_camera` | — |
| 🔷 保留不变 | Orbbec 头部相机 `orbbec_camera` | — |

---

## 二、因时手（Inspire Hand 485）细节

- 包路径：`/home/guoen/projects/inspire_hand_485_ros2`，含 3 个包：`serial`、`service_interfaces`、`inspire_hand`。
- 启动的可执行文件：`inspire_hand` 包的 **`Hand_control_node`**，节点名 **`Hand_control`**。
- 该包**没有 launch 文件**，所以在统一脚本里用 `Node(package='inspire_hand', executable='Hand_control_node', ...)` 直接起。
- 它是一个**纯 service 服务端**（`Setangle`/`Setpos`/`Setspeed`/`Setforce`/`Getposact` …），不自带话题发布。
- ⚠️ **串口硬编码**：`Hand_control.cpp` 的 `main()` 里写死 `ros_ser.setPort("/dev/ttyUSB0")` @115200，**不接受 launch 参数**。
  - 舞肌手的 ADC 手套原本也占 `/dev/ttyUSB0`，删除后端口空出，因时手正好使用（用户已确认可占用）。
  - 如需换口：改源码后重新 `colcon build`（见下方编译命令）。

### 新增 / 相关 launch 参数

| 参数 | 默认 | 含义 |
|------|------|------|
| `enable_inspire_hand` | `true` | 是否启动因时手节点 |
| `inspire_hand_start_delay` | `0.0` | 启动延时（秒）；它最先启动以占用 `/dev/ttyUSB0` |

---

## 三、机械臂（天机双臂 VR 遥操）细节

- 引入的是 **整个** `tianji_robot_description/launch/teleop_real.launch.py`（按用户要求）。
- 该 launch 是单进程双通道：`arm_bridge` + IK + VR 手柄 + 可选 RViz，一次起右/左两条命令通道。
- 通过统一脚本透传的关键参数：

| 统一脚本参数 | 透传给 teleop_real | 默认 | 含义 |
|--------------|--------------------|------|------|
| `enable_arm` | —（整体开关） | `true` | 是否引入机械臂 launch |
| `enable_right` | `enable_right` | `true` | 右臂遥操链 |
| `enable_left` | `enable_left` | `false` | 左臂遥操链 |
| `arm_use_rviz` | `use_rviz` | `true` | 是否开 RViz |
| `arm_hw_speed_ratio` | `hw_speed_ratio` | `40` | 硬件速度比（首次双臂建议 `20`） |
| `arm_impedance_kd` | `impedance_kd` | `0.5` | 伺服阻尼（抖动时提到 `2.0`/`3.0`） |
| `arm_start_delay` | —（TimerAction） | `1.0` | 机械臂栈启动延时（秒） |

> teleop_real 内部还有大量默认参数（左臂标定常量、IK frame fix、NSP 锁等），本统一脚本不覆盖，
> 直接用 teleop_real 里的默认值。需要覆盖时可在其源码或用命令行 `:=` 传入。

### 三种运行模式

- 右臂单独（默认）：`enable_right:=true  enable_left:=false`
- 左臂单独：`enable_right:=false enable_left:=true`
- 双臂同时：`enable_right:=true  enable_left:=true`

---

## 四、编译情况（本次判断）

- **因时手 `inspire_hand_485_ros2`：已重新编译** ✅
  - 命令（顶层一次编 3 个包，产物落在该项目自己的 `build/install/log`）：
    ```bash
    source /opt/ros/jazzy/setup.bash
    cd /home/guoen/projects/inspire_hand_485_ros2
    colcon build --symlink-install
    ```
  - 结果：`serial`、`service_interfaces`、`inspire_hand` 三包全部成功（exit 0，仅 rclcpp
    `create_service` 的 deprecation 警告，无害）；生成 `install/inspire_hand/lib/inspire_hand/Hand_control_node`。
  - 注：`serial-foxy`、旧 `build/install/log` 都带 `COLCON_IGNORE`，不会与顶层 `serial` 冲突。

- **机械臂 `tianji_robot_description` 等：本次未重编** ⏭️（判断依据如下）
  - 该工作空间是 `--symlink-install`，install 里的 `teleop_real.launch.py` 是指向源码的符号链接，
    已是最新版（含 2026-08-11 左臂 `left_ik_frame_fix_deg=90`、`impedance` 可调等修复）。
  - 依赖的 `arm_bridge` / `tianji_ik_teleop` 二进制此前已编译并验证（见记忆 `vr-teleop-left-arm`）。
  - 故本次只需 `source` 即可，无需重编。若之后改了 `arm_bridge`/SDK，再按记忆里的硬约束顺序重编。

---

## 五、如何运行

**先 source 所有相关工作空间**（缺哪个，对应设备会被 try/except 跳过并打印 WARNING）：

```bash
source /opt/ros/jazzy/setup.bash
source /home/guoen/projects/inspire_hand_485_ros2/install/setup.bash   # 因时手
source /home/guoen/ros2_ws_src/install/setup.bash                      # 天机机械臂
source /home/guoen/projects/airy_ws/install/setup.bash                  # 激光雷达 rslidar_sdk
source /home/guoen/projects/realsense_ws/install/local_setup.bash      # RealSense（.bashrc 已含）
source /home/guoen/projects/Orbbec_ws/install/setup.bash               # Orbbec
```

**再启动**：

```bash
# 全部设备（右臂 + 因时手 + 三传感器）
ros2 launch /home/guoen/projects/bringup_all_devices.launch.py

# 双臂 + 首次双臂降速
ros2 launch /home/guoen/projects/bringup_all_devices.launch.py enable_left:=true arm_hw_speed_ratio:=20

# 只调机械臂，不起相机/雷达/手
ros2 launch /home/guoen/projects/bringup_all_devices.launch.py \
    enable_inspire_hand:=false enable_realsense:=false enable_orbbec:=false enable_lidar:=false

# 机械臂抖动时提高阻尼
ros2 launch /home/guoen/projects/bringup_all_devices.launch.py arm_impedance_kd:=3.0
```

**只检查参数、不启动硬件**：

```bash
ros2 launch --show-args /home/guoen/projects/bringup_all_devices.launch.py
```

---

## 六、启动时序

| 时刻 | 设备 | 参数 |
|------|------|------|

| t = 0.0s | 因时手 `Hand_control`（占用 `/dev/ttyUSB0`） | `inspire_hand_start_delay` |
| t = 1.0s | 激光雷达 `rslidar_sdk` | `lidar_start_delay` |
| t = 1.0s | 天机双臂 VR 遥操 `teleop_real` | `arm_start_delay` |
| t = 3.5s | RealSense 腕部相机 | `realsense_start_delay` |
| t = 5.5s | Orbbec 头部相机 | `orbbec_start_delay` |

---

## 七、验证记录（2026-08-12）

- `colcon build`：3 包成功，exit 0。
- `ros2 pkg executables inspire_hand` → 列出 `Hand_control_node`、`Poor_node`。✅
- `ros2 pkg prefix tianji_robot_description` → 找到，且 `teleop_real.launch.py` 存在。✅
- `ros2 launch --show-args`（静态解析，不起硬件）→ exit 0，新参数全部正确展示。✅
- Python 语法检查（`ast.parse`）→ OK。✅
- ⏳ 未做：接真机通电实测（因时手实际抓握、机械臂遥操）。需在设备旁进行。

录制包：ros2 bag record -s mcap \
  -o sensor_dataset0 \
  /joint_states \
  /left/joint_states \
  /tf \
  /tf_static \
  /robot_description \
  /head_camera/color/image_raw \
  /head_camera/color/camera_info \
  /head_camera/color/metadata \
  /head_camera/depth/image_raw \
  /head_camera/depth/camera_info \
  /head_camera/depth/metadata \
  /wrist_camera/wrist_camera/color/image_raw \
  /wrist_camera/wrist_camera/color/camera_info \
  /wrist_camera/wrist_camera/color/metadata \
  /wrist_camera/wrist_camera/depth/image_rect_raw \
  /wrist_camera/wrist_camera/depth/camera_info \
  /wrist_camera/wrist_camera/depth/metadata \
  /wrist_camera/wrist_camera/extrinsics/depth_to_color \
  /arm_enabled \
  /arm_target_q \
  /left/arm_enabled \
  /left/arm_target_q \
  /ik_target_joints \
  /ik_target_joints_deg \
  /ik_joint_error_deg \
  /sdk/end_pose \
  /teleop/arm_end_pose \
  /teleop/end_pose \
  /vr_controller/left \
  /vr_controller/right \
  /LIDAR/POINTS \
  /inspire_hand/state


左右手回home点：ros2 topic pub --once /arm_target_q std_msgs/msg/Float64MultiArray "{data: [-1.606, -0.610, 1.309, -1.553, 0.977, -0.227, 0.017]}"
ros2 topic pub --once /left/arm_target_q std_msgs/msg/Float64MultiArray "{data: [1.606, -0.610, -1.309, -1.553, -0.977, -0.227, -0.017]}"

（1/3/5/7符号相反 2/4/6相同）

