# VMC → 解析解 IK 遥操作记录

更新：2026-10-12，本机 `/home/guoen`。主脚本 `/home/guoen/vmc_tracker/vmc_receiver.py`，求解器在同一文件里（`MarvinAnalyticIK`）。改代码后必须重启进程，没有热加载。

不再使用 `trac_ik_python` 和网格搜索。

追踪器 8 个：胸口、腰、左右大臂、左右小臂、左右手。手臂解算用胸口、大臂、小臂；腕用手；腰不参与。

## 本机改了什么

原先脚本只在 RViz 里跑，插补后的关节角发到 `/joint_states`。这台机器的真机不听这个话题。VR 遥操的下发通道是：

```text
/arm_target_q        右臂 7 个数，弧度
/left/arm_target_q   左臂 7 个数，弧度
        → arm_bridge → 天机 SDK（192.168.10.190）
```

`arm_bridge` 把右臂实测发到 `/joint_states`，左臂实测发到 `/left/joint_states`。所以真机模式下接收器不再写 `/joint_states`，否则会和实测抢话题。


| 文件                                                                              | 作用                                            |
| ------------------------------------------------------------------------------- | --------------------------------------------- |
| `/home/guoen/vmc_tracker/vmc_receiver.py`                                       | 接收 VMC、解析解、三次插补、500 Hz 下发、启停。`drive_real:=true` 时改发上面两个话题 |
| `/home/guoen/vmc_tracker/hold_arm_joints.py`                                    | `use_gui:=false` 时先把停靠姿态发到 `/joint_states`，双臂才有 TF。接收器或 `arm_bridge` 接手后退出 |
| `/home/guoen/vmc_tracker/teleop_vmc_real.launch.py`                             | 一次拉起 RViz、`arm_bridge`、接收器                    |
| `/home/guoen/vmc_tracker/run_vmc_real.sh`                                       | source ROS 和工作空间后执行上面的 launch，只起机械臂          |
| `/home/guoen/vmc_tracker/bringup_vmc_devices.launch.py`                         | 统一拉起 VMC 真机遥操、腕部 RealSense、头部 Orbbec、RoboSense 雷达。不含因时手 |
| `/home/guoen/vmc_tracker/run_vmc_devices.sh`                                    | source 各工作空间后执行上面的统一 launch                 |
| `/home/guoen/ros2_ws_src/src/tianji_robot_description/urdf/new_wheel_urdf.urdf` | 关节原点、轴向、限位。脚本不读 STL                           |


URDF 路径在 `vmc_receiver.py` 的 `URDF_PATH`，默认就是上面这个文件。换路径时设环境变量 `VMC_URDF`，不用改代码。

依赖：ROS 2 Jazzy，`numpy`、`scipy`、`python-osc`、`rclpy`。`python-osc` 不在 apt 里，本机已装到用户目录：

```bash
python3 -m pip install --user --break-system-packages python-osc
```



## 操作步骤



### 1. 动捕

官方 SlimeVR 里打开 VMC，输出到 `127.0.0.1:39539`。协议只认 `/VMC/Ext/Bone/Pos`。把胸口、左右大臂、左右小臂、左右手分配到对应骨骼。腰不参与。

GUI 里关掉 **Enforce Constraints**。官方版前臂约束会把屈肘钳在大约 40°，肘跟不满。

端口 39539 只能有一个进程绑定。不要开第二个 `vmc_receiver.py`。

### 2. 只看 RViz，不接通真机

另开一个终端先起模型。`use_gui:=false` 是必须的，否则 `joint_state_publisher_gui` 会抢 `/joint_states`。这条 launch 会再拉起 `hold_arm_joints.py`，把停靠姿态发到 `/joint_states`。没有这步的话，`robot_state_publisher` 不给活动关节出 TF，RViz 的 RobotModel 报错，肩肘腕全是 `No transform ... to base_link`，画面里只剩躯干。

```bash
source /opt/ros/jazzy/setup.bash
source /home/guoen/ros2_ws_src/install/setup.bash
ros2 launch tianji_robot_description rviz_display.launch.py use_gui:=false
```

已经开着的 RViz 不会自己补上这个节点。另开一个终端跑一次下面的命令，双臂会立刻出现在停靠姿态；下次重新 launch 就不用手动跑：

```bash
source /opt/ros/jazzy/setup.bash
python3 /home/guoen/vmc_tracker/hold_arm_joints.py
```

再开一个终端跑接收器。这个终端是键盘所在的地方：

```bash
source /opt/ros/jazzy/setup.bash
python3 /home/guoen/vmc_tracker/vmc_receiver.py
```

这条命令不带 `drive_real`，插补后的命令发到 `/joint_states`，RViz 跟着动。进程起来是 STOP，模型停在下面的停靠姿态，不跟动捕。

### 3. 接通真机

机器人网线在 `192.168.10.190`，本机要能 ping 通。急停在手边。不要和 VR 遥操的 `teleop_real.launch.py` 同时开：两边都会起 `arm_bridge`，SDK 共享内存 `/var/tmp/AAA_shm` 只能有一个进程。

```bash
/home/guoen/vmc_tracker/run_vmc_real.sh
```

脚本会 source `/opt/ros/jazzy` 和 `/home/guoen/ros2_ws_src/install`，然后启动：

1. `rviz_display.launch.py use_gui:=false`（实测关节画到 RViz）
2. `arm_bridge`（连上控制器后自动上使能，先保持当前关节角；硬件速度/加速度 40%，阻抗 kp 25、kd 0.5，与 VR 真机同一档。`ControlStep` 500 Hz，参数 `cmd_hz`，把插补后的关节角写入 EtherCAT）
3. `vmc_receiver.py --ros-args -p drive_real:=true`

真机模式下接收器做这几件事：

- 订阅 `/joint_states`（右）和 `/left/joint_states`（左）。
- 两条反馈都到了之后，把插补曲线对齐到当前关节角，日志出现「双臂都已对齐当前姿态」。在这之前不发 `/arm_target_q`，`start` 和 `home` 会被拒绝。这样不会一上来就追停靠姿态。
- 对齐之后才发命令。逆解 120 Hz 产出路点，三次 Hermite 插补后按 500 Hz 采样，再由 `arm_bridge` 以同样频率写入 EtherCAT。七个数的顺序是肩 pitch、肩 roll、肩 yaw、肘、腕 yaw、腕 roll、腕 pitch，单位弧度，与 `arm_bridge` 一致。
- 把 `/left/joint_states` 原样转发到 `/joint_states`。`robot_state_publisher` 只听 `/joint_states`，不转发的话 RViz 里左臂不动。
- `/slimevr/joint_states_raw` 仍是求解原值。真机不要订阅它。

`ros2 launch` 拉起的接收器拿不到键盘。启停用另一个已 source 过的终端发话题（见第 5 节）。若要对着终端按 `s` / 空格 / `h`，不要用上面的脚本起接收器，改为先只起 RViz 和 `arm_bridge`，再在自己的终端里跑：

```bash
source /opt/ros/jazzy/setup.bash
source /home/guoen/ros2_ws_src/install/setup.bash
python3 /home/guoen/vmc_tracker/vmc_receiver.py --ros-args -p drive_real:=true
```

这种拆开跑的方式，launch 文件里没有单独的开关。直接再开一次 `run_vmc_real.sh` 会多一个接收器抢 39539。要对键盘，就手动起 `arm_bridge` 节点和 `rviz_display.launch.py use_gui:=false`，接收器只留终端里那一个。

要连腕部相机、头部相机和雷达一起起，用下一节的 `run_vmc_devices.sh`，不要再同时开 `run_vmc_real.sh`。

### 4. 统一启动机械臂、两个相机和雷达

相机和雷达沿用原先 VR 统一脚本 `/home/guoen/projects/bringup_all_devices.launch.py` 的启动方式，机械臂换成当前的 VMC 真机遥操。不含因时灵巧手。

```bash
/home/guoen/vmc_tracker/run_vmc_devices.sh
```

各工作空间的 `setup.bash` 会把前缀链重置成「自己 + 编译时的 underlay」。脚本先 source `/opt/ros/jazzy`，后面只用 `local_setup.bash`，前缀才会叠在一起：

1. `/home/guoen/ros2_ws_src`（天机机械臂）
2. `/home/guoen/projects/airy_ws`（RoboSense，`rslidar_sdk`）
3. `/home/guoen/projects/realsense_ws`（腕部 RealSense）
4. `/home/guoen/projects/Orbbec_ws`（头部 Orbbec）

然后执行 `bringup_vmc_devices.launch.py`。机械臂是 include `teleop_vmc_real.launch.py`，所以仍是 RViz、`arm_bridge`、`vmc_receiver.py --ros-args -p drive_real:=true`。缺哪个包，对应设备打印 WARNING 后跳过，其余照常起。不要和 `run_vmc_real.sh` 或 VR 的 `teleop_real.launch.py` 同时开。


| 时刻    | 设备            | 说明                                                                 |
| ----- | ------------- | ------------------------------------------------------------------ |
| 0.0 s | VMC 遥操双臂      | `arm_start_delay`。默认开 RViz，速度/加速度 40%，阻抗 kp 25、kd 0.5，`cmd_hz` 500 |
| 1.0 s | RoboSense 雷达  | `lidar_start_delay`。`lidar_config` 为空时用包内默认 `config.yaml`          |
| 3.5 s | 腕部 RealSense  | 名字 `wrist_camera`，序列号 `348122075076`，开彩色和深度，关陀螺仪和加速度计               |
| 5.5 s | 头部 Orbbec     | 名字 `head_camera`，序列号默认空，开彩色和深度                                      |


只起其中一部分时关掉对应开关，参数原样传给 launch：

```bash
/home/guoen/vmc_tracker/run_vmc_devices.sh enable_lidar:=false
/home/guoen/vmc_tracker/run_vmc_devices.sh \
    enable_realsense:=false enable_orbbec:=false enable_lidar:=false
```

启停仍走 `/slimevr/teleop_cmd`，见下一节。对齐完成之前 `start` 和 `home` 会被拒绝，和只起机械臂时一样。

### 5. 启停

日志里出现对齐完成（真机）或进程已起来（只看 RViz）之后：

```bash
ros2 topic pub --once /slimevr/teleop_cmd std_msgs/msg/String "{data: start}"
ros2 topic pub --once /slimevr/teleop_cmd std_msgs/msg/String "{data: stop}"
ros2 topic pub --once /slimevr/teleop_cmd std_msgs/msg/String "{data: home}"
```


| 输入                                                 | 作用               |
| -------------------------------------------------- | ---------------- |
| `start`，或终端按 `s`，或 `/slimevr/teleop_enable` 为 true | 从当前曲线跟上动捕        |
| `stop`，或空格 / `x`，或 enable 为 false                  | 原地停止             |
| `home`，或终端按 `h`                                    | 沿插补曲线回到停靠姿态，到位后自动停止 |


状态在 `/slimevr/teleop_state`。动捕超过 0.4 s 没有新包，跟随自动停住（日志 `STALE`），来包后再继续。

### 6. 停靠姿态（home）

下垂停靠时小臂贴着躯干，容易撞到自己。home 改成 2026-10-01 真机读到的屈肘前伸，写在 `vmc_receiver.py` 顶部的 `Q_SAFE_RAD`。改完重启进程。

右臂（原样用读数，话题 `/arm_target_q`）：

```text
[-1.606, -0.611, 1.309, -1.553, 0.977, -0.227, 0.017]
```

约 −92°、−35°、75°、−89°、56°、−13°、1°。URDF 正解：肘 `[0.01, −0.47, −0.16]`，腕心 `[0.31, −0.44, −0.25]`，在身前、肩下方，肘在身体右侧外面。`|sin q2| ≈ 0.57`，不是肩奇异。

左臂没有原样用那组数。贴出来的左臂命令也发在 `/arm_target_q` 上，和右臂只差 J2 的 0.001 rad。这组数写进左臂时，左腕会到 `[0.31, 0.44, +0.27]`，抬过肩膀。左臂 home 用的是同一姿态的镜像，肩 pitch、肩 yaw、腕 yaw、腕 pitch 变号，J2 用 −0.610：

```text
[1.606, -0.610, -1.309, -1.553, -0.977, -0.227, -0.017]
```

正解：肘 `[0.01, 0.47, −0.16]`，腕心 `[0.31, 0.44, −0.25]`，与右臂对称。这和 VR 遥操里左臂锚定是同一套变号（`teleop_real.launch.py` 里的 `left_nsp_anchor_joints_deg`）。软件躯干盒子不挡这组姿态。

若要左臂改回贴出来的那一组，只改 `Q_SAFE_RAD["Left"]`，然后重启。全 0 的 T-pose 不能当 home：双臂向正侧方伸直时 q2 = 0，J1 与 J3 共线。`MarvinAnalyticIK.q_home` 是求解连续跟踪用的前伸起点，不是这个停靠姿态。

RViz 模式一启动就停在这组角上。真机模式启动后先对齐实测角，只有发 `home` 才会沿曲线走过去，不会第一帧跳过去。

### 7. 看是否在动

```bash
ros2 topic echo /slimevr/teleop_state --once
ros2 topic hz /arm_target_q
ros2 topic hz /left/arm_target_q
ros2 topic echo /joint_states --once          # 右臂实测，真机模式
ros2 topic echo /left/joint_states --once     # 左臂实测
```

接收器每 2 s 打一行。真机还没对齐时开头是 `WAIT`。对齐后是 `STOP` / `RUN` / `HOME` / `STALE` / `BLOCK`。后面是 `Left IK 100% ψ … q4 … err … mm spread N guard N`，以及 `ik mean/p95/max ms skip N cmd N Hz`。

- `IK %`：腕心误差 ≤ 3 cm 的比例。掉下来说明目标常在工作空间外。
- `err`：截断到限位后的腕心误差。
- `spread`：这一窗里前平举 / 上举被拧回正前方的帧数。
- `guard`：肘或腕被躯干盒子或中线推开的帧数。
- `block`：这一拍会进身体或两臂过近，命令停住。
- `ik` 的 p95 长期高于 8 ms（120 Hz 的周期），或 `skip` 一直增加，才是逆解周期没稳住。`cmd` 应接近 500 Hz。

RViz 里 `slimevr/ik_target_{Left,Right}` 是目标腕心，`slimevr/elbow_target_{Left,Right}` 是目标肘点。

启动第一、二行还会打印肩心、L1、L2、残差。本机 URDF 上应为：左肩心 `[0, 0.2394, 0.0125]`，右肩心 `[0, −0.237, 0.0125]`，L1 0.2851 / 0.2876 m，L2 0.3145 m，肩心残差约 0.01 mm，腕心残差约 0.08 mm。对不上就先看 URDF 是不是换了。

录包：

```bash
source /opt/ros/jazzy/setup.bash
ros2 bag record -o /home/guoen/vmc_tracker/slimevr_$(date +%H%M%S) \
  /joint_states \
  /left/joint_states \
  /arm_target_q \
  /LIDAR/POINTS \
  /left/arm_target_q \
  /slimevr/joint_states_raw \
  /slimevr/ik_target/Left \
  /slimevr/ik_target/Right \
  /slimevr/bone/Chest \
  /slimevr/bone/LeftUpperArm \
  /slimevr/bone/LeftLowerArm \
  /slimevr/bone/LeftHand \
  /slimevr/bone/RightUpperArm \
  /slimevr/bone/RightLowerArm \
  /wrist_camera/wrist_camera/color/image_raw \
  /slimevr/bone/RightHand \
  /head_camera/color/image_raw \
  /tf /tf_static
  
  
  ros2 bag record -o /home/guoen/vmc_tracker/slimevr_$(date +%H%M%S) \              、
  /joint_states \
/parameter_events \
/robot_description \
/rosout \
/slimevr/bone/Chest \
/slimevr/bone/LeftHand \
/slimevr/bone/LeftLowerArm \
/slimevr/bone/LeftUpperArm \
/slimevr/bone/RightHand \
/slimevr/bone/RightLowerArm \
/slimevr/bone/RightUpperArm \
/slimevr/ik_target/Left \
/slimevr/ik_target/Right \
/slimevr/joint_states_raw \
/slimevr/teleop_cmd \
/slimevr/teleop_enable \
/slimevr/teleop_state \
/tf \
/tf_static

```
/LIDAR/POINTS
/arm_enabled
/arm_target_q
/clicked_point
/diagnostics
/head_camera/color/camera_info
/head_camera/color/image_raw
/head_camera/color/image_raw/compressed
/head_camera/color/metadata
/head_camera/depth/camera_info
/head_camera/depth/image_raw
/head_camera/depth/image_raw/compressedDepth
/head_camera/depth/metadata
/head_camera/depth/points
/head_camera/depth_filters/status
/head_camera/device_status
/initialpose
/joint_states
/left/arm_enabled
/left/arm_target_q
/left/joint_states
/move_base_simple/goal
/parameter_events
/robot_description
/rosout
/rslidar_packets
/slimevr/bone/Chest
/slimevr/bone/LeftHand
/slimevr/bone/LeftLowerArm
/slimevr/bone/LeftUpperArm
/slimevr/bone/RightHand
/slimevr/bone/RightLowerArm
/slimevr/bone/RightUpperArm
/slimevr/ik_target/Left
/slimevr/ik_target/Right
/slimevr/joint_states_raw
/slimevr/teleop_cmd
/slimevr/teleop_enable
/slimevr/teleop_state
/tf
/tf_static
/wrist_camera/wrist_camera/color/camera_info
/wrist_camera/wrist_camera/color/image_raw
/wrist_camera/wrist_camera/color/image_raw/compressed
/wrist_camera/wrist_camera/color/image_raw/compressedDepth
/wrist_camera/wrist_camera/color/image_raw/theora
/wrist_camera/wrist_camera/color/image_raw/zstd
/wrist_camera/wrist_camera/color/metadata
/wrist_camera/wrist_camera/depth/camera_info
/wrist_camera/wrist_camera/depth/image_rect_raw
/wrist_camera/wrist_camera/depth/image_rect_raw/compressed
/wrist_camera/wrist_camera/depth/image_rect_raw/compressedDepth
/wrist_camera/wrist_camera/depth/image_rect_raw/theora
/wrist_camera/wrist_camera/depth/image_rect_raw/zstd
/wrist_camera/wrist_camera/depth/metadata


ros2 bag record -s mcap \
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
  /arm_target_q \
 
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

骨骼话题 10 Hz，逆解与 IK 目标 120 Hz，下发到总线的关节命令 500 Hz。

## 拷到另一台设备

拷贝改过的 `SlimeVR-Server-main`。接收器只认标准 VMC：`/VMC/Ext/Bone/Pos`，端口 `39539`。

必须拷贝：


| 文件                                                                              | 作用                             |
| ------------------------------------------------------------------------------- | ------------------------------ |
| `/home/guoen/vmc_tracker/vmc_receiver.py`                                       | 接收、解析解、三次插补、500 Hz 下发、启停。求解器在这个文件里 |
| `/home/guoen/vmc_tracker/hold_arm_joints.py`                                    | 只看 RViz 时先发停靠姿态，双臂才有 TF |
| `/home/guoen/vmc_tracker/teleop_vmc_real.launch.py`                             | 真机启动：RViz + `arm_bridge` + 接收器 |
| `/home/guoen/vmc_tracker/run_vmc_real.sh`                                       | source 之后调用上面的 launch          |
| `/home/guoen/ros2_ws_src/src/tianji_robot_description/urdf/new_wheel_urdf.urdf` | 关节原点、轴向、限位。脚本不读 STL            |


对方家目录不一样时，改 `URDF_PATH` 或设 `VMC_URDF`，并改 launch / 脚本里的绝对路径。

要在对方机器上看 RViz，再拷整个 `tianji_robot_description` 包（含 `meshes/`、`launch/`、`package.xml`）并 colcon 编译。真机还要有已经编好的 `arm_bridge`。只看 RViz、不接真机时，不需要 `arm_bridge`。

对方环境：ROS 2 Jazzy，`numpy`、`scipy`、`python-osc`。官方 SlimeVR 里打开 VMC，输出到 `127.0.0.1:39539`，并把胸口、左右大臂、左右小臂、左右手分配到对应骨骼。腰不参与。

官方版前臂约束会把屈肘钳在大约 40°。GUI 里关掉 **Enforce Constraints**，肘才能跟满。这是官方软件和我们改过的 `HumanSkeleton.kt` 之间的差别；不拷 Kotlin 源码的话，靠这个开关。

不要拷：`vmc_backpac/`、`vmc_receiver_tracik_backup.py`、录包、`SlimeVR-Server-main`。`~/.config/dev.slimevr.SlimeVR/vrconfig.yml` 里是这台机器的追踪器 ID，拷过去对不上另一台的设备。

## 速度和加速度

只改 `vmc_receiver.py` 顶部这两行，改完重启进程：

```python
JOINT_VEL_LIMIT = np.array([15.0, 15.0, 15.0, 15.0, 20.0, 20.0, 20.0])  # rad/s
JOINT_ACC_LIMIT = np.array([600.0, 600.0, 600.0, 600.0, 1000.0, 1000.0, 1000.0])  # rad/s²
```

七个数从左到右是 J1 pitch、J2 roll、J3 yaw、J4 elbow、J5 yaw、J6 roll、J7 pitch。左右臂共用。2026-10-01 相对最初一档（肩 / 肘 1.5 rad/s、腕 2.0 rad/s，加速度 6 / 10 rad/s²）提速 10 倍：肩和肘 15 rad/s，腕 20 rad/s。三次 Hermite 的峰值加速度随时间的平方变化，加速度按 100 倍放大（肩 / 肘 600 rad/s²，腕 1000 rad/s²），同一段曲线的时长才缩到 1/10。只把速度乘 10、加速度不动，动作大约只会快 3 倍。限位内侧余量是同一段下面的 `JOINT_POS_MARGIN`（0.03 rad）。

这两行不再是「每个周期朝目标挪一小步」的限速器。逆解 120 Hz 给出离散路点，三次 Hermite 把相邻路点连成速度连续的曲线，上面两个上限用来把这一段的时间拉长，直到峰值速度和加速度落在限制里。曲线再按 500 Hz 采样下发。没有单独的「限速器目标」：以前那个量是逆解想去的角度，真正下发的是被限速器追在后面的命令，60 Hz 一拍一个台阶，EtherCAT 在两拍之间一直停在同一个角度上。

频率写在 `vmc_receiver.py` 顶部，改完重启：

```python
IK_HZ = 120.0    # 动捕逆解。单次解析解要数毫秒，不要抬到 500
CMD_HZ = 500.0   # 曲线采样，并交给 /arm_target_q、/left/arm_target_q
```

`arm_bridge` 必须按同样的 500 Hz 调用 `ControlStep`，否则话题再快，总线上仍是 20 ms 一个点。launch 参数 `cmd_hz`（默认 500）。天机阻抗模式的心跳就是这个周期，SDK 按 2 ms 设计。关节状态 `/joint_states` 仍是 50 Hz，只给 RViz 看实测。

## 当前链路

```text
SlimeVR Full Reset
  → VMC OSC 127.0.0.1:39539  /VMC/Ext/Bone/Pos
  → R_ALIGN = zyx(180°, 270°, 90°)
  → 胸口坐标系中的大臂 / 小臂方向 u、f
  → Rx(−90°)，再 Rz(+45°)，右臂再把 Y 取反
  → 前平举 / 上举若朝中线偏，u、f 一起绕 Z 转回正前方（侧平举、下垂不动）
  → 目标肘点 E* = S + L1·u，目标腕心 W* = E* + L2·f（各自 One-Euro）
  → 肘、腕推出躯干盒子和中线
  → 人体肘投影到 ⟂SW 平面 → 臂角（肘方向）
  → 解析解：|SW| → q4；SW + 肘方向 → q1 q2 q3；手骨骼 → q5 q6 q7
  → 七个关节角再做轻 One-Euro（不做 ±π 回绕）
  → 只有启动之后才把路点接成三次 Hermite；停止时停在当前点
  → 500 Hz 采样这条曲线。/joint_states（RViz 命令）、/slimevr/joint_states_raw（求解原值，真机不要跟）
  → 真机：/arm_target_q、/left/arm_target_q → arm_bridge 按 500 Hz 写入 EtherCAT
  → robot_state_publisher → RViz
```

一一对应：人下垂 → 机械臂下垂（−Z），前伸 → 前伸（+X），侧平举 → 侧平举（左 +Y、右 −Y），屈肘 → 机械臂肘角相同，且弯曲平面跟人体肘（机械臂肘点就落在人体肘点上）。

前平举、上举若还朝中线偏，双手会叠在一起；侧平举和下垂看起来正常，是因为那一截偏航只出现在身体前方和头顶。`_spread_yaw` 只在这个范围里把朝向中线的水平偏航转回正前方，u 和 f 转同一个角，屈肘角度不变。侧平举（横向分量明显大于前后）不转。

`base_link`：X 前、Y 左、Z 上。末端是 `left_hand_Link` / `right_hand_Link`（L 大写）。左肩关节名含空格：`left _shoulder_pitch_joint`。

URDF 全 0 是双臂向两侧伸直（T-pose），不是向前。实测正解：左手 `[0, 0.93, 0.01]`（+Y），右手 `[0, −0.93, 0.01]`（−Y）。

## 机械臂构型（URDF 实测）

球肩 + 偏置肘 + 球腕（S-R-S）：


| 部位  | 关节                                  | 结论                                      |
| --- | ----------------------------------- | --------------------------------------- |
| 肩   | J1 pitch（±Y）、J2 roll（±Z）、J3 yaw（±Y） | 三轴交于肩心 S，残差 0.01 mm；零位 J1、J3 共线         |
| 肘   | J4（±Z）                              | 与 S-W 连线有 18 mm 垂直偏置；S、W 在同一个垂直于肘轴的平面内  |
| 腕   | J5 yaw（±Y）、J6 roll（±Z）、J7 pitch（X）  | 三轴交于腕心 W，残差 0.08 mm（URDF 里 0.15 mm 的偏移） |


肩心：左 `[0, 0.2394, 0.0125]`，右 `[0, −0.237, 0.0125]`。等效臂长（含偏置）：L1 = |SE| 左 0.2851 / 右 0.2876 m，L2 = |EW| 0.3145 m。可达 |SW| ∈ [0.217, 0.60] m，下限来自肘限位 −145°，上限留 0.05 rad 不完全伸直。

启动日志第一、二行打印这些值和三处残差；URDF 改了以后先看这里。

限位：J1、J3、J5 ±178°，J2 ±120°，J4 [−145°, 60°]，J6 ±60°，J7 ±90°。

## 位置为什么是 0

`/VMC/Ext/Bone/Pos` 里的 `x, y, z` 是 Unity 骨骼的局部平移。SlimeVR 这套骨架没有把臂长写进平移，胸口、大臂、小臂、手的位置一直是 0。这是正常输出，不是脱臼。

动作在四元数里。小臂四元数是相对大臂的局部旋转：肘伸直时它停在绑定姿态，整条臂抬起来只改变大臂四元数。所以只取人的方向，不取人的长度。

## 人体方向怎么算

胸口坐标系内：

- 左大臂方向 = 胸口相对旋转矩阵的第 0 列。
- 右大臂先把四元数的 x、z 取反，再取第 0 列的反方向。
- 小臂方向 = 大臂姿态 × 小臂局部旋转，取同一列、同一符号。右臂小臂局部旋转先把四元数的 x、z 取反，再乘上去（否则铰链留在未镜像坐标里，向内弯变向外）。
- 上述向量再做 `Rx(−90°)`：`(x, y, z) → (x, z, −y)`，然后 `Rz(+45°)`：`(x, y) → ((x−y)/√2, (x+y)/√2)`。右臂再把 Y 取反。

`Rx(−90°)` 把竖直轴旋回 −Z；`Rz(+45°)` 修正侧平举只到 45°、前伸向中线交叉 45° 的问题（2026-09-28 实机）。右臂若不取反，目标伸到身体对侧。

## 目标点和臂角

```text
E* = S + L1·u            目标肘点
W* = S + L1·u + L2·f     目标腕心
```

用的是机械臂自己的 L1、L2，所以机械臂三角形 S-E-W 与人体肩-肘-腕相似：大臂方向、肘弯曲角、弯曲平面都相同。E*、W* 各自 One-Euro（`min_cutoff = 1.5`，`beta = 0.03`）。

臂角：固定 S、W 后肘只能在以 SW 为轴的圆上。人体肘点投影到 ⟂SW 平面：

```text
n = (E* − S) − ((E* − S)·d̂)·d̂      d̂ = (W* − S)/|W* − S|
```

n 的方向就是期望肘方向。手臂越直 |n| 越小（|n| = L1·sin∠(u, SW)），方向被噪声主导，所以在臂角上混合：`ψ_new = ψ_prev + g·(ψ_human − ψ_prev)`。|n| ≤ 1.5 cm（约屈肘 6°）时 g = 0，完全保持上一帧；≥ 5 cm（约屈肘 20°）时 g = 1，完全跟人；中间 smoothstep。上一帧方向先平行移动到当前 ⟂SW 平面，SW 转动时臂角不丢。参数 `ELBOW_HOLD_LO_M` / `ELBOW_HOLD_HI_M`。

日志里的 ψ 只用于观察：0° 表示肘在 SW 正下方（参考平面含 −Z），手臂竖直时为 nan。求解不用这个数值，没有参考平面奇异。

## 解析解

`MarvinAnalyticIK.solve_arm`，注释里有逐步推导：

1. **q4：** 余弦定理 `θ = arccos((L1² + L2² − D²)/(2·L1·L2))`。偏置肘下 E 处有向角随 q4 线性变化，`q4 = wrap(±θ − φ0)`，φ0 ≈ −173°（零位也微弯 7°，就是 18 mm 偏置）。人肘只朝一边弯，固定取主分支（屈肘时 q4 为负）。
2. **肩部姿态：** 在 link3 坐标系里用机械臂自己的 S→W、S→E 建正交标架，在 base 里用目标 SW 和期望肘方向建同样的标架，`R_A = [x_b y_b z_b]·[x_l y_l z_l]ᵀ`。冗余在这一步被人体肘钉死。
3. **q1 q2 q3：** `G = R_A·R_A0ᵀ = Rot(a1,q1)·Rot(a2,q2)·Rot(a3,q3)`，投影 `P = [a2×a1, a2, a1]` 后是 ZYZ 欧拉分解。q2 正负两支是同一个物理姿态（q1、q3 差 180°）。
4. **肩奇异（q2 → 0）：** `|sin q2| < 0.15` 时 q1 按 `w = (|sin q2|/0.15)²` 逐渐冻住，再用 Paden-Kahan 子问题 2 精确求 q2、q3。腕心仍精确，只让臂角滞后。
5. **选解：** 候选先截断到限位，按物理代价比较：截断后腕心误差（1 mm = 1）、关节跳变、换支（q1 或 q3 一帧 > 90°，固定 10，约等于 1 cm 误差）、肘偏离人体肘（`20·(e + 10e²)`，e ≈ 大臂方向误差 rad）、侵入 ±178° 限位 0.25 rad 余量。翻到另一个肘方位的代价远高于在工作空间边界截断几毫米，所以不会翻肘。
6. **起点：** 连续性从“前伸、肘朝下、|q1| 最小”的那一支开始（`q_home`）。这一支在下垂、前伸、上举里 q1 离限位最远。

腕 `solve_wrist`：手是小臂的子骨骼，局部旋转走和手臂同一套对齐。SlimeVR 校准时的“手伸直”（手相对小臂为单位阵）当作人手零点。`Rd = B @ delta @ B.T @ Rot(c5, θ0)`，B 由 `ArmIK._wrist_basis()` 按肘铰链算出（三列依次是骨骼 X、Y、Z 在腕零位手连杆坐标里的方向）。θ0 是 `WRIST_TWIST_OFFSET_DEG`（左 −90°、右 +90°，与 home 的腕 yaw 相同）：B 只对齐转轴，θ0 补上人手与机械臂手连杆绕小臂的扭转差。2026-11-05 实机取 0 时机械臂腕总比人腕绕小臂差 90°。θ0 右乘在手一侧，弯腕在 base 里的方向不变；代价是掌屈 / 背伸改由 J6（±60°）承担，录包 140311 回放约 4–6% 的时间顶 J6 限位。某条臂转反了（差 180°）就把那条臂的 θ0 取反。腕三轴共点，所以 `Rot(c5,q5)·Rot(c6,q6)·Rot(c7,q7) = Rd`，与肩肘无关；投影后是 ZYX 分解。q6 限位 ±60°，另一支 π − q6 在限位外，所以解唯一，q6 = ±90° 的腕奇异也碰不到。

腕符号（2026-09-30 实机，沿用）：骨骼 X（沿臂）是腕 yaw，左右都是连杆 +Z。左腕 Y → 连杆 +Y（roll，内外），Z → 连杆 −X（pitch，上下）。右腕是镜像，这两列取反：Y → −Y，Z → +X。符号只改 `_WRIST_B`。

关节角最后再做一层轻 One-Euro（`min_cutoff = 3`，`beta = 0.4`）。不做 ±π 回绕：J1/J3/J5 限位 ±178°，穿过 180° 的“短路”实机走不了。这一层的输出是离散路点，不是下发值。相邻路点用三次 Hermite 连起来，时间拉长到峰值速度、加速度不超过 `JOINT_VEL_LIMIT` / `JOINT_ACC_LIMIT`。曲线按 500 Hz 采样：RViz 模式发到 `/joint_states`，真机模式发到 `/arm_target_q` 和 `/left/arm_target_q`。`/slimevr/joint_states_raw` 始终是求解原值，真机不要跟。

速度和加速度上限仍然在，只是不再有一个单独的「限速器目标」。以前每个 60 Hz 周期把命令朝逆解结果挪一小步，总线在两步之间一直保持同一个角度，阻抗环看到的是台阶。现在逆解结果只是路点，下发的是曲线上的点。

## 启停

操作命令和话题在上面「操作步骤」第 5 节。进程起来是 **STOP**，不跟动捕。RViz 模式的模型停在 `Q_SAFE_RAD`。真机模式先对齐实测角，发 `home` 才沿曲线走回 `Q_SAFE_RAD`。

`q_safe` 在 `ArmIK.__init__` 里从 `Q_SAFE_RAD` 读入。改停靠姿态只改文件顶部那一个字典，改完重启。不要改回全 0：那是双臂向正侧方伸直，q2 = 0，J1 与 J3 共线，就是肩奇异。`MarvinAnalyticIK.q_home` 是求解连续跟踪用的前伸起点，不是停靠姿态。

## 上真机前的软件保护

这些都在下发的命令上，不在 raw 话题上。RViz 模式里这条命令就是 `/joint_states`。本机真机模式（`drive_real`）把同一条插补曲线拆成 `/arm_target_q` 和 `/left/arm_target_q`，`/joint_states` 留给 `arm_bridge` 的实测角。真机不要订阅 `/slimevr/joint_states_raw`。

- **关节位置：** 命令夹在 URDF 硬限位内侧 0.03 rad，不顶机械止挡。
- **关节速度：** 肩、肘 15 rad/s，腕 20 rad/s（最初一档的 10 倍）。URDF 里 `velocity="0"` 是导出时空的，不能用。
- **关节加速度：** 肩、肘 600 rad/s²，腕 1000 rad/s²（按速度的平方放大，×100）。启动跟随和回停靠都从静止加速，没有阶跃。
- **躯干占位：** 胸口盒子 x∈[−0.08, 0.16]、y∈[−0.14, 0.14]、z∈[−0.20, 0.22]，加上 z<−0.20、半径 0.22 m 的底座圆柱。肘和腕目标先被推出去。
- **中线：** 左臂目标 y≥0.08，右臂 y≤−0.08。适度向内屈肘还在，手伸过中线会被挡住。
- **这一拍会穿进身体，或左右臂采样点近于 7 cm：** 命令停住（日志 `block`），不从中间扫过去。
- **看门狗：** 动捕中断就地停。

这不是网格碰撞。壳体很厚的部位、线缆、没建进盒子里的底座棱角，盒子盖不住。上真机还要另做：硬件急停；驱动器跟随误差超限断电。真机模式在对齐实测角之前不下发，所以不用先把臂摆到停靠姿态。发 `home` 时会从当前角沿曲线走过去。2026-10-01 已把软件速度提到最初一档的 10 倍（见上面 `JOINT_VEL_LIMIT` / `JOINT_ACC_LIMIT`）。`arm_bridge` 的硬件速度、加速度仍是 40%。

## 已知限制（硬件决定）

- **T-pose 奇异：** 手臂向正侧方伸直正好是零位，J1、J3 共线（万向节锁）。目标在侧方绕一小圈，J1/J2 壳体就要转一大圈；大臂和腕心仍连续、精确。2026-09-30 实测 40 s 右臂停在 T-pose 附近，q1、q3 各累计约 800°。上实机需要关节速度限制。
- **J1/J3 ±178°：** 持续绕侧方画圈会把 q1 推到限位，触发一次换支（同一姿态，q1、q3 各跳 180°）。上述 40 s 里 1 次。
- **J2 ±120°：** 手伸过胸口中线约 30° 以上超出工作空间，截断，不翻肘。
- **肘：** 肘限位 −145°，对应人屈肘约 138°；再屈 |SW| 被夹在下限。



## 验证（2026-09-30）


| 测试                        | 结果                                    |
| ------------------------- | ------------------------------------- |
| 6000 组随机位姿，正解 → 逆解 → 正解   | 位置 ≤ 0.22 mm（URDF 腕轴不共点），姿态 0.001°    |
| 下垂 / 前伸 / 侧举 / 屈肘 / 上举关键帧 | 每帧步长 ≤ 0.26 rad，腕心 ≤ 2 mm，肘落在人体肘上     |
| 实机 SlimeVR 直连             | IK 100%，腕心误差 0 mm，tick 平均 6 ms，无 skip |




## 日志和排查

每 2 s 一行，开头是状态：`STOP` / `RUN` / `HOME` / `STALE` / `BLOCK`。后面是 `Left IK 100% ψ 92° q4 -24° err 0 mm spread N guard N ... ik mean/p95/max ms skip N cmd N Hz`。`spread` 是这一窗里前平举 / 上举被拧回正前方的帧数，`guard` 是肘或腕被躯干盒子或中线推开的帧数，`block` 是命令因会进身体或两臂过近而停住的拍数。

- `IK %`：腕心误差 ≤ 3 cm 的比例；掉下来说明目标常在工作空间外（看 J2 / 肘限位）。
- `err`：截断到限位后的腕心误差。
- `ik` 的 p95 长期高于 8 ms（120 Hz 的周期），或 `skip` 一直增加，才是逆解周期没稳住。`cmd` 应接近 500 Hz。

额外 TF：`slimevr/ik_target_{Left,Right}` 是目标腕心，`slimevr/elbow_target_{Left,Right}` 是目标肘点，RViz 里直接对照机械臂肘看臂角。

RViz 模式由接收器按 500 Hz 把插补曲线发到 `/joint_states`。真机模式改发 `/arm_target_q` 与 `/left/arm_target_q`，`/joint_states` 是 `arm_bridge` 的实测（50 Hz）。`robot_state_publisher` 只在收到关节状态后才发活动关节的 TF。

RobotModel 红字 `No transform from [left_elbow_link] to [base_link]`（肩、肘、腕、手同样），画面只剩躯干：`/joint_states` 里还没有这 14 个活动关节。`use_gui:=false` 时 launch 会用 `hold_arm_joints.py` 先发停靠姿态。已经开着的 RViz 补跑该脚本即可，见「操作步骤」第 2 节。接收器或 `arm_bridge` 开始发关节角后，这个脚本会自己退出。

录包命令在「操作步骤」第 7 节。

RViz 报 `Failed to create an OpenGL context` / `BadValue`，同时 SlimeVR 姿势界面报「WebGL初始化失败」：两边都是 GLX 建上下文失败，不是 launch 脚本改了图形环境。2026-10-11 这次是驱动版本对不上。内核里仍加载着 NVIDIA 595.84（机器已连续开机），用户态库已在 2026-10-10 升到 595.99.02，`nvidia-smi` 为 `Driver/library version mismatch`。重启后新内核模块才会加载，RViz 和 SlimeVR 的 3D 界面一起恢复。
