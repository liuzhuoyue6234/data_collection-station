# VMC 遥操作系统接口文档

更新：2026-10-19。按本机源码整理，每条接口都标明出处。标「已实现」的是代码里现有的行为；标「未实现」的是缺口，后面给了建议格式，但代码里还没有。

涉及的源码：

| 模块 | 路径 |
| --- | --- |
| 动捕接收、逆解、插补、启停 | `/home/guoen/vmc_tracker/vmc_receiver.py` |
| 停靠姿态占位发布 | `/home/guoen/vmc_tracker/hold_arm_joints.py` |
| 启动 | `teleop_vmc_real.launch.py`、`bringup_vmc_devices.launch.py`、`run_vmc_real.sh`、`run_vmc_devices.sh` |
| 录包 | `/home/guoen/vmc_tracker/record_bag.sh` |
| SlimeVR Server（改过） | `/home/guoen/vmc_tracker/SlimeVR-Server-main`（`osc/VMCHandler.kt`、`skeleton/HumanSkeleton.kt`） |
| 天机机械臂 ROS 桥 | `/home/guoen/ros2_ws_src/src/arm/src/arm_bridge.cpp` |
| 天机 SDK 封装 | `/home/guoen/sdk/tianjibi_sdk/tianji_sdk/`（`include/tianji_sdk/*.h`、`src/*.cpp`、`third_party/contrlSDK/MarvinSDK.h`） |
| 因时灵巧手 | `/home/guoen/projects/inspire_hand_485_ros2/`（`inspire_hand/src/src/Hand_*.cpp`、`service_interfaces/srv/*.srv`） |
| 机器人模型 | `/home/guoen/ros2_ws_src/src/tianji_robot_description/urdf/new_wheel_urdf.urdf` |

---

## 0. 总览

### 0.1 数据链路

```text
8 × IMU 追踪器（ICM45686）
  ─2.4 GHz→ SlimeNRF 接收器（USB HID 1209:7690）
  → SlimeVR Server（标定、骨架、滤波）
  ─OSC/UDP 127.0.0.1:39539  /VMC/Ext/Bone/Pos，最高约 250 Hz→
vmc_receiver.py（ROS 2 节点 slimevr_joint_publisher）
  逆解 120 Hz → 三次 Hermite → 500 Hz 采样
  ─ROS 2 /arm_target_q（右）、/left/arm_target_q（左），Float64MultiArray[7]，rad→
arm_bridge（ROS 2 节点 arm_bridge_node）
  ControlStep 500 Hz：OnClearSet → OnSetJointCmdPos → OnSetJointKD → OnSetSend
  ─以太网 UDP，本机 :4730 收 / 控制器 :4729 收，控制器 192.168.10.190→
天机双臂控制器（关节阻抗模式）
  ←状态 DCSS 帧，SDK 线程 200 Hz 拉取 → /joint_states、/left/joint_states 50 Hz

因时灵巧手 RS485 /dev/ttyUSB0 115200 ←→ Hand_control（ROS 2 服务）←→ Hand_state（30 Hz 话题）
腕部 RealSense、头部 Orbbec（USB）、RoboSense Airy 雷达（以太网）→ 各自驱动的 ROS 2 话题
```

### 0.2 进程和节点

| 进程 / 节点 | 包 / 可执行 | 由谁启动 | 独占资源 |
| --- | --- | --- | --- |
| SlimeVR Server | `./gradlew :server:desktop:run` 或官方安装版 | 手动 | HID 接收器、WebSocket 21110、UDP 6969 |
| `slimevr_joint_publisher` | `python3 vmc_receiver.py` | launch 或手动 | UDP 39539（只能一个进程） |
| `arm_bridge_node` | `arm_bridge/arm_bridge` | `teleop_vmc_real.launch.py`（`respawn`，2 s） | SDK 共享内存 `/var/tmp/AAA_shm`、UDP 4730 |
| `hold_arm_joints` | `python3 hold_arm_joints.py` | `rviz_display.launch.py use_gui:=false` | 无；别人发 `/joint_states` 后自己退出 |
| `robot_state_publisher` + RViz | `tianji_robot_description/rviz_display.launch.py` | launch | 无 |
| `Hand_control` | `inspire_hand/Hand_control_node` | `bringup_vmc_devices.launch.py` | `/dev/ttyUSB0` |
| `Hand_state` | `inspire_hand/Hand_state_node` | 同上 | 无 |
| `Hand_skeleton_viz`、`inspire_hand_robot_state_publisher`、`inspire_hand_rviz` | `inspire_hand` / `robot_state_publisher` / `rviz2` | 同上 | 无 |
| RealSense / Orbbec / `rslidar_sdk_node` | 各厂家驱动 | 同上 | 相机 USB、雷达 UDP |

`vmc_receiver.py`、`arm_bridge` 都只能各开一份。不要和 VR 遥操的 `teleop_real.launch.py` 同时开。

### 0.3 通用约定

| 项 | 约定 |
| --- | --- |
| ROS 版本 | ROS 2 Jazzy，默认 DDS，QoS 未特别说明时为 reliable、keep last 10 |
| 机器人基坐标 | `base_link`：X 前、Y 左、Z 上 |
| 关节角单位 | ROS 话题一律弧度；天机控制器底层是度（SDK 内部换算） |
| 臂编号 | 左臂 = SDK Arm A = `DCSS` 下标 0；右臂 = SDK Arm B = 下标 1 |
| 7 关节顺序（SDK 顺序） | 0 肩 pitch、1 肩 roll、2 肩 yaw、3 肘、4 腕 yaw、5 腕 roll、6 腕 pitch |
| URDF 关节名 | `{left,right}_{shoulder_pitch,shoulder_roll,shoulder_yaw,elbow,wrist_yaw,wrist_roll,wrist_pitch}_joint`。接收器比对名字前先去掉空格（旧版 URDF 左肩叫 `left _shoulder_pitch_joint`） |
| 末端连杆 | `left_hand_Link` / `right_hand_Link`（L 大写） |
| 时间戳 | ROS 话题 `header.stamp` 用节点时钟（墙钟）；接收器内部计时用 `time.monotonic()` |

URDF 关节限位：J1、J3、J5 ±178°，J2 ±120°，J4 [−145°, 60°]，J6 ±60°，J7 ±90°。真机实际能走到的范围更窄，见 2.4 节。

---

## 1. 动捕接口：SlimeVR 追踪数据接入与解析

### 1.1 硬件与佩戴

| 项 | 值 |
| --- | --- |
| 接收器 | Styria SlimeNRF Receiver R1，USB VID:PID `1209:7690`，走 `/dev/hidraw*`（`/dev/ttyACM0` 不用） |
| 追踪器 | 8 个，ICM45686，编号 0–7 |
| 参与解算的 7 个部位 | 胸 `body:chest`；左右大臂 `body:{left,right}_upper_arm`；左右小臂 `body:{left,right}_lower_arm`；左右手 `body:{left,right}_hand` |
| 不参与的 | 腰 / 髋（第 8 个），只用于 SlimeVR 自己的骨架 |
| 权限 | `/etc/udev/rules.d/70-slimevr-receiver.rules`，组 `plugdev`、`0660`，见 `SlimeVR-7DoF-遥操作.md` §11 |

部位分配存在 `~/.config/dev.slimevr.SlimeVR/vrconfig.yml` 的 `trackers.<MAC>/<n>.designation`。这个文件绑定的是本机追踪器 ID，不要拷到别的机器。

### 1.2 SlimeVR 标定与控制（已实现，SlimeVR 自带）

| 接口 | 地址 | 内容 |
| --- | --- | --- |
| GUI / SolarXR | `ws://127.0.0.1:21110` | SolarXR FlatBuffers 二进制协议（`solarxr-protocol/schema`），GUI 用 |
| JSON 动作 | 同上，发文本帧 | `{"type":"action","name":"full_calibrate"}` 全身重置；`"mounting_calibrate"` 佩戴方向；`"calibrate"` 只校 yaw。立即生效，没有倒计时 |
| 敲击触发 | `vrconfig.yml` 的 `tapDetection` | 例：胸敲 2 下 yaw、左大臂 3 下 full、右大臂 3 下 mounting |

顺序必须是：分配部位 → Full reset（I 姿，臂下垂）→ Mounting reset（滑雪姿）。GUI 里关掉 **Enforce Constraints**，否则官方版前臂约束把屈肘钳在约 40°。

```bash
printf '%s' '{"type":"action","name":"full_calibrate"}' | websocat -1 ws://127.0.0.1:21110
```

### 1.3 VMC 输出协议（SlimeVR → 接收器）

传输：OSC 1.0 over UDP，SlimeVR 发到 `127.0.0.1:39539`（`vrconfig.yml` 的 `vmc.address` / `vmc.portOut`；`vmc.portIn` 39540 是 SlimeVR 收 VMC 的端口，这里不用）。VMC 要在 GUI 里打开（本机 yml 里当前 `vmc.enabled: false`，开了才发）。

发送节奏：`VMCHandler.update()` 跟着 Server 1000 Hz 主循环，距上一包超过 3 ms 才发，所以最高约 250 Hz。每次发一个 OSC bundle：

| OSC 地址 | 参数 | 说明 |
| --- | --- | --- |
| `/VMC/Ext/T` | `float` | Server 启动后的秒数 |
| `/VMC/Ext/OK` | `int 1` | 骨架可用时才有 |
| `/VMC/Ext/Root/Pos` | `"root"`, 7 × float | 单位阵，接收器不用 |
| `/VMC/Ext/Bone/Pos` | `string 骨骼名, float px, py, pz, qx, qy, qz, qw` | 每根 Unity 人形骨骼一条。**接收器只用这一条** |
| `/VMC/Ext/Hmd/Pos`、`/Con/Pos`、`/Tra/Pos` | `string 名字`, 7 × float | 计算出的虚拟追踪器，接收器不用（`Tra/Pos` 的肘不含屈肘角） |

`/VMC/Ext/Bone/Pos` 字段：

| 下标 | 字段 | 类型 | 说明 |
| --- | --- | --- | --- |
| 0 | 骨骼名 | string | Unity HumanBodyBones 名字，例如 `Chest`、`LeftUpperArm` |
| 1–3 | px, py, pz | float32 | 相对父骨骼的局部平移，Unity 左手系，米。SlimeVR 发 `(x, y, −z)` |
| 4–7 | qx, qy, qz, qw | float32 | 相对父骨骼的局部旋转，Unity 左手系。SlimeVR 发 `(x, y, −z, −w)` |

位置在这套骨架里恒为 0（没写臂长），这是正常输出。动作全在四元数里。

改过的 `HumanSkeleton.kt` 对 VMC 内容的影响（详见 `SlimeVR-7DoF-遥操作.md` §3、§10）：前臂约束改为 `TWIST_SWING(180, 180)`（不限幅）；没有独立小臂 IMU 时，小臂相对大臂的旋转由手 IMU 投影到肘铰链得到，而不是抄上臂四元数；手骨骼 `setRotationRaw`，去掉了手柄握持偏置。用官方安装版时没有这些改动，只能靠关掉 Enforce Constraints。

### 1.4 接收端解析（已实现，`vmc_receiver.py`）

监听：`BlockingOSCUDPServer(("127.0.0.1", 39539))`，只映射 `/VMC/Ext/Bone/Pos`（`start_osc_server`、`bone_handler`）。接收 7 根骨骼：

```text
Chest, LeftUpperArm, LeftLowerArm, LeftHand, RightUpperArm, RightLowerArm, RightHand
```

其余骨骼名直接丢掉。每个样本先过 `MocapMonitor.ingest`，合格才写进最新值缓存：

| 检查 | 规则（常量） | 结果 |
| --- | --- | --- |
| 字段数 | 骨骼名后至少 7 个可转 float 的数 | 否则丢弃（`format`） |
| 有限值 | 无 NaN / Inf | 否则丢弃（`nan`） |
| 四元数模长 | \|‖q‖ − 1\| ≤ `MOCAP_QUAT_NORM_TOL` = 0.1，合格后归一化 | 否则丢弃（`quat`） |
| 位置模长 | ≤ `MOCAP_POS_MAX_M` = 3 m | 否则丢弃（`pos`） |
| 骨长 | 小臂 / 手骨骼的局部位置模长 ≥ 1 cm 时（发送端带位置），须在 [0.15, 0.50] m，且相对首次读数偏差 ≤ 20% | 否则丢弃（`len`）。SlimeVR 位置为 0，这项实际跳过 |
| 跳变 | 相对上一合格样本：转角 ≤ max(0.35 rad, 25 rad/s × dt)，位移 ≤ max(3 cm, 3 m/s × dt)，dt 最多按 50 ms 算 | 否则丢弃（`jump`）；新值自洽 0.2 s 后认作新基准（`reanchor`） |
| 掉线 | 单骨骼 0.25 s 没有合格样本 | 胸 / 大臂 / 小臂：该臂 STALE 原地保持（胸坏两臂都停）；手：只冻结腕三轴 |
| 恢复 | 掉线回来或重新认基准后，再稳 0.3 s | 期间仍按异常处理 |
| 整包看门狗 | 所有骨骼 0.4 s 没来包（`WATCHDOG_S`） | RUN 时原地停（日志 `STALE`） |

坐标换算（`_ingest_raw_bones`、`ArmIK`）：

```text
rot_aligned = R_ALIGN · R(qx, qy, qz, qw)          R_ALIGN = euler_zyx(180°, 270°, 90°)
右臂四元数先把 x、z 取反（镜像）
大臂姿态（胸系）  = Chest⁻¹ · UpperArm
小臂姿态（胸系）  = 大臂姿态 · (R_ALIGN⁻¹ · LowerArm)
手姿态（胸系）    = 小臂姿态 · (R_ALIGN⁻¹ · Hand)
方向向量 = 姿态第 0 列（右臂取反），再 Rx(−90°)、Rz(+90°)，右臂再把 Y 取反 → base_link
腕目标 = 手相对小臂的旋转，零点 = SlimeVR 校准时的“手伸直”（不是启动第一帧）
         人手在零点时机械臂腕 yaw = WRIST_TWIST_OFFSET_DEG（左 −90°、右 +90°，与 home 相同）
```

后面的侧平举前推、目标肘点 / 腕心、臂角、解析解见 `VMC_TRAC_IK.md`「当前链路」「解析解」。

### 1.5 动捕数据的 ROS 输出（已实现）

| 话题 | 类型 | 频率 | 内容 |
| --- | --- | --- | --- |
| `/slimevr/bone/{骨骼名}` | `geometry_msgs/PoseStamped` | 10 Hz（`DEBUG_BONE_HZ`，以 Chest 到达为节拍） | `frame_id = base_link`；orientation = `R_ALIGN · q_raw`（未做胸系、镜像处理）；position = `R_ALIGN · p_raw`（≈ 0） |
| TF `base_link → slimevr/{骨骼名}` | `tf2_msgs/TFMessage` | 同上 | 与上面同值 |

骨骼话题只是 10 Hz 抽样，离线重放逆解时会比真实输入稀。要完整输入得录 OSC 原始包（目前没有现成工具）。

### 1.6 手部追踪的范围（现状）

- 现在说的“手部追踪”是**手腕姿态**：`LeftHand` / `RightHand` 骨骼只用来解腕三轴 q5–q7。
- **没有手指追踪**。8 个追踪器里没有手指 IMU。SlimeVR 只有检测到手指追踪器时才发手指骨骼（`VMCHandler.kt` 里 `hasLeftFingerTracker` 的判断），接收器也不解析手指骨骼。
- 因时灵巧手**没有接到动捕上**，目前只能通过第 3 节的服务单独控制。要做手指遥操作，需要另加手指数据源（数据手套或带手指追踪器的 SlimeVR），再写一个从手指弯曲到 `Setangle` 的适配节点。

---

## 2. 机械臂接口：天机 7 轴双臂

### 2.1 连接参数

| 项 | 值 | 出处 |
| --- | --- | --- |
| 控制器 IP | `192.168.10.190`（有线网卡，本机 192.168.10.x） | `arm_bridge.cpp` 构造 `AlgoInterface("192.168.10.190", 200.0)` |
| 状态帧 | 控制器 → 本机 UDP **4730**（SDK 绑定本地端口） | `contrlSDK/Robot.cpp` |
| 指令帧 | 本机 → 控制器 UDP **4729** | 同上 |
| SDK 状态线程 | 200 Hz（构造参数 `loop_rate`）调用 `OnGetBuf` | `TianjiCustomInterface::GetStatesThread` |
| 指令周期 | `cmd_hz`，默认 500 Hz，限制在 [50, 1000] | `arm_bridge.cpp` |
| 共享内存 | `/var/tmp/AAA_shm`，同一时间只能一个进程用 | Init 失败时按提示 `sudo rm -f /var/tmp/AAA_shm` |
| 控制模式 | 开机自动 TORQUE（关节阻抗）并保持当前角 | `AlgoInterface::Init` |

Init 的安全检查：连续 50 帧（1 s）`m_OutFrameSerial` 不刷新，或关节角全 0，就不上使能；切 TORQUE 后 150 ms 内报错码，清错并回 IDLE。

### 2.2 `arm_bridge` 的 ROS 接口（已实现）

| 类别 | 名称 | 类型 | 方向 | 说明 |
| --- | --- | --- | --- | --- |
| 话题 | `/arm_target_q` | `std_msgs/Float64MultiArray` | 订阅 | 右臂目标关节角，见 2.3 |
| 话题 | `/left/arm_target_q` | 同上 | 订阅 | 左臂目标关节角 |
| 话题 | `/joint_states` | `sensor_msgs/JointState` | 发布 50 Hz | 右臂实测角，见 2.5 |
| 话题 | `/left/joint_states` | 同上 | 发布 50 Hz | 左臂实测角 |
| 话题 | `/arm_enabled` | `std_msgs/Bool` | 发布，QoS depth 1 + transient_local | 右臂软件使能标志，使能变化时发 |
| 话题 | `/left/arm_enabled` | 同上 | 同上 | 左臂 |
| 服务 | `/arm_enable` | `std_srvs/SetBool` | 服务端 | true：以当前角为平衡点切 TORQUE，并重新下发硬件限速；false：IDLE |
| 服务 | `/arm_disable` | `std_srvs/Trigger` | 服务端 | 右臂 IDLE（不断网） |
| 服务 | `/left/arm_enable`、`/left/arm_disable` | 同上 | 服务端 | 左臂 |

参数：

| 参数 | 类型 | 默认 | 说明 |
| --- | --- | --- | --- |
| `hw_speed_ratio` | int | 40 | 控制器关节速度百分比 1–100（`OnSetJointLmt_A/B`）。掉使能后失效，每次上使能重新下发 |
| `hw_acc_ratio` | int | 40 | 加速度百分比 1–100 |
| `impedance_kp` | double | 25.0 | 关节阻抗刚度，7 轴相同，左右共用 |
| `impedance_kd` | double | 0.5 | 关节阻抗阻尼。末端抖动先加这个（2.0 起） |
| `cmd_hz` | int | 500 | `ControlStep` 频率 |
| `publish_right` / `publish_left` | bool | true | 是否发对应臂的 `joint_states` |

```bash
ros2 service call /arm_enable std_srvs/srv/SetBool "{data: true}"
ros2 service call /left/arm_disable std_srvs/srv/Trigger
```

### 2.3 关节指令（`/arm_target_q`、`/left/arm_target_q`）

| 项 | 规定 |
| --- | --- |
| 消息 | `std_msgs/Float64MultiArray`，`layout` 不用，`data` 恰好 7 个 |
| 单位 | 弧度 |
| 顺序 | SDK 顺序：肩 pitch、肩 roll、肩 yaw、肘、腕 yaw、腕 roll、腕 pitch |
| 频率 | 发布方应按 500 Hz 连续发（接收器就是这样）。`arm_bridge` 每拍把**最新一条**写上总线，没有插补 |
| 长度不对 | 丢弃，1 s 一条 WARN |
| 臂未使能 | 仍写入目标，2 s 一条 WARN；不会自动上使能 |
| 超时 | **没有**。发布方停了，控制器保持最后一个目标（阻抗保持） |
| 双臂同步 | 两臂都使能时，`ApplyActionBoth` 把两臂指令放进同一个 SDK 事务，一个网络包发出 |

`arm_bridge` 每拍下发的完整内容（`ControlStep` → `ArmCtrlBoth`）：

```text
OnClearSet()
OnSetJointCmdPos_A(q_A[7] 度)   OnSetJointKD_A(kp[7], kd[7])
OnSetJointCmdPos_B(q_B[7] 度)   OnSetJointKD_B(kp[7], kd[7])
OnSetSend()
控制器：tau = K·(q_des − q) + D·(0 − q̇)，前馈扭矩没用
```

某条臂 `error_code ≠ 0` 时 SDK 拒绝给它下发（只在 stderr 打 `Arm X Error Code ... block sending cmd`），ROS 侧看不到，见 2.6。

```bash
# 例：右臂回到停靠姿态（只发一次，阻抗会直接冲过去，真机上不要这样用）
ros2 topic pub --once /arm_target_q std_msgs/msg/Float64MultiArray "{data: [0.0, -0.785, 0.0, 0.0, 1.571, 0.0, 0.0]}"
```

### 2.4 关节限位：SDK 里有一层更窄的截断

`TianjiCustomInterface::ArmCtrlA/B/Both` 里硬编码了一组限位，超出部分静默截断后再转成度发给控制器。实际运行的 `arm_bridge` 二进制（2026-10-01 编译）里能找到这组常量，按现有源码判断截断是生效的：

| 关节 | URDF | 接收器下发上限（URDF 内收 0.03 rad） | SDK 截断 | 真机实际上限 |
| --- | --- | --- | --- | --- |
| J1 肩 pitch | ±178° | ±176.3° | ±2.9 rad = ±166.2° | **±166.2°** |
| J2 肩 roll | ±120° | ±118.3° | ±1.8 rad = ±103.1° | **±103.1°** |
| J3 肩 yaw | ±178° | ±176.3° | ±166.2° | **±166.2°** |
| J4 肘 | [−145°, 60°] | [−143.3°, 58.3°] | ±2.0 rad = ±114.6° | **[−114.6°, 58.3°]** |
| J5 腕 yaw | ±178° | ±176.3° | ±166.2° | **±166.2°** |
| J6 腕 roll | ±60° | ±58.3° | ±114.6° | ±58.3° |
| J7 腕 pitch | ±90° | ±88.3° | ±166.2° | ±88.3° |

影响：逆解和防穿模按 URDF 限位算。肘屈到 q4 < −114.6°（人屈肘约 108° 以上）、J2 超过 ±103°、J1/J3/J5 超过 ±166° 时，真机停在截断值上，接收器不知道。`VMC_TRAC_IK.md` 里“±178° 接缝”的分析在真机上对应 ±166°。要统一，二选一：改 SDK 这组常量（要重编 `libtianji_sdk.a` 和 `arm_bridge`），或把接收器的限位收窄到这张表。上真机前建议实测确认：右臂发 J4 = −2.2 rad，看实测是否停在 −2.0。

### 2.5 状态上报

#### 2.5.1 已发布到 ROS 的（已实现）

`/joint_states`（右）、`/left/joint_states`（左），`sensor_msgs/JointState`，50 Hz：

| 字段 | 内容 |
| --- | --- |
| `header.stamp` | `arm_bridge` 节点时钟 |
| `header.frame_id` | 空 |
| `name` | 26 个：7 个臂关节 + 19 个手指关节（`{side}_hand_*_joint`，URDF 里的模型手指） |
| `position` | 7 个臂关节为实测角（rad），19 个手指关节恒为 0 |
| `velocity`、`effort` | **空** |

实测角来源：`DCSS.m_Out[i].m_FB_Joint_Pos`（度）换成弧度；内编全为 0 而外编非 0 的机型改用 `m_FB_Joint_PosE`。

#### 2.5.2 SDK 里有、但还没发布的（未实现）

天机 SDK 每帧 `OnGetBuf(DCSS*)` 都带下面这些量（`contrlSDK/FxRtCSDef.h`），每臂一份 `RT_OUT` 和一份 `StateCtr`：

| 字段 | 类型 | 含义 | 单位（按代码） | 封装层是否取出 |
| --- | --- | --- | --- | --- |
| `m_OutFrameSerial` | int32 | 输出帧序号，模 1000000 | — | 否（仅 Init 时检查） |
| `m_FB_Joint_Pos[7]` | float | 关节位置 | 度 | 是 → `position`（rad） |
| `m_FB_Joint_PosE[7]` | float | 关节位置（外编） | 度 | 是（内编为 0 时替代） |
| `m_FB_Joint_Vel[7]` | float | 关节速度 | 度/s | 是 → `velocity`（rad/s），未发布 |
| `m_FB_Joint_Cmd[7]` | float | 控制器收到的位置指令 | 度 | 否 |
| `m_FB_Joint_CToq[7]` | float | **关节电流** | 见天机手册，代码未换算 | **否** |
| `m_FB_Joint_SToq[7]` | float | 关节扭矩 | N·m | 是 → `torque`，未发布 |
| `m_FB_Joint_Them[7]` | float | **关节温度** | 见天机手册（应为 ℃） | **否** |
| `m_EST_Joint_Firc[7]` | float | 摩擦力估计 | — | 否 |
| `m_EST_Joint_Force[7]` | float | 关节外力扰动估计 | N·m | 是 → `force_est`，未发布 |
| `m_EST_Cart_FN[6]` | float | 末端扰动估计 | — | 否 |
| `m_TipDI` | char | 末端按钮按下 | — | 否 |
| `m_LowSpdFlag` | char | 低速 / 到位标志 | — | 否 |
| `m_TrajState` | char | 轨迹规划状态 | — | 否 |
| `m_State[i].m_CurState` | int32 | 当前状态，`ArmState` 枚举（2.6） | — | 是 → `current_mode`，未发布 |
| `m_State[i].m_ERRCode` | int32 | 错误码，0 正常 | — | 是 → `error_code`，未发布 |

伺服级错误码另有 `OnGetServoErr_A/B(long ErrCode[7])`，现在没调用。

结论：温度、电流**在 SDK 原始帧里有**，但 `TianjiCustomInterface::UpdateRobotState` 没把它们拷进 `TianjiArmState`；速度、扭矩、外力估计、模式、错误码拷进去了，但 `arm_bridge` 只发了位置。

#### 2.5.3 建议的状态话题（未实现）

只用标准消息，不新增消息包。每条臂两个话题：

| 话题 | 类型 | 频率 | 内容 |
| --- | --- | --- | --- |
| `/arm_state`、`/left/arm_state` | `sensor_msgs/JointState` | 200 Hz（跟 SDK 状态线程） | 只放 7 个臂关节；`position` rad、`velocity` rad/s、`effort` N·m（`m_FB_Joint_SToq`） |
| `/arm_diag`、`/left/arm_diag` | `diagnostic_msgs/DiagnosticArray` | 10 Hz | 一个 `DiagnosticStatus`，`hardware_id = "tianji_arm_A"/"tianji_arm_B"`，`level` 由错误码决定；`values`：`mode`、`error_code`、`frame_serial`、`low_speed`、`temp_j1..j7`、`current_j1..j7`、`servo_err_j1..j7` |

要改的地方：`tianji_defines.h` 的 `TianjiArmState` 加 `current[7]`、`temperature[7]`；`UpdateRobotState` 里拷 `m_FB_Joint_CToq`、`m_FB_Joint_Them`；`AlgoInterface` 加读状态的接口；`arm_bridge` 加发布。改完要重编 `libtianji_sdk.a` 和 `arm_bridge`。

### 2.6 模式与错误

`ArmState`（`m_CurState`）：

| 值 | 含义 |
| --- | --- |
| 0 | IDLE 下伺服 |
| 1 | POSITION 位置跟随 |
| 2 | PVT |
| 3 | TORQUE 扭矩 / 阻抗（遥操用这个） |
| 4 | RELEASE 协作释放 |
| 100 | ERROR，需要清错 |
| 101 / 102 / 103 / 104 / 109 | 正在切到 POSITION / PVT / TORQUE / RELEASE / IDLE；一直停在这个值说明切换失败 |

阻抗类型 `OnSetImpType`：1 关节阻抗（现用）、2 笛卡尔阻抗、3 力控。

错误处理现状：错误码非 0 时 SDK 不再下发该臂指令，但不清错、不通知 ROS。清错（`OnClearErr_A/B`）、软急停（`OnEMG_A/B/AB`）、伺服复位（`OnServoReset_A/B`）在 SDK 里都有，`arm_bridge` 没有对应的服务。硬件急停仍是唯一可靠的停机手段。

---

## 3. 因时灵巧手：适配接口与数据采集接口

### 3.1 物理层

| 项 | 值 |
| --- | --- |
| 型号 / 模型 | Inspire R5.27（URDF `inspire_hand/urdf/inspire_hand_r5_27.urdf`，右手） |
| 总线 | RS485，`/dev/ttyUSB0`，115200 8N1，读超时 1 s。串口在 `Hand_control.cpp` 里硬编码，没有参数 |
| 设备 ID | `hand_id`，默认 1 |
| 6 个执行器顺序 | 0 小指、1 无名指、2 中指、3 食指、4 拇指弯曲、5 拇指侧摆 |
| 角度量程 | 0–1000。弯曲类：1000 张开、0 握紧；拇指侧摆：0 靠近四指、1000 远离 |

### 3.2 控制服务（`Hand_control`，已实现）

全部是 ROS 2 服务，没有话题式控制接口。每个请求都要带对的 `status` 字符串，否则拒绝。

| 服务名 | 类型 | `status` | 请求字段 | 应答字段 | 寄存器 |
| --- | --- | --- | --- | --- | --- |
| `Setangle` | `service_interfaces/srv/Setangle` | `set_angle` | `hand_id`，`angle0..angle5`（0–1000） | `bool angle_accepted` | 0x05CE 写 12 B |
| `Setpos` | `Setpos` | `set_pos` | `pos0..pos5` | `bool pos_accepted` | 0x05C2 |
| `Setspeed` | `Setspeed` | `set_speed` | `speed0..speed5`（0–1000） | `bool speed_accepted` | 0x05F2 |
| `Setforce` | `Setforce` | `set_force` | `force0..force5`（0–1000） | `bool force_accepted` | 0x05DA |
| `Setgestureno` | `Setgestureno` | `set_gesture_no` | `int16 hand_id`，`int16 gesture_no` | `bool gesture_nograb` | 写 0x0910 编号，再写 0x0912 = 1 执行 |
| `Getangleact` | `Getangleact` | `get_angleact` | `hand_id` | `int32[6] curangleact` 实际角度 | 0x060A 读 12 B |
| `Getangleset` | `Getangleset` | `get_angleset` | 同上 | `int32[6] curangleset` 设定角度 | 0x05CE |
| `Getposact` | `Getposact` | `get_posact` | 同上 | `int32[6] curposact` 实际执行器位置 | 0x05FE |
| `Getposset` | `Getposset` | `get_posset` | 同上 | `int32[6] curposset` | 0x05C2 |
| `Getspeedset` | `Getspeedset` | `get_speedset` | 同上 | `int32[6] curspeedset` | 0x05F2 |
| `Getforceact` | `Getforceact` | `get_forceact` | 同上 | `int32[6] curforceact`（有符号 16 位扩展） | 0x062E |
| `Getforceset` | `Getforceset` | `get_forceset` | 同上 | `int32[6] curforceset` | 0x05DA |
| `Getcurrentact` | `Getcurrentact` | `get_currentact` | 同上 | `int32[6] curcurrent` 电流 | 0x063A |
| `Geterror` | `Geterror` | `get_error` | 同上 | `int32[6] error` 每指 1 字节故障位 | 0x0646 读 6 B |
| `Gettemp` | `Gettemp` | `get_temp` | 同上 | `int32[6] temp` 温度 | 0x0652 读 6 B |

除 `Setgestureno` 外，`hand_id` 是 `int32`，`status` 在 `hand_id` 前面。位置、力、电流、温度、故障位的物理单位和位定义按因时 RH56 系列手册（代码里只是原始值）。

```bash
ros2 service call /Setangle service_interfaces/srv/Setangle \
  "{status: set_angle, hand_id: 1, angle0: 1000, angle1: 1000, angle2: 1000, angle3: 1000, angle4: 1000, angle5: 1000}"
ros2 service call /Getangleact service_interfaces/srv/Getangleact "{status: get_angleact, hand_id: 1}"
```

### 3.3 RS485 帧格式（`Hand_control.cpp`）

```text
写：EB 90 | ID | LEN | 12 | ADDR_L ADDR_H | DATA ... | CHK
    LEN = 3 + 数据字节数（6 个 int16 小端时 LEN = 0x0F，整帧 20 B）
读：EB 90 | ID | 04  | 11 | ADDR_L ADDR_H | N        | CHK      N = 要读的字节数（0x0C 或 0x06）
CHK = (ID 起到 CHK 前一字节) 求和的低 8 位
应答：字节 4 = 0x11 表示读应答，数据从字节 7 开始（int16 小端，或 1 字节）
      写应答字节 7 = 0x01 表示成功
```

例：设定 6 指全张开，`EB 90 01 0F 12 CE 05 E8 03 E8 03 E8 03 E8 03 E8 03 E8 03 CHK`。

代码不校验应答帧头和校验和。每次请求发完固定等 20 ms（`WallRate(50)`）再读缓冲区。

### 3.4 状态与采集话题（`Hand_state`、`Hand_skeleton_viz`，已实现）

`Hand_state` 是 `Hand_control` 的服务客户端，轮询后发话题：

| 话题 | 类型 | 频率 | 内容 |
| --- | --- | --- | --- |
| `/inspire_hand/joint_states` | `sensor_msgs/JointState` | `publish_rate_hz` 30 Hz | 6 个执行器实际角度展开成 URDF 的 12 个关节（rad），`frame_id = R_hand_base_link` |
| `/inspire_hand/state` | `std_msgs/String`（JSON） | 约 1 Hz | `{"hand_id":1,"ok":true,"angleact":[6],"posact":[6],"current":[6],"temp":[6],"error":[6]}`，数组顺序同 3.1 |
| `/inspire_hand/joint_coordinates` | `geometry_msgs/PoseArray` | 10 Hz（launch 传 30） | 13 个关节中心，`R_hand_base_link` 系，顺序：基座；拇指近端基、近端、中节、远端；食指近、远；中指近、远；无名指近、远；小指近、远 |
| `/inspire_hand/skeleton` | `visualization_msgs/Marker` LINE_LIST | 同上 | 相邻关节连线，`ns = inspire_hand_r5_27_skeleton` |
| `/inspire_hand/robot_description` | `std_msgs/String` | latched | R5.27 URDF |
| TF | — | 50 Hz | `inspire_hand_robot_state_publisher` 按 `/inspire_hand/joint_states` 发 |

`/inspire_hand/state` 的诊断量是轮流读的：每 1/(4 × `diagnostics_rate_hz`) 秒读一项（位置 → 电流 → 温度 → 故障），四项读完发一次。`ok` 是这一轮角度和四项诊断是否都读到。

执行器到 URDF 关节的换算（`actuator_to_flexion` / `actuator_to_abduction`，`f = clamp((1000 − v)/1000, 0, 1)`）：

| URDF 关节 | 值（rad） |
| --- | --- |
| `R_thumb_MCP_joint1` | 0.2 + 1.1 × clamp(v5/1000, 0, 1)（侧摆） |
| `R_thumb_MCP_joint2` | 1.3 + 0.5 × f(v4) |
| `R_thumb_PIP_joint` | f(v4) |
| `R_thumb_DIP_joint` | 1.2 × f(v4) |
| `R_index_MCP_joint` / `R_index_DIP_joint` | 1.7 × f(v3) / 1.6 × f(v3) |
| `R_middle_*` | 1.7 × f(v2) / 1.6 × f(v2) |
| `R_ring_*` | 1.7 × f(v1) / 1.6 × f(v1) |
| `R_pinky_*` | 1.7 × f(v0) / 1.6 × f(v0) |

这是可视化用的近似联动，不是厂家标定。录数据时以 `/inspire_hand/state` 里的原始 `angleact` 为准。

`Hand_state` 参数：`hand_id`(1)、`publish_rate_hz`(30)、`diagnostics_rate_hz`(1)、`service_timeout_ms`(800)、`frame_id`(`R_hand_base_link`)、`print_joint_data`(true)、`joint_log_period_ms`(500)。

### 3.5 适配约束（按代码估算）

- `Hand_control` 的服务回调共用节点默认的互斥回调组，串口请求是一个一个排队执行的，每个至少 20 ms。
- `Hand_state` 30 Hz 读角度已经占掉约 600 ms/s，诊断再占约 80 ms/s。同时跑时，`Setangle` 实际能到的频率大约 10–15 Hz，而且读和写互相拖慢。
- 要做手指遥操作，建议加一个话题式适配节点：订阅 `/inspire_hand/target_angle`（`std_msgs/Int32MultiArray`，6 个 0–1000，顺序同 3.1），由它独占串口、读写交替，替代“服务 + 轮询”的结构。这个节点现在**没有**。

---

## 4. 通信协议接口汇总

| 链路 | 物理层 | 协议 | 端点 | 频率 | 方向 |
| --- | --- | --- | --- | --- | --- |
| 追踪器 → 接收器 | 2.4 GHz | SlimeNRF 私有 | — | IMU 原始速率 | 单向 |
| 接收器 → SlimeVR | USB | HID（hid4java，按序列号打开） | `/dev/hidraw*`，`1209:7690` | — | 双向 |
| GUI ↔ SlimeVR | 本机 | WebSocket，SolarXR FlatBuffers / JSON | `ws://127.0.0.1:21110` | 按需 | 双向 |
| SlimeVR → 接收器 | 本机 | OSC 1.0 / UDP（VMC 协议） | `127.0.0.1:39539` | ≤ 250 Hz | 单向 |
| 节点之间 | 本机 | ROS 2 DDS | 见第 2、3、7 节话题 | 见各表 | — |
| `arm_bridge` ↔ 天机控制器 | 千兆以太网 | MarvinSDK UDP（`DCSS` 结构体） | 本机 :4730 收，`192.168.10.190`:4729 收 | 指令 500 Hz，状态 200 Hz 拉取 | 双向 |
| `Hand_control` ↔ 灵巧手 | RS485 | 因时寄存器协议（3.3） | `/dev/ttyUSB0` 115200 | 请求-应答，每次 ≥ 20 ms | 双向 |
| RoboSense Airy | 以太网 | RoboSense UDP（`rslidar_sdk` 解包） | 见 `airy_ws/src/rslidar_sdk/config/config.yaml` | 雷达帧率 | 单向 |
| RealSense / Orbbec | USB 3 | 厂家 SDK | 序列号 `348122075076`、右腕 `348122070772` / 未指定 | 相机帧率 | 单向 |

时序（从人动到机械臂动）：

```text
IMU → SlimeVR 骨架 → VMC 包（≤ 250 Hz）
  → 接收器缓存最新值 → 逆解线程 120 Hz 取最新值（One-Euro → 解析解 → One-Euro）
  → 每拍接一段三次 Hermite（时长按关节速度 / 加速度上限拉长）
  → 下发线程 500 Hz 采样 → /arm_target_q
  → arm_bridge 500 Hz 写最新值 → 控制器阻抗环（硬件限速 hw_speed_ratio）
实测：命令相对人约 0.1 s；40% 档真机相对命令 0.3–1 s（硬件限速为主），见 VMC_TRAC_IK.md
```

MarvinSDK 事务规则：所有设定类 API 都要夹在 `OnClearSet()` 和 `OnSetSend()` 之间，一次 `OnSetSend()` 发一个包。模式切换（`OnSetTargetState`）要单独成一个事务。官方要求 API 之间至少间隔 1 ms，清错建议 200 ms。

---

## 5. SDK API

### 5.1 `vmc_receiver.py` 作为 Python 库（离线使用）

不启动 ROS 也能用里面的类。`analysis/` 下的脚本都是这样加载的：

```python
from pathlib import Path
SRC = Path("/home/guoen/vmc_tracker/vmc_receiver.py")
ns = {}
exec(compile(SRC.read_text().replace('if __name__ == "__main__":\n    main()\n', ""), str(SRC), "exec"), ns)
ArmIK, URDF_PATH = ns["ArmIK"], ns["URDF_PATH"]
arm = ArmIK("Left", URDF_PATH)
```

依赖 `numpy`、`scipy`；模块顶部会 import `rclpy`、`tf2_ros`、`pythonosc`，所以要先 source ROS。

| 类 / 函数 | 签名 | 用途 |
| --- | --- | --- |
| `UrdfChain` | `UrdfChain(urdf_path, base, tip)` | 纯 numpy 串联链。`.fk(q) → (T_tip, frames)`；`.link_frames(Q[N,n]) → {link: (N,4,4)}`；`.joint_names`、`.lower`、`.upper` |
| `MarvinAnalyticIK` | `MarvinAnalyticIK(urdf_path, tip_link)` | S-R-S 偏置肘闭式逆解。属性 `S`（肩心）、`L1`、`L2`、`D_min`、`D_max`、`q_home`、`q2_pref`、`lower`、`upper`、`joint_names` |
| | `.solve_arm(W_tgt[3], elbow_dir[3], q_prev[7]) → (q[4], W_used[3])` | 腕心 + 肘方向 → q1–q4 |
| | `.solve_wrist(Rd[3,3], q_prev[7]) → q[3]` | 腕零位手系下的相对旋转 → q5–q7 |
| | `.solve_pose(T_hand[4,4], elbow_dir[3], q_prev[7]) → q[7]` | 手连杆 6D 位姿 + 肘方向 → 7 关节 |
| | `.fk(q)`、`.elbow_point(q)`、`.wrist_center(q)`、`.hand_rot_wrist_zero(q_arm)` | 正解 |
| `ArmIK` | `ArmIK(side: "Left"/"Right", urdf_path)` | 一条臂的完整映射（骨骼 → 目标 → 解析解 → 滤波）。属性 `ik`、`q_safe`、`joint_names`、`sdk_perm` |
| | `.step(chest_rot, upper_rot, lower_rot, now, hand_rot=None) → (q_pub[7], q_raw[7], pose6[6], elbow[3])` | 输入是 `scipy Rotation`（已乘 `R_ALIGN`）；`q_pub` 滤波后、`q_raw` 原值，均为 URDF 链顺序；`pose6` = 腕心位置 + 零旋转向量；`elbow` = 目标肘点 |
| `JointCurve` | `JointCurve(q[7])` | 一段三次 Hermite。`.sample(now) → (q, v)`；`.commit(q0, v0, q1, v1, T, t0)`；`.reset(q, now)` |
| `_plan_segment` | `(q0, v0, q_tgt, v_tgt, t_min) → (q1, v1, T)` | 按 `JOINT_VEL_LIMIT` / `JOINT_ACC_LIMIT` 求段时长 |
| `OneEuroFilter` | `OneEuroFilter(min_cutoff, beta, dcutoff=1.0, wrap_mask=None, so3=False)` | `.apply(x, t) → x_f`；`.reset()` |
| `BodyCollision` | `BodyCollision(arms: {side: ArmIK}, urdf_path)` | 防穿模模型（约 0.9 s 建模） |
| | `.arm_violation(side, Q[N,7])`、`.pair_violation(QL, QR) → (N, K)` | 侵入量，> 0 即进了余量 |
| | `.check({side: Q[N,7]}, keys=None) → {side/"pair": bool[N]}` | 每行是否比第 0 行更深 |
| | `.limit(q0: dict, q1: dict) → {side: (q, hit, short)}` | 沿关节空间直线走到碰之前 |
| | `.clear(q0, q1, plans, horizon) → bool`、`.segment_ok(plans, horizon) → dict` | 直线 + 曲线快速判定 |
| `MocapMonitor` | `MocapMonitor()`（模块级单例 `MOCAP`） | `.ingest(name, args, now) → (x,y,z,qx,qy,qz,qw) 或 None`；`.bad_reason(name, now)` |
| `SpeedAlarm` | `SpeedAlarm(side, joint_names)` | `.update(now, rv, ra) → [(level, text, topic_data)]`；`.stop(now, why)` |

关节顺序：`ArmIK` / `MarvinAnalyticIK` 输出按 URDF 链顺序（`joint_names`），发给 `arm_bridge` 前用 `sdk_perm` 换成 SDK 顺序（节点里的 `_chain_to_sdk`）。

### 5.2 `vmc_receiver.py` 节点配置

| 配置 | 方式 | 默认 | 说明 |
| --- | --- | --- | --- |
| `drive_real` | ROS 参数 `-p drive_real:=true` | false | false：命令发 `/joint_states`（RViz）；true：发 `/arm_target_q`、`/left/arm_target_q`，订阅实测并对齐 |
| `collision_check` | ROS 参数 | true | 防穿模开关 |
| `VMC_URDF` | 环境变量 | 本机 URDF 路径 | 换机器时用 |
| 频率、限速、停靠姿态、滤波、报警阈值 | 文件顶部常量 | — | `IK_HZ`、`CMD_HZ`、`JOINT_VEL_LIMIT`、`JOINT_ACC_LIMIT`、`Q_SAFE_RAD`、`MOCAP_*`、`SPEED_ALARM_*`、`COLLISION_*` 等，改完重启 |

### 5.3 天机 C++ SDK（三层）

头文件 `/home/guoen/sdk/tianjibi_sdk/tianji_sdk/include/tianji_sdk/`，链接 `libtianji_sdk.a`、`libMarvinSDK.so`、`libKineSDK.so`，编译宏 `-DCMPL_LIN`（见 `arm/CMakeLists.txt`）。

**`AlgoInterface`（`algo_interface.h`，`arm_bridge` 用的这一层）**

| 方法 | 说明 |
| --- | --- |
| `AlgoInterface(ip, loop_rate)` | 构造，不连接 |
| `bool Init()` | 连接、等状态帧、以当前角为平衡点双臂上 TORQUE、设无工具负载 |
| `void ControlStep()` | 下发一拍；双臂都使能时合并成一个事务 |
| `void SetTargetQ(q[7])` / `SetTargetQ_A(q[7])` | 右 / 左臂目标（rad，SDK 顺序） |
| `std::vector<double> GetCurrentQ()` / `GetCurrentQ_A()` | 右 / 左臂实测角（rad） |
| `bool SetEnabled(bool)` / `SetEnabledA(bool)`；`IsEnabled()` / `IsEnabledA()` | 上 / 下使能 |
| `void SetSpeedLimit(vel%, acc%)` / `SetSpeedLimitA(...)` | 硬件限速 |
| `void SetImpedanceGains(kp, kd)`；`GetImpedanceKp()` / `GetImpedanceKd()` | 阻抗增益，左右共用，kp ≤ 0 / kd < 0 表示不改 |
| `bool SetToolLoad(kine[6], dyn[10])` | 右臂工具负载：`[x,y,z mm, rx,ry,rz deg]`、`[m kg, xg,yg,zg mm, Ixx..Iyz kg·m²]` |
| `void StartControlLoop()` / `void Stop()` | 阻塞主循环 / 下使能并断开 |

数据结构：`AlgoObservation{joint_positions, joint_velocities, joint_torques, eef_pos, eef_quat}`；`AlgoAction{control_mode, target_positions, target_torques, kp, kd}`（均为 7 维，rad / N·m）。

**`TianjiCustomInterface`（`tianji_custom_interface.hpp`）**：`Start()`、`Stop()`、`SetArmModeA/B()`、`ArmCtrlA/B/Both()`、`SetJointSpeedLimitA/B()`、`SetToolLoad_A/B()`；成员 `robot_data_`（`TianjiRobotState{arm_A, arm_B}`，每臂 `current_mode, error_code, position[7], velocity[7], torque[7], force_est[7]`）、`arm_cmd_A_` / `arm_cmd_B_`（`TianjiArmCmd{mode, q_des, tau_des, kp_des, kd_des, cart_kp, cart_kd}`）。2.4 节的限位截断在 `ArmCtrl*` 里。

**MarvinSDK C 接口（`third_party/contrlSDK/MarvinSDK.h`，厂家原生）**，按用途：

| 用途 | 函数 |
| --- | --- |
| 连接 | `OnLinkTo(ip1..ip4)`、`OnRelease()`、`OnGetSDKVersion()` |
| 状态 | `OnGetBuf(DCSS*)`、`OnGetServoErr_A/B(long[7])` |
| 急停 / 复位 | `OnEMG_A()`、`OnEMG_B()`、`OnEMG_AB()`、`OnServoReset_A/B(axis)`、`OnClearErr_A/B()` |
| 事务 | `OnClearSet()` … `OnSetSend()` / `OnSetSendWaitResponse(timeout)` |
| 模式 | `OnSetTargetState_A/B(0 IDLE/1 位置/2 PVT/3 扭矩/4 释放)`、`OnSetImpType_A/B(1 关节/2 笛卡尔/3 力)`、`OnSetDragSpace_A/B` |
| 指令 | `OnSetJointCmdPos_A/B(double[7] 度)`、`OnSetJointKD_A/B(K[7], D[7])`、`OnSetCartKD_A/B`、`OnSetForceCtrPara_A/B`、`OnSetForceCmd_A/B` |
| 限速 / 工具 | `OnSetJointLmt_A/B(vel%, acc%)`、`OnSetTool_A/B(kine[6], dyn[10])` |
| 轨迹 | `OnSendPVT_A/B(file, id)`、`OnSetPVT_A/B(id)`、`OnSetPlnJoint_A/B`、`OnSetPlnCart_A/B` |
| 控制器采集 | `OnStartGather(n, ids[35], rows)`、`OnStopGather()`、`OnSaveGatherData(path)`、`OnSaveGatherDataCSV(path)` |
| 参数 / 文件 | `OnGetIntPara`、`OnSetFloatPara`、`OnSavePara`、`OnSendFile`、`OnRecvFile`、`OnDownloadLog` |
| 末端通信 | `OnSetChDataA/B`、`OnGetChDataA/B`（CANFD / COM1 / COM2，可用于末端工具） |

---

## 6. 数据文件接口

### 6.1 录包（`record_bag.sh`，已实现）

| 项 | 值 |
| --- | --- |
| 命令 | `ros2 bag record --storage mcap --storage-preset-profile zstd_small -b 3000000000 -o /home/guoen/vmc_tracker/vmc_<YYYYmmdd_HHMMSS>` |
| 格式 | rosbag2，MCAP 存储，zstd 压缩，CDR 序列化 |
| 分卷 | 每 3 GB 一个文件 |
| 目录 | `vmc_<日期_时间>/`，内含 `metadata.yaml` 和 `*.mcap` |

录的话题：

| 话题 | 类型 | 频率 | 用途 |
| --- | --- | --- | --- |
| `/tf`、`/tf_static` | `tf2_msgs/TFMessage` | — | 机器人 TF、`slimevr/*` 调试帧 |
| `/robot_description` | `std_msgs/String` | latched | URDF |
| `/joint_states`、`/left/joint_states` | `sensor_msgs/JointState` | 50 Hz | 真机实测（右 / 左） |
| `/arm_target_q`、`/left/arm_target_q` | `std_msgs/Float64MultiArray` | 500 Hz | 下发命令（SDK 顺序，rad），没有时间戳，用录包接收时间 |
| `/arm_enabled`、`/left/arm_enabled` | `std_msgs/Bool` | 变化时 | 使能 |
| `/slimevr/teleop_cmd`、`/slimevr/teleop_enable`、`/slimevr/teleop_state` | `String` / `Bool` / `String` | 事件 | 启停事件 |
| `/slimevr/joint_states_raw` | `sensor_msgs/JointState` | 120 Hz | 逆解原值，14 个关节（URDF 链顺序） |
| `/slimevr/ik_target/Left`、`/Right` | `geometry_msgs/PoseStamped` | 120 Hz | 目标腕心（姿态恒为单位） |
| `/slimevr/bone/{7 根骨骼}` | `geometry_msgs/PoseStamped` | 10 Hz | 动捕输入（抽样） |

**录包缺口（未实现）：**

- 没有录 `/slimevr/mocap_alarm`、`/slimevr/speed_alarm`。
- 没有录灵巧手、相机、雷达。要做模仿学习数据采集，至少要补：`/inspire_hand/joint_states`、`/inspire_hand/state`，以及相机图像（话题名以 `ros2 topic list` 为准，见 7.5）。图像建议录 `compressed` 版，否则 3 GB 一卷很快写满。
- 机械臂速度、扭矩、温度、电流没有话题可录（2.5.2）。

建议的完整采集命令（在 `record_bag.sh` 的话题后追加）：

```bash
    /slimevr/mocap_alarm /slimevr/speed_alarm \
    /inspire_hand/joint_states /inspire_hand/state \
    /wrist_camera/wrist_camera/color/image_raw/compressed \
    /wrist_camera/wrist_camera/depth/image_rect_raw/compressedDepth \
    /right_wrist_camera/right_wrist_camera/color/image_raw/compressed \
    /right_wrist_camera/right_wrist_camera/depth/image_rect_raw/compressedDepth \
    /head_camera/color/image_raw/compressed \
    /head_camera/depth/image_raw/compressedDepth
```

录包时 `ros2 topic pub --once` 发启停命令要加 `-w 2`，否则可能被 `ros2 bag record` 先占到唯一订阅者，节点收不到。

### 6.2 读包（Python）

```python
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri="vmc_20261018_165214", storage_id="mcap"),
       rosbag2_py.ConverterOptions("cdr", "cdr"))
types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types()}
while r.has_next():
    topic, data, t_ns = r.read_next()          # t_ns：录包接收时间（ns）
    msg = deserialize_message(data, types[topic])
```

### 6.3 分析导出文件（`analysis/`）

| 文件 | 生成者 | 结构 |
| --- | --- | --- |
| `bag_165214.npz` | `bag_165214.py <bag> [out]` | 每个量一对数组：`<key>_t`（s，相对录包起点）和 `<key>`。`raw_{Left,Right}` (N,7) 逆解原值；`cmd_{Left,Right}` (N,7) 下发命令；`meas_{Left,Right}` (N,7) 实测；`W_*`/`E_*` (N,3) 目标腕心 / 肘点；`bone_<名>` (N,4) 四元数 |
| `bag_140311.npz` | `wrist_140311.py` | `b_<骨骼>_t`、`b_<骨骼>_q` (N,4)；`raw_t`、`raw_names` (14,)、`raw_q` (N,14) |
| `<bag>/metrics.json`、`series.json`、`*.png` | `analyze_vmc_bag.py <bag>` | `metrics.json`：`events`（启停、使能事件，`t`/`topic`/`data`）、`sides.{Left,Right}.freq.<流>`（`n`、`span_s`、`mean_hz`、`median_hz`、`max_gap_s`、`p95_gap_s`）等；`series.json`：`duration_s`、`sides` 时间序列；图：xyz、rpy、位置误差、关节速度 |

关节数组的列顺序：`raw_*` 是 URDF 链顺序，`cmd_*`、`meas_*` 是 SDK 顺序（两者对这套 URDF 一致，用 `joint_names` 核对）。

### 6.4 配置与模型文件

| 文件 | 格式 | 内容 |
| --- | --- | --- |
| `tianji_robot_description/urdf/new_wheel_urdf.urdf` | URDF | 关节原点、轴、限位；碰撞网格 STL（防穿模读它） |
| `tianji_sdk/*.MvKDCfg` | 天机运动学 / 动力学配置 | `ccs_m6_40` 等型号参数，`KineSDK` 用 |
| `tianji_sdk/config.yaml` | YAML | 关节零偏、方向（当前全 0 / 全 1；代码里方向是硬编码的，没有读这个文件） |
| `~/.config/dev.slimevr.SlimeVR/vrconfig.yml` | YAML | 追踪器部位、VMC 端口、重置模式、敲击 |
| `inspire_hand/urdf/inspire_hand_r5_27.urdf` | URDF | 灵巧手模型 |
| `airy_ws/src/rslidar_sdk/config/config.yaml` | YAML | 雷达型号 `RSAIRY`、话题、`frame_id` |

### 6.5 控制器侧采集（SDK 自带，未使用）

`OnStartGather(targetNum, targetID[35], recordNum)` → `OnStopGather()` → `OnSaveGatherDataCSV(path)` 由控制器按伺服周期记录指定变量，再存成 CSV。比 ROS 50 Hz 的 `/joint_states` 密得多，适合查跟踪误差和抖动。变量 ID 表见天机手册。

---

## 7. 其他接口

### 7.1 遥操作启停（`vmc_receiver.py`，已实现）

| 接口 | 类型 | 取值 | 作用 |
| --- | --- | --- | --- |
| `/slimevr/teleop_cmd` | `std_msgs/String` 订阅 | `start` / `run` / `s` / `1` | 进 RUN，跟随动捕 |
| | | `stop` / `hold` / `x` / `0` | 进 STOP，原地停 |
| | | `home` / `h` | 进 HOME，沿曲线回 `Q_SAFE_RAD`，到位自动 STOP |
| `/slimevr/teleop_enable` | `std_msgs/Bool` 订阅 | true / false | 同 start / stop |
| 终端按键 | stdin（只有 tty 时） | `s`、空格或 `x`、`h` | 同上；`ros2 launch` 拉起时拿不到键盘 |
| `/slimevr/teleop_state` | `std_msgs/String` 发布 | `stop` / `run` / `home` | 模式变化时发一次 |

状态机：

```text
WAIT（真机：两臂实测都到之前；拒绝 run / home）
  └→ STOP ⇄ RUN       RUN 时整包 0.4 s 没来 → 日志 STALE，原地保持，来包自动继续
       └→ HOME → 到位 → STOP
停止和回停靠都从当前曲线点、零速重新接，位置不跳
```

停靠姿态 `Q_SAFE_RAD`（SDK 顺序）：右 `(0, −45°, 0, 0, +90°, 0, 0)`，左 `(0, −45°, 0, 0, −90°, 0, 0)`。

### 7.2 报警（已实现）

只在状态变化时发：

| 话题 | 类型 | 内容格式 |
| --- | --- | --- |
| `/slimevr/mocap_alarm` | `std_msgs/String` | `"<Left|Right> STALE <骨骼> <原因>; ..."` / `"<side> OK"`；手：`"<side>Hand STALE <原因>"` / `"<side>Hand OK"` |
| `/slimevr/speed_alarm` | `std_msgs/String` | `"<side> OVER <关节名> <vel|acc> <需求比>"` / `"<side> OK peak <关节名> <需求比>"` |

需求比 = 不限速时这一段的峰值 / 上限（速度比 \|v\|/v_max，加速度比 sqrt(\|a\|/a_max)，取大）。> 1 持续 0.1 s 或单拍 ≥ 2 报警，≤ 1 持续 0.2 s 解除。

### 7.3 调试与可视化（已实现）

| 接口 | 类型 | 频率 | 内容 |
| --- | --- | --- | --- |
| `/slimevr/joint_states_raw` | `sensor_msgs/JointState` | 120 Hz | 逆解原值，未滤波、未限速、未防穿模。**真机不要订阅** |
| `/slimevr/ik_target/{Left,Right}` | `geometry_msgs/PoseStamped` | 120 Hz | 目标腕心（裁到可达域后），`base_link` |
| TF `slimevr/ik_target_{side}`、`slimevr/elbow_target_{side}` | — | 120 Hz | 目标腕心、目标肘点 |
| `/joint_states`（RViz 模式） | `sensor_msgs/JointState` | 500 Hz | 插补后的命令，`position` + `velocity`，14 个关节 |
| `/joint_states`（真机模式，接收器转发） | 同上 | 50 Hz | 把 `/left/joint_states` 原样再发到 `/joint_states`，让 `robot_state_publisher` 画出左臂 |
| 日志 | stdout | 每 2 s | `RUN Left IK 100% ψ … err … mm … touch … hold … mocap ok rej N over M … ik mean/p95/max ms skip N cmd N Hz`，字段说明见 `VMC_TRAC_IK.md`「日志和排查」 |

### 7.4 启动参数（`bringup_vmc_devices.launch.py` / `run_vmc_devices.sh`）

参数原样跟在脚本后面，例如 `run_vmc_devices.sh enable_lidar:=false hw_speed_ratio:=70`。

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `enable_arm`、`arm_start_delay` | true、0.0 | VMC 遥操双臂 |
| `use_rviz` | true | 机械臂 RViz |
| `hw_speed_ratio`、`hw_acc_ratio`、`impedance_kp`、`impedance_kd`、`cmd_hz` | 40、40、25.0、0.5、500 | 透传给 `arm_bridge` |
| `enable_inspire_hand`、`inspire_hand_start_delay` | true、0.0 | `Hand_control` |
| `enable_inspire_hand_state`、`inspire_hand_state_start_delay` | true、0.5 | `Hand_state`、骨骼、URDF |
| `inspire_hand_frame_id`、`inspire_hand_skeleton_line_width` | `R_hand_base_link`、0.004 | |
| `enable_inspire_hand_rviz` | true | 灵巧手单独的 RViz |
| `inspire_hand_mount_parent`、`inspire_hand_mount_x/y/z`、`inspire_hand_mount_roll/pitch/yaw` | `right_hand_Link`、0.076/0.2487/0.113、0/0/0 | 静态 TF 父坐标系 → `R_hand_base_link`，默认值是按 mesh 估的 |
| `inspire_hand_joint_rate`、`inspire_hand_print_joint_data`、`inspire_hand_joint_log_period_ms` | 30.0、true、500 | |
| `enable_realsense`、`realsense_name`、`realsense_serial`、`realsense_start_delay` | true、`wrist_camera`、`348122075076`、3.5 | 彩色 + 深度，关 IMU |
| `enable_right_wrist_realsense`、`right_wrist_realsense_name`、`right_wrist_realsense_serial`、`right_wrist_realsense_start_delay` | true、`right_wrist_camera`、`348122070772`、4.5 | 右腕 D435i，彩色 + 深度，关 IMU |
| `enable_foxglove`、`foxglove_port` | true、8765 | `foxglove_bridge`，mesh 白名单含大写 `.STL` |
| `urdf_server_host`、`urdf_server_port` | 127.0.0.1、8799 | `urdf_asset_server.py`，给 Foxglove 提供 `/arm.urdf`、`/hand.urdf` 和 mesh |
| `enable_orbbec`、`orbbec_name`、`orbbec_serial`、`orbbec_start_delay` | true、`head_camera`、空、5.5 | 彩色 + 深度（`gemini_330_series.launch.py`） |
| `enable_lidar`、`lidar_config`、`lidar_start_delay` | true、空（包内默认）、1.0 | |

`teleop_vmc_real.launch.py` / `run_vmc_real.sh` 只接受 `use_rviz`、`hw_speed_ratio`、`hw_acc_ratio`、`impedance_kp`、`impedance_kd`、`cmd_hz`。

### 7.5 相机与雷达话题

| 设备 | 话题 | 类型 | frame |
| --- | --- | --- | --- |
| RoboSense Airy | `/LIDAR/POINTS` | `sensor_msgs/PointCloud2` | `lidar_chin_link` |
| | `/rslidar_packets` | `rslidar_msg/RslidarPacket` | 同上 |
| | `/rslidar_imu_data` | `sensor_msgs/Imu` | 同上 |
| 腕部 RealSense | `/wrist_camera/wrist_camera/color/image_raw`、`.../depth/image_rect_raw`、`.../color/camera_info` 等 | `sensor_msgs/Image`、`CameraInfo` | `wrist_camera_*` |
| 右腕 RealSense | `/right_wrist_camera/right_wrist_camera/color/image_raw`、`.../depth/image_rect_raw`、`.../color/camera_info` 等 | 同上 | `right_wrist_camera_*` |
| 头部 Orbbec | `/head_camera/color/image_raw`、`/head_camera/depth/image_raw` 等 | 同上 | `head_camera_*` |

雷达话题来自 `config.yaml`；相机话题是按驱动默认命名规则推出来的（RealSense 是 `/<namespace>/<name>/...`），以实际 `ros2 topic list` 为准。相机、雷达和机械臂之间的外参（`base_link` → 相机 / 雷达）目前没有发布，做数据采集需要先标定再发 `/tf_static`。

### 7.6 统一设备输入接口（VR 链路在用，VMC 链路未用）

`tianji_teleop_interfaces` 包里有两个消息，VR 遥操用它把不同设备统一成一种输入：

```text
TeleopInputPose:   header, geometry_msgs/Pose pose, string device_type, string device_id,
                   uint8 tracking_state (0 未知 / 1 有效 / 2 受限 / 3 丢失), float32 confidence
TeleopInputStatus: header, device_type, device_id, bool connected, uint8 tracking_state,
                   float32 confidence, bool primary_active, bool secondary_active, string message
```

VMC 接收器没有发这两个消息。以后要让 VMC 和 VR 共用遥操核心，可以把 `ArmIK.step` 之前的目标（腕心 + 肘方向 + 手姿态）和 `MocapMonitor` 的状态转成这两个消息发出去。

### 7.7 坐标系

| 坐标系 | 定义 |
| --- | --- |
| `base_link` | 机器人基座，X 前、Y 左、Z 上；所有 `slimevr/*` 话题和 TF 都在这里 |
| 肩心 S | 左 `[0, 0.2394, 0.0125]`，右 `[0, −0.237, 0.0125]`（m，`base_link`） |
| URDF 零位 | 双臂向两侧伸直（T-pose），左手 `[0, 0.93, 0.01]` |
| VMC / Unity | 左手系，Y 上；局部旋转相对父骨骼。经 `R_ALIGN` 和镜像换到 `base_link`（1.4） |
| `R_hand_base_link` | 灵巧手基座（灵巧手自己的 TF 树，和机械臂 TF 树没有连起来） |

---

## 8. 已知缺口与风险

| 项 | 现状 | 影响 | 建议 |
| --- | --- | --- | --- |
| SDK 限位比 URDF 窄 | `ArmCtrl*` 截到 J2 ±103°、J4 ≥ −114.6°、J1/J3/J5 ±166° | 命令与真机不一致，接收器不知道 | 统一两边限位（2.4） |
| 温度 / 电流 / 速度未上报 | SDK 帧里有，ROS 没发 | 无法监控过热、过流，数据里没有速度、扭矩 | 按 2.5.3 加话题 |
| 错误码不可见 | 非 0 时 SDK 静默拒发 | 真机不动但 ROS 看不出原因 | 加诊断话题和清错服务 |
| `arm_bridge` 无指令超时 | 声明了 `timeout_sec_` 但没用 | 上游挂了，臂停在最后目标（阻抗保持） | 可接受；要更保守就加超时回 hold |
| SDK 源码与库不同步 | `src/*.cpp` 10-13 改过，`libtianji_sdk.a` 是 08-11 编的 | 读源码的结论不一定等于运行行为 | 重编前先确认改动内容 |
| 手指未接入动捕 | 没有手指数据源，没有适配节点 | 灵巧手只能手动控制 | 3.5 的话题式适配节点 + 手指数据源 |
| 灵巧手吞吐低 | 服务串行，每次 ≥ 20 ms | 实时控制 10–15 Hz | 同上 |
| 录包缺手、相机、报警 | `record_bag.sh` 只录臂和动捕 | 数据不全，不能直接用于模仿学习 | 6.1 的追加话题 |
| 相机 / 雷达无外参 | 没有 `base_link` → 传感器的 TF | 视觉数据无法和臂对齐 | 手眼标定后发 `/tf_static` |
| 骨骼话题只有 10 Hz | `/slimevr/bone/*` 抽样 | 离线重放输入比实时稀 | 需要时把 `DEBUG_BONE_HZ` 提到 120 |
