# Inspire Hand R5.27 ROS2、RViz 与 Foxglove 集成记录

更新时间：2026-08-28

## 1. 目标

在统一启动文件 `/home/guoen/projects/bringup_all_devices.launch.py` 中启动
Inspire Hand R5.27，并提供：

- 六路灵巧手实际角度及标准 `sensor_msgs/msg/JointState`
- 基于厂家 URDF/TF 的关节三维坐标
- `visualization_msgs/msg/Marker` 的 `LINE_LIST` 骨骼线
- RViz 中的手部模型与骨骼
- Foxglove 中的手部模型与骨骼
- 终端关节数据输出

## 2. 模型来源

厂家右手模型压缩包：

`/home/guoen/projects/Inspired-hand/三代手程序/数模和URDF/Inspire_hand_R5.27  .zip`

压缩包包含 `inspire_hand_r.urdf` 和 13 个 STL。模型已解压到原目录，并复制、
适配和安装到 ROS2 包：

- URDF：`inspire_hand_485_ros2/inspire_hand/src/urdf/inspire_hand_r5_27.urdf`
- 网格：`inspire_hand_485_ros2/inspire_hand/src/meshes/r5_27/`
- URDF 内网格 URI 已从 `package://inspire_hand_r/...` 改成
  `package://inspire_hand/meshes/r5_27/...`

## 3. 最终数据链路

```text
Inspire Hand RS485
  -> Hand_control_node
  -> Getangleact（高频实际角度）
  -> Hand_state_node
  -> /inspire_hand/joint_states
  -> robot_state_publisher + R5.27 URDF
  -> /tf、/tf_static
  -> Hand_skeleton_viz_node
  -> /inspire_hand/joint_coordinates
  -> /inspire_hand/skeleton
```

模型描述单独发布到 `/inspire_hand/robot_description`，避免和机械臂使用的
`/robot_description` 冲突。

## 4. 话题

- `/inspire_hand/state`，`std_msgs/msg/String`
  - JSON 状态，包含 `angleact`、`posact`、电流、温度和错误码。
- `/inspire_hand/joint_states`，`sensor_msgs/msg/JointState`
  - R5.27 URDF 的 12 个关节角度。
- `/inspire_hand/joint_coordinates`，`geometry_msgs/msg/PoseArray`
  - 从 R5.27 TF 树获取的 13 个关节/连杆原点。
- `/inspire_hand/skeleton`，`visualization_msgs/msg/Marker`
  - `LINE_LIST` 类型骨骼线。
- `/inspire_hand/robot_description`，`std_msgs/msg/String`
  - 带可解析网格 URI 的 R5.27 URDF。

## 5. 六执行器映射

硬件反馈数组顺序：

```text
[小指, 无名指, 中指, 食指, 拇指弯曲, 拇指侧摆]
```

六路执行器扩展为 URDF 中的 12 个关节：

- 拇指：`R_thumb_MCP_joint1`、`R_thumb_MCP_joint2`、
  `R_thumb_PIP_joint`、`R_thumb_DIP_joint`
- 食指：`R_index_MCP_joint`、`R_index_DIP_joint`
- 中指：`R_middle_MCP_joint`、`R_middle_DIP_joint`
- 无名指：`R_ring_MCP_joint`、`R_ring_DIP_joint`
- 小指：`R_pinky_MCP_joint`、`R_pinky_DIP_joint`

## 6. 延迟和幅度问题的修正

### 6.1 早期 posact → angleact 切换

早期版本错误地使用 `Getposact` 计算关节角度。一次现场对比结果为：

```text
Getangleact = [835, 1000, 1000, 1000, 770, 265]
Getposact   = [447,   80,   59,   98, 467, 1450]
```

`posact` 是执行器位置反馈，不能直接作为 URDF 的 0–1000 实际角度。当时改用
`Getangleact`，可在主动下指令让手动时覆盖完整手指运动幅度。

### 6.2 2026-08-28 发现：angleact 不反映被动拨手指

现场测试：手保持上电空闲状态（`current=[0,0,0,0,0,0]`），手动把手指从伸直
拨到掌心，观察：

- `angleact` 几乎不变（如 `1000 → 994`，变化 0.6%）
- `posact` 明显变化（食指 `84 → 58`，中指 `59 → 87`）

结论：

- `angleact` = 电机指令/目标角度，手在保持某手势时它基本不动，**不反映被动位置**
- `posact` = 编码器实际位置，**能反映被动拨动**

因此被动示教/手动拨手指场景下，必须用 `posact` 做关节映射，不能用 `angleact`。
基于 `posact` 的标定映射正在补全握拳端数据后实现（见第 14 节）。

### 6.3 "手张开但模型握拳" 根因

手自然张开时 `angleact = [837, 1000, 1000, 1000, 771, 269]`，食指/中指/无名指/
小指都是 `1000`。原映射 `actuator_to_angle(value, max) = value/1000 * max` 把
`1000` 映射成满量程弯曲（MCP=1.7 rad、DIP=1.6 rad，合计 188°），所以模型显示
握拳。实际上 `angleact=1000` 对应的是"张开"手势指令，映射方向反了。

### 6.4 延迟根因与修正

`Hand_control.cpp` 每个服务回调里 `rclcpp::WallRate loop_rate(10.0)` + `sleep()`
强制每帧 sleep 100 ms。`Hand_state` 的 30 Hz 轮询被同步服务调用阻塞，实际发布
频率只有 ~10 Hz，造成可见延迟。

2026-08-28 已将全部 15 处 `loop_rate(10.0)`（100 ms）改为 `loop_rate(50.0)`
（20 ms），`Getangleact` 调用从 ~100 ms 降到 ~20 ms，30 Hz 轮询不再被卡死。
RS485 在 115200 baud 下回包传输仅 ~2 ms，20 ms 余量充足。

### 6.5 低频诊断优化

- `Getangleact` 默认 30 Hz 高频读取并立即发布 `JointState`
- `posact/current/temp/error` 降至 1 Hz，用于诊断和 JSON 状态
- 四类低频诊断按 250 ms 间隔轮询，不再在同一帧连续阻塞四次
- `robot_state_publisher` 更新频率为 50 Hz
- 骨骼坐标与 Marker 默认 30 Hz

## 7. TF 显示大小

TF 坐标轴只是调试显示，不影响模型和骨骼计算。

URDF 里 `world` link 通过 fixed joint 把 `R_hand_base_link` 放在
`xyz="0.5 0.5 0.5"`，手本身只有约 0.25 m，而 Foxglove/RViz 默认坐标轴缩放
常为 1.0（1 m 长的轴），坐标轴比手大几十倍，会占满整个画面。

### 7.1 RViz

专用 RViz 配置默认关闭 TF 显示；重新打开时：

- `Marker Scale` 默认设为 `0.025`
- `Show Names` 默认关闭
- Fixed Frame 设为 `R_hand_base_link`（不要用 `world`，避免在远处显示巨大 world 轴）

### 7.2 Foxglove

在 Foxglove Studio 的 3D 面板：

1. 点击面板右上角设置（齿轮图标）
2. 找到 `Transforms`（或 `TF`）显示项
3. 把 `Axis Scale` / `Scale` 从默认 `1.0`（或 `0.2`）改成 `0.01` 或 `0.02`
4. `Label Scale` / `Show Names` 关闭
5. 若完全不需要 TF，直接取消勾选 `Transforms` 显示项
6. Fixed Frame 选 `R_hand_base_link`，不要选 `world`

## 8. RViz 和 Foxglove

统一启动默认打开灵巧手专用 RViz：

```bash
enable_inspire_hand_rviz:=true
```

RViz 固定坐标系：

```text
R_hand_base_link
```

Foxglove 配置：

1. Fixed Frame 选择 `R_hand_base_link`
2. URDF/Robot Model 选择 `/inspire_hand/robot_description`
3. Marker 选择 `/inspire_hand/skeleton`
4. 如需关节点，添加 `/inspire_hand/joint_coordinates`

## 9. 终端查看数据

状态节点默认每 500 ms 输出一次六路实际角度：

```text
实际角度(0-1000): 小指=... 无名指=... 中指=... 食指=...
拇指弯曲=... 拇指侧摆=...
```

也可以使用：

```bash
ros2 topic echo /inspire_hand/joint_states
ros2 topic echo /inspire_hand/state
ros2 service call /Getangleact service_interfaces/srv/Getangleact \
  "{status: get_angleact, hand_id: 1}"
```

可通过启动参数关闭或调整日志：

```bash
inspire_hand_print_joint_data:=false
inspire_hand_joint_log_period_ms:=1000
```

## 10. 启动参数

- `enable_inspire_hand`
- `enable_inspire_hand_state`
- `enable_inspire_hand_rviz`
- `inspire_hand_frame_id`，默认 `R_hand_base_link`
- `inspire_hand_joint_rate`，默认 `30.0`
- `inspire_hand_skeleton_line_width`，默认 `0.004`
- `inspire_hand_print_joint_data`，默认 `true`
- `inspire_hand_joint_log_period_ms`，默认 `500`

## 11. 修改文件

- `/home/guoen/projects/bringup_all_devices.launch.py`
  - 增加状态节点参数、R5.27 `robot_state_publisher`、骨骼节点和专用 RViz。
- `inspire_hand_485_ros2/inspire_hand/src/src/Hand_state.cpp`
  - 增加 `Getangleact` 高频读取、12 关节映射、JointState 和终端日志。
  - 将低优先级诊断读取降至 1 Hz。
- `inspire_hand_485_ros2/inspire_hand/src/src/Hand_skeleton_viz.cpp`
  - 新增 TF 驱动的 PoseArray 和 LINE_LIST 发布节点。
- `inspire_hand_485_ros2/inspire_hand/src/urdf/inspire_hand_r5_27.urdf`
  - 新增并修改网格包 URI。
- `inspire_hand_485_ros2/inspire_hand/src/meshes/r5_27/`
  - 新增厂家 R5.27 STL 网格。
- `inspire_hand_485_ros2/inspire_hand/src/rviz/inspire_hand_r5_27.rviz`
  - 新增专用模型、骨骼和小尺寸 TF 配置。
- `inspire_hand_485_ros2/inspire_hand/src/CMakeLists.txt`
  - 增加可执行文件、依赖及 URDF/网格/RViz 安装规则。
- `inspire_hand_485_ros2/inspire_hand/src/package.xml`
  - 增加 geometry、visualization、TF、robot_state_publisher 和 RViz 依赖。
- `inspire_hand_485_ros2/inspire_hand/src/README.md`
  - 记录话题、坐标顺序和使用方法。

## 12. 编译与启动

```bash
cd /home/guoen/projects/inspire_hand_485_ros2
source /opt/ros/jazzy/setup.bash
source install/setup.bash
colcon build --packages-select inspire_hand
source install/setup.bash

ros2 launch /home/guoen/projects/bringup_all_devices.launch.py
```

必须停止旧启动进程并重新启动，运行中的旧进程不会自动加载新二进制文件。

## 13. 已完成验证

- `inspire_hand` ROS2 包编译通过
- R5.27 URDF 通过 `check_urdf`
- 13 个 STL 已安装到包共享目录
- `/inspire_hand/robot_description` 已确认发布
- R5.27 TF 到 PoseArray 和 `LINE_LIST` Marker 端到端发布通过

## 14. 2026-08-28 现场诊断与修正

### 14.1 现象

1. Foxglove 里 TF 坐标轴太大，占满整个画面
2. 拨动手指时 RViz 和 Foxglove 有延迟，且幅度很小（指尖已拨到掌心，模型只微微动一下）
3. 手是张开的，但模型显示握拳

### 14.2 诊断结论

- **TF 太大**：URDF 的 `world` link 把手放在 `0.5 0.5 0.5`，手只有 ~0.25 m，
  默认坐标轴缩放 1.0 远大于手。见第 7 节解决方法。
- **手张开但模型握拳**：手张开时 `angleact = [837, 1000, 1000, 1000, 771, 269]`，
  原映射把 `1000` 当成满量程弯曲，方向反了。
- **幅度小**：手动拨手指时 `angleact` 几乎不变（`1000 → 994`），`posact` 明显变化
  （食指 `84 → 58`，中指 `59 → 87`）。`angleact` 是电机指令/目标角度，不反映被动
  位置；`posact` 是编码器实际位置，能反映被动拨动。
- **延迟**：`Hand_control.cpp` 每个服务回调 `loop_rate(10.0)` + `sleep()` 强制
  100 ms，把 30 Hz 轮询卡死在 ~10 Hz。

### 14.3 已完成修改

`inspire_hand_485_ros2/inspire_hand/src/src/Hand_control.cpp`：

- 全部 15 处 `rclcpp::WallRate loop_rate(10.0)`（100 ms）改为
  `rclcpp::WallRate loop_rate(50.0)`（20 ms）
- 对应注释从"等待100ms接收数据"改为"等待20ms接收数据"
- `Getangleact` 等服务调用从 ~100 ms 降到 ~20 ms，30 Hz 轮询不再被阻塞
- `colcon build --packages-select inspire_hand` 编译通过

生效需停掉旧 `bringup_all_devices` 进程并重新启动。

### 14.4 标定数据（部分）

硬件反馈数组顺序：`[小指, 无名指, 中指, 食指, 拇指弯曲, 拇指侧摆]`

- 手自然张开（小指未完全张开、略弯）：
  `posact_open = [447, 81, 87, 98, 465, 1441]`
- 手指弯曲时方向观察：食指 curl 时 posact 减小（`98 → 58`），
  中指 curl 时 posact 增大（`87 → 87+`），各手指增减方向不同

### 14.5 待办

- 补全握拳端 `posact_closed` 数据：握拳保持不动，连续 `ros2 service call
  /Getposact ...` 3-5 次取稳定非零值（首次测得 `[0,0,0,0,0,0]` 判定为读取失败，
  因 `getposact_callback` 在 `recv_buffer[4] != 0x11` 时 response 保持默认 0）
- 拿到 `posact_closed` 后，改 `Hand_state.cpp` 的关节映射：
  - 从 `angleact` 切到 `posact`
  - 每根手指按 `[posact_open, posact_closed]` 线性映射到 URDF 关节限位，
    自动处理增减方向：`flexion = (posact_open - posact) / (posact_open - posact_closed) * joint_max`
  - 张开 → 模型张开，握拳 → 模型握拳
- `/inspire_hand/state` 话题字段同步调整

### 14.6 服务调用报错

新终端里 `ros2 service call /Getangleact service_interfaces/srv/Getangleact ...`
报 `The passed service type is invalid`，是未 source 工作区导致。需先：

```bash
source /opt/ros/jazzy/setup.bash
source /home/guoen/projects/inspire_hand_485_ros2/install/setup.bash
```
