#  (灵心巧手 L6) - ROS 2 MuJoCo 仿真与无线遥操指南--Lotus 

![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-blue)
![MuJoCo](https://img.shields.io/badge/Simulation-MuJoCo-orange)
![Python](https://img.shields.io/badge/Python-3.12-brightgreen)
![Status](https://img.shields.io/badge/Status-Stable-success)

## 📖 项目概述

本项目为 **LinkerHand 灵心巧手 L6** 提供了基于 ROS 2 (Jazzy) 和 MuJoCo 物理引擎的完整数字孪生仿真环境。通过定制化的底层 UDP 非透传链路，实现了物理数据手套与仿真三维模型之间 **毫秒级超低延迟** 的端到端无线遥操（Teleoperation）。

---

## 🚀 快速启动 (启动仿真)

### 1. 环境准备
确保您的系统运行 Ubuntu 24.04 (对应 ROS 2 Jazzy)。首先安装 MuJoCo 与其他 Python 依赖：

```bash
cd ~/projects/linkerhand-sim/linker_hand_mujoco_ros2/
# Ubuntu 24.04 需添加 --break-system-packages 允许全局安装
pip install -r requirements.txt --break-system-packages
```

### 2. 编译工作空间
使用 `colcon` 构建仿真环境，并通过 `--packages-select` 参数指定只编译 ROS 2 版本的包（避免因缺少 ROS 1 工具链报错）：

```bash
cd ~/projects/linkerhand-sim/
colcon build --symlink-install --packages-select linker_hand_mujoco_ros2
```

### 3. 启动仿真环境
加载环境变量并启动 MuJoCo 仿真节点。默认会加载灵心巧手 L6 的三维 URDF 模型：

```bash
source ./install/setup.bash
ros2 launch linker_hand_mujoco_ros2 linker_hand_mujoco_ros2.launch.py
```
> **提示**：启动后将弹出 MuJoCo 的可视化窗口，模型此时处于初始位姿，等待接收 ROS 2 的 `JointState` 控制指令。

---

## 🎮 无线遥操 (Teleoperation)

本方案通过底层 STM32 与 ESP8266 模组，构建了稳定且极低延迟（~35ms）的 **UDP 非透传自定义二进制协议**，并由 `teleop_sim_l6.py` 脚本负责解析并映射给仿真引擎。

### 操作流程：
为了实现虚实同频双控，您一共需要三个终端来启动各个组件：

**终端 A（启动实体灵巧手驱动）：**
```bash
cd ~/projects/linker_hand_ros2_sdk/
source ./install/setup.bash
ros2 launch linker_hand_ros2_sdk linker_hand.launch.py
```

**终端 B（启动仿真环境）：**
```bash
cd ~/projects/linkerhand-sim/
source ./install/setup.bash
ros2 launch linker_hand_mujoco_ros2 linker_hand_mujoco_ros2.launch.py
```

**终端 C（运行遥操双控脚本）：**
保持实体手和仿真窗口均已开启，执行遥操脚本：
```bash
cd ~/projects/linker_hand_ros2_sdk/
python3 teleop_dual.py
```

1. **全局标定**：初次运行请根据终端提示输入 `C`，然后按照指引完成四个极限动作（伸直、握拳、指关节内收、外展）。程序会自动提取 20 路 ADC 的极值并保存在 `hand_calibration_dual.json` 中。
2. **双端映射**：标定完成后，手套的动作会被映射到 `0-255` 之间，并通过 `RELIABLE` 策略同时分发给真实机械手和仿真环境。

---

## 🎥 动作录制与回放 (Record & Replay)

针对具身智能数据采集或动作演示需求，我们专门提供了**支持虚实同频的录制与回放综合控制台**。

### 核心实现原理与录制数据

1. **底层录制的数据是什么？**
   录制的核心数据是**左右手的控制指令（关节状态）**。系统只会拦截并保存 `/cb_right_hand_control_cmd` 和 `/cb_left_hand_control_cmd` 这两个 LinkerHand 官方标准的控制话题。Bag 文件里保存的就是您在遥操过程中，双手每一个时刻发给机械手或仿真的具体角度运动轨迹。

2. **录制是如何实现的？（子进程守护）**
   当进入录制模式时，控制台不仅会开启 UDP 遥操链路，还会同时在后台通过 Python `subprocess` 拉起一个无阻塞的原生命令 `ros2 bag record -o [bag名] [控制话题]`。当您按下 `Ctrl+C` 退出时，脚本会安全地向后台录制进程发送结束信号，确保数据刷入 `.mcap` 硬盘文件。

3. **回放是如何实现的？（原生时间轴重建）**
   回放时，控制台直接调用原生的 `ros2 bag play`。底层的 ROS 2 工具会读取存下的数据时间戳，精确计算出当时录制的毫秒级间隔，通过线程休眠（Sleep）等机制进行节流。这就使得回放时发往控制话题的关节角度流速，与您当时真实动作的快慢一模一样，完美重现历史。

### 启动综合控制台
在终端中执行以下命令（可替代上述的 `teleop_dual.py`）：
```bash
cd ~/projects/linker_hand_ros2_sdk/
python3 teleop_record_replay.py
```
启动后会出现交互式菜单：

#### [1] 🔴 录制模式 (Record Mode)
- **行为**：自动启动底层 UDP 双控遥操链路（同时驱动物理手与仿真手），并在后台拉起 `ros2 bag record` 守护进程。
- **存储**：所有的关节控制动作会被完整收录进以当前时间戳命名的 ROS Bag 文件夹中（例如 `lotus_bag_20260903_143000`）。
- **退出**：在终端按下 `Ctrl+C` 停止遥操时，后台的录制进程会被安全地完成数据存盘并自动退出。

#### [2] ⏪ 回放模式 (Replay Mode)
- **行为**：无需佩戴数据手套，脚本会自动扫描并按时间倒序排列当前目录下的历史录制数据，供您一键选择回放。
- **目标隔离提示**：
  由于物理真机与仿真环境监听的是同一个官方标准 ROS Topic（如 `/cb_right_hand_control_cmd`），回放时数据会向全网广播。
  - **单端独立回放**：如果您只想看仿真回放，只需在其他终端按 `Ctrl+C` 关掉真机的驱动节点即可（反之亦然）。
  - **双端同步回放**：保持真机与仿真节点均开启，即可欣赏到虚实完美同步的历史动作重现。

---

## ⚙️ 控制原理与底层架构

### 1. 欠驱动腱绳传动设计 (Underactuated Mechanism)
灵心巧手 L6 之所以称为“L6”，是因为它采用 **6个独立驱动电机** 实现了拟人化动作。
在物理设计上，手指内部采用**腱绳传动（Tendon-driven）**设计：一根拉线贯穿根关节（MCP）和中末关节（PIP/DIP）。当电机拉紧时，由于各关节阻力扭簧的刚度设计差异，根关节优先弯曲，受阻后再由中关节继续弯曲，从而实现对异形物体的“自适应包络抓取”。

### 2. 代码级“一对多”映射机制
为了在物理引擎中还原这一真实的联动耦合特性，我们在 ROS 2 仿真节点中采用了软路由映射：
在 [`mapping.py`](linker_hand_mujoco_ros2/linker_hand_mujoco_ros2/utils/mapping.py) 中，定义了核心的 `L6_JOINT_MAP`：

```python
L6_JOINT_MAP = {
      0:1, 1:0, 2:0, 3:2, 4:2, 5:3, 6:3, 7:4, 8:4, 9:5, 10:5
}
```
* **工作流**：UDP 脚本只向仿真节点发送 6 个主驱动电机的数据。仿真节点读取后，根据上述字典，自动将食指根部 (`3:2`) 的数据复制给食指中关节 (`4:2`)，中指同理。
* **效果**：物理引擎的 11 个 URDF 关节，通过这种巧妙的数据分发，完美复刻了实体手套“一根钢丝拉动多个关节”的物理表现。

### 3. QoS 通信策略匹配
ROS 2 的数据交互高度依赖 QoS（服务质量）配置。
* **仿真端**：MuJoCo 节点要求指令绝对到达，使用的是 `RELIABLE` (深度 10) 策略。
* **遥操端**：为了避免由于网络抖动引发的安全报错或死锁，`teleop_sim_l6.py` 必须使用完全一致的 `RELIABLE` 策略才能建立 Publisher/Subscriber 连接。
如果产生 `incompatible QoS` 警告，消息将被拒绝传递。我们在遥操脚本中已进行了完美适配，保障了高速数据流下的连接稳定性。

---
## 📚 附录：其他物理引擎与平台支持

- [Isaac-Gym by Python3](https://github.com/linkerbotai/linker_hand_sim/blob/main/linker_hand_isaac_gym_urdf/README.md)
- [Mujoco by ros noetic](linker_hand_mujoco_ros/README_CN.md)
- [Mujoco by ros2 jazzy](linker_hand_mujoco_ros2/README_CN.MD)
- [PyBullet by ros noetic](linker_hand_pybullet_ros/README_PyBullet_CN.md)
- [PyBullet by ros2 jazzy](linker_hand_pybullet_ros2/README_CN.MD)
