# Linker Hand (Lotus) - 极速双端遥操与数字孪生全栈框架

![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-blue)
![Simulation](https://img.shields.io/badge/Simulation-MuJoCo-orange)
![Latency](https://img.shields.io/badge/End--to--End%20Latency-~35ms-success)
![Hardware](https://img.shields.io/badge/Hardware-STM32%20%2B%20ESP8266-red)
![License](https://img.shields.io/badge/License-Apache%202.0-green)

## 📖 项目全景概述

**Linker Hand (Lotus)** 是为具身智能（Embodied AI）与灵巧机械手遥操作打造的端到端软硬件全栈解决方案。
本元仓库 (Meta-Repository) 整合了底层**物理硬件驱动 (SDK)** 与上层**物理引擎仿真 (Sim)** 两大核心工作空间，实现了物理世界与数字孪生世界中，毫秒级无缝衔接的双向同步控制、动作录制归档与智能离线回放。

---

## 📂 核心工程架构

本项目由两大 ROS 2 工作空间协同驱动：

### 1. `linker_hand_ros2_sdk` (实体硬件驱动与通信引擎)
驱动物理机械手的大脑，专注解决极低延迟与高鲁棒性通信：
* **统一工业级遥测核心**：全面规范 52 字节定长二进制遥测帧（CRC16/CCITT 校验），支持 **UDP 极速无线链路 (70~100Hz, ~35ms 延迟)** 与 **USART 串口高可靠直连 (100~200Hz)**。
* **极性解耦与物理拓扑**：彻底解耦大拇指侧摆 (Yaw) 与五指屈伸 (Pitch) 动作极性，并支持 4 关节大拇指专属精细标定。
* **数据综合控制台**：包含高度集成的 `teleop_record_replay.py` 综合操控台，支持遥操动作实时映射、姿势标定，以及大模型所需的 **ROS 2 Bag 录播系统**。

### 2. `linkerhand-sim` (全地形数字孪生引擎)
灵心巧手在赛博空间的本体，复刻其特有的“欠驱动腱绳传动”物理结构：
* **MuJoCo 物理基石**：原生接入 MuJoCo，通过精确的节点数据软路由（代码级 1 对多映射），还原“单电机拉紧多关节联动”的机械学特性。
* **双模渲染架构**：同时支持桌面原生 3D 高帧率交互视窗与无头（Headless）MJPEG 网页推流。
* **多平台支持**：预留支持 Isaac-Gym 与 PyBullet。

### 3. `web_ui` (赛博朋克风 Web 可视化综合操控台)
现代化的图形化交互管理中心，彻底告别多终端繁琐命令：
* **全景数字孪生**：实时拉取 MuJoCo 仿真流并在网页中央呈现，支持鼠标拖拽实时环绕与缩放视角。
* **图形化向导**：提供四步姿势标定向导、硬件型号配置、虚实双擎一键拉起、ROS 2 Bag 录播管理与一键安全熔断。

---

## ⚡ 遥操系统工业级标准化体系与优化成果

为彻底解决手套数据解析混乱、误码雪崩丢帧、动作方向相反等历史痛点，全库所有遥操脚本均已升级至统一的代码与控制标准（以 `teleop-uart.py` 与 `teleop-udp.py` 为基准规范）：

```
┌────────────────────────────────────────────────────────────────────────┐
│                        STM32G431 固件遥测上报                          │
│          20 路 ADC DMA 高速采样 + 卡尔曼滤波 (EKF) + 定长 52B 帧打包   │
└───────────────────────────────────┬────────────────────────────────────┘
                                    │ Wi-Fi (UDP:8080) / UART (115200)
                                    ▼
┌────────────────────────────────────────────────────────────────────────┐
│                      遥操上位机核心处理管线                            │
│  1. 智能滑窗帧同步 (b"\x55\xAA") ──► 2. CRC16-CCITT 字节流校验        │
│  3. 时钟温漂低通滤波补偿 (漂移自适应) ──► 4. 20 通道物理拓扑解包        │
│  5. 侧摆(Yaw)与屈伸(Pitch)极性解耦映射 ──► 6. EMA 低通滤波 (平滑防抖)  │
└───────────────────────────────────┬────────────────────────────────────┘
                                    │ RELIABLE QoS (depth=10)
                                    ▼
┌───────────────────────────────────┴────────────────────────────────────┐
│                    ROS 2 话题实时广播 (双端同频)                       │
│  真机驱动 (/cb_right_hand_control_cmd) ◄─► 仿真 (/cb_left_hand_control_cmd) │
└────────────────────────────────────────────────────────────────────────┘
```

### 1. 工业级 52 字节遥测帧格式规范
统一采用固定 52 字节小端对齐结构体 `SensorPacket_t`：
* `[字节 00..01]`：帧头 `0x55, 0xAA` (`b"\x55\xAA"`)
* `[字节 02..03]`：设备 ID (`dev_id`, uint16)
* `[字节 04..05]`：递增帧流水号 (`frame_seq`, uint16)
* `[字节 06..09]`：单片机毫秒时间戳 (`timestamp_ms`, uint32，49.7 天不回绕)
* `[字节 10..49]`：20 路 EKF 滤波后 ADC 采样值 (20 × uint16，范围 0~4095)
* `[字节 50..51]`：前 50 字节的 CRC-16/CCITT 校验和 (多项式 `0x1021`)

### 2. 20 路物理传感器拓扑定义
每指分配 4 个连续通道（`Abduction侧摆, MCP根关节, PIP中关节, DIP末关节`）：
| 手指编号 | 对应手指 | 侧摆 (Yaw) | 根关节 (MCP) | 中关节 (PIP) | 末关节 (DIP) |
| :---: | :---: | :---: | :---: | :---: | :---: |
| **手指 1** | **大拇指 (Thumb)** | `ADC[0]` | `ADC[1]` | `ADC[2]` | `ADC[3]` |
| **手指 2** | **食指 (Index)** | `ADC[4]` | `ADC[5]` | `ADC[6]` | `ADC[7]` |
| **手指 3** | **中指 (Middle)** | `ADC[8]` | `ADC[9]` | `ADC[10]` | `ADC[11]` |
| **手指 4** | **无名指 (Ring)** | `ADC[12]` | `ADC[13]` | `ADC[14]` | `ADC[15]` |
| **手指 5** | **小拇指 (Pinky)` | `ADC[16]` | `ADC[17]` | `ADC[18]` | `ADC[19]` |

### 3. 核心控制逻辑优化大盘点
1. **侧摆与屈伸极性解耦**：
   * **屈伸通道 (`adc_idx % 4 != 0`)**：手掌伸直映射为 `255`（完全张开），握拳弯曲映射为 `0`（完全收拢）。
   * **侧摆通道 (`adc_idx % 4 == 0`)**：五指内收映射为 `0`（靠拢），五指外展张开映射为 `255`（最大外展）。彻底修正了早期版本大拇指侧摆与真实动作反向的 Bug。
2. **微秒级滑窗重同步防雪崩**：
   * 若遇到传输丢包或假帧头导致 CRC 校验失败，**仅滑动丢弃 2 字节帧头**重新搜索，绝不截断丢弃后续有效数据，确保失步后 1 帧内自愈。
3. **大拇指 4 关节专属精细标定**：
   * 专设大拇指精细标定模式（`[T]`），终端实时显示 `ADC 0~3` 四个通道的数值变化，精准锁定拇指侧摆极限与各指节屈伸极值。
4. **长周期晶振温漂低通补偿**：
   * 消除 STM32 晶振与 Ubuntu 主机时钟的相对 ppm 级温漂，彻底消除运行几十分钟后延时显示虚高几千毫秒的问题；单片机断电重启时自动重新对齐基准。
5. **死区与断线安全退避**：
   * 通道未标定或读数异常时，侧摆自动退避到安全中立位（`128`），屈伸自动退避到自然伸直位（`255`），杜绝舵机机械顶死或堵转。
6. **全栈 QoS 智能无缝兼容**：
   * 发布端统一采用 `RELIABLE (depth=10)` 策略，彻底打通 ROS 2 通信壁垒，既能向下连接 `linker_hand_sdk` 基础驱动，又能向上兼容 `linker_hand_advanced_*` 高级驱动及 MuJoCo 仿真。

---

## 🛠️ 遥操脚本矩阵与工具指南

所有遥操脚本位于 `linker_hand_ros2_sdk/scripts/teleop/`：

| 脚本文件 | 通信方式 | 适用场景与特性 | 核心参数支持 |
| :--- | :--- | :--- | :--- |
| **`teleop-uart.py`** | 串口 (UART) | **有线极速直连** (低抖动、高刷新率 100~200Hz) | `--port`, `--baud`, `--hand`, `--type` |
| **`teleop-udp.py`** | 网络 (UDP) | **Wi-Fi 无线直连** (低延迟 ~35ms，无拘束佩戴) | `--port`, `--hand`, `--type` |
| **`teleop_record_replay.py`** | UDP / UART | **综合操控台** (实时双控 + ROS Bag 动作录制 + 离线回放) | `--comm`, `--port`, `--uart-port`, `--type` |
| **`teleop_dual.py`** | 网络 (UDP) | **虚实同频双控专线** (同时广播真机与仿真话题) | `--port`, `--type` |
| **`teleop-wifi.py`** | 网络 (Wi-Fi) | **通用 Wi-Fi 遥操节点** (支持单手控制与多型号切换) | `--port`, `--hand`, `--type` |
| **`teleop_rode.py`** | 网络 (UDP) | **Rode Hand 20自由度专属** (目标行程 20~1003) | `--port` |
| **`non-transparent.py`** | 网络 (UDP) | **遥测抓包诊断工具** (显示 5 指 20 路卡尔曼滤波原始值) | 独立运行 |
| **`TCP.py`** | 网络 (UDP) | **轻量抓包监听工具** (快速排查网络连通性与 CRC 状态) | 独立运行 |

---

## 🌐 遥操作虚拟现实系统 (Web UI 交互大屏)

为彻底解决多终端命令行操作繁琐、难以实时感知手套标定状态与仿真画面等痛点，Lotus 框架内置了一套**赛博朋克科技风的 Web 全息遥操作综合控制台**（位于 `web_ui/` 目录）。无论是单机桌面操作，还是跨设备（平板、手机、局域网工控机）无线操控，均可直接通过浏览器实现全功能闭环。

```
┌────────────────────────────────────────────────────────────────────────┐
│               Web UI 浏览器前端 (http://localhost:5000)                │
│  - 动态 3D 摄像机鼠标拖拽交互 (Azimuth / Elevation / Distance)          │
│  - 4 步姿势引导式标定向导 (图文并茂 + 实时采样进度)                      │
│  - 动作录制 / 历史 Bag 回放控制中心 (单选包、目标隔离回放)              │
│  - 虚实双擎一键启停面板 (SDK 驱动 / MuJoCo 仿真 / 紧急熔断)             │
└───────────────▲───────────────────────────────────────▲────────────────┘
                │ HTTP RESTful API (端口 5000)           │ MJPEG 视频推流 (端口 8081)
                ▼                                       ▼
┌───────────────────────────────┐       ┌────────────────────────────────┐
│   Flask 后端服务 (app.py)     │       │   MuJoCo 仿真引擎 (sim)        │
│ - 子进程托管与终端隔离        │       │ - Headless 离屏渲染推流        │
│ - UDP 8080 标定采样解包       │       │ - 原生摄像机交互控制接口 (/cam)│
│ - 状态感知与自动熔断管理      │       │ - 实时运动学解算与物理碰撞     │
└───────────────┬───────────────┘       └────────────────────────────────┘
                │
                ├───────────────────────────────────────┐
                ▼                                       ▼
┌───────────────────────────────┐       ┌────────────────────────────────┐
│    物理机械手 SDK 驱动        │       │    ROS 2 Bag 动作录播守护      │
│  ros2 launch linker_hand...   │       │  ros2 bag record / play (.mcap)│
└───────────────────────────────┘       └────────────────────────────────┘
```

### 1. 核心技术实现架构

* **后端服务与守护引擎 (`web_ui/app.py`)**：
  * **轻量级异步服务**：基于 Python Flask 框架，默认监听 `0.0.0.0:5000`，支持局域网内任意终端直接接入。
  * **子进程隔离与终端托管**：通过 `subprocess.Popen` 与 `gnome-terminal` 在独立会话中托管运行 `sdk`、`sim`、`record`、`replay` 任务，界面与核心算法强解耦，任意模块崩溃均不影响主界面。
  * **内置高速标定解包**：调用 `/api/calibrate_step` 时，后端直接创建独立的 UDP 8080 套接字，捕获手套连续发送的 50 帧 52 字节数据（兼容 `0x55 0xAA` 与 `0xAA 0x55` 双版本固件），计算 20 路通道的平均值并实时持久化保存至 `hand_calibration_dual.json`。
  * **进程熔断与端口看门狗**：提供 `/api/stop_all` 与 `/api/stop_service/<type>`，内置 `pkill` 与端口清理逻辑，杜绝 8080 端口与 ROS 2 节点残留冲突。

* **前端交互与推流机制 (`web_ui/templates/index.html`)**：
  * **MJPEG 毫秒级画面推流**：中央机械手视窗通过 `<img src="http://${host}:8081/video_feed">` 直连 MuJoCo 节点的推流服务，具备断线自动重试与自愈机制。
  * **三维视角鼠标手势交互**：监听中央画布上的鼠标按下、拖拽与滚轮事件，实时计算偏移增量，通过 GET 请求 `/cam?dx=...&dy=...&dz=...` 发送至 MuJoCo 摄像机控制器，在 Web 网页内即可完成**环绕旋转、俯仰调整与视距无级缩放**。
  * **全动态硬件配置渲染**：支持向后端拉取设备配置，根据不同型号（Linker Hand 20 DOF、L6、Rode Hand 等）动态生成对应手指与关节的状态条与动作示意图。

---

### 2. 界面核心功能模块速览

| 功能模块 | 说明与操作亮点 |
| :--- | :--- |
| **中央 3D 孪生视窗** | 实时显示 MuJoCo 中的机械手位姿，按住鼠标左键拖拽旋转视角、右键平移、滚轮缩放，宛如在原生 3D 软件中操作。 |
| **硬件型号自由切换** | 支持 Linker Hand (20 DOF)、L6 (6 DOF)、Rode Hand、14 自由度数据手套等多设备配置切换。 |
| **四步可视化标定向导** | 引导用户分步执行：**全掌完全张开 ➔ 全掌用力握拳 ➔ 手指极左侧摆 ➔ 手指极右侧摆**。每步均带有 50 帧采样进度反馈，完成后自动写入标准标定文件。 |
| **虚实双擎一键启停** | 在面板上可一键启动/关闭物理机械手真机驱动（串口）与 MuJoCo 数字孪生仿真引擎。 |
| **动作录制与管理** | 一键拉起手套遥操并自动在后台调用 `ros2 bag record` 录制控制话题，录制完毕自动按时间戳归档。 |
| **智能隔离动作回放** | 页面自动扫描当前已录制的所有 Bag 动作包。用户可自由点选目标动作包，并选择**“仅真机回放”**、**“仅仿真回放”**或**“双端同步回放”**（系统自动查杀不相关节点，实现纯净回放）。 |
| **全局安全熔断按钮** | 遇到通信阻塞、机械堵转或端口占用时，点击**【强制清理所有节点】**，可在 1 秒内安全结束所有后台子进程并释放端口。 |

---

### 3. Web UI 快速启动与访问

只需一个终端启动 Web 服务：

```bash
cd ~/projects/linker-hand/web_ui/
python3 app.py
```

在电脑浏览器或同局域网平板中打开：
* **本机访问**：`http://localhost:5000`
* **局域网访问**：`http://<Ubuntu主机IP>:5000`

> 💡 **最佳体验搭配**：
> 启动 Web UI 后，直接在页面上点击 **【启动仿真引擎】**，中央视窗将自动载入 MuJoCo 实时 3D 画面；接着戴上手套点击 **【姿势标定】** 完成四步标定，即可开始尽情遥操与录制！

---

## 🚀 极速启动指南 (Quick Start)

### 步骤一：编译全栈环境

在两个子目录中分别完成编译：

```bash
# 1. 编译 SDK 工作空间
cd ~/projects/linker-hand/linker_hand_ros2_sdk/
colcon build --symlink-install

# 2. 编译仿真工作空间 (ROS 2 包)
cd ~/projects/linker-hand/linkerhand-sim/
colcon build --symlink-install --packages-select linker_hand_mujoco_ros2
```

---

### 步骤二：开启“虚实双擎”后台

打开两个独立终端，分别启动物理真机驱动与 MuJoCo 仿真引擎：

**终端 A（物理真机驱动）：**
```bash
cd ~/projects/linker-hand/linker_hand_ros2_sdk/
source ./install/setup.bash
# 启动真机驱动节点
ros2 launch linker_hand_ros2_sdk linker_hand.launch.py
```

**终端 B（MuJoCo 仿真数字孪生）：**
```bash
cd ~/projects/linker-hand/linkerhand-sim/
source ./install/setup.bash
# 启动 MuJoCo 仿真节点
ros2 launch linker_hand_mujoco_ros2 linker_hand_mujoco_ros2.launch.py
```

---

### 步骤三：启动遥操控制与综合录播

打开第三个终端，根据测试需求选择启动方式：

#### 选项 A：启动 Lotus 综合操控台（推荐：录制 + 回放）
```bash
cd ~/projects/linker-hand/linker_hand_ros2_sdk/
source ./install/setup.bash

# 默认 UDP 无线模式
python3 scripts/teleop/teleop_record_replay.py

# 或切换为串口有线模式
python3 scripts/teleop/teleop_record_replay.py --comm uart --uart-port /dev/ttyUSB1
```
* 输入 `1`：进入**实时遥操 + ROS 2 Bag 自动录制模式**（按 Ctrl+C 自动安全封包归档）。
* 输入 `2`：进入**历史动作离线回放模式**（自由选包，全网广播给真机与仿真）。

#### 选项 B：启动极速串口有线遥操
```bash
cd ~/projects/linker-hand/linker_hand_ros2_sdk/
# 默认配置: L6 右手, /dev/ttyUSB1 @ 115200
python3 scripts/teleop/teleop-uart.py

# 自由指定参数
python3 scripts/teleop/teleop-uart.py --port /dev/ttyUSB0 --hand right --type L6
```

#### 选项 C：启动极速 UDP 无线遥操
```bash
cd ~/projects/linker-hand/linker_hand_ros2_sdk/
# 默认配置: L6 右手, UDP 监听 8080
python3 scripts/teleop/teleop-udp.py --hand right --type L6
```

#### 选项 D：启动虚实双控专线
```bash
cd ~/projects/linker-hand/linker_hand_ros2_sdk/
python3 scripts/teleop/teleop_dual.py --type L6
```

#### 选项 E：通过 Web UI 网页可视化大屏一键操控（推荐新手）
无需记忆各类终端参数，直接开启图形化大屏操控：
```bash
cd ~/projects/linker-hand/web_ui/
python3 app.py
```
在浏览器打开 `http://localhost:5000`，直接在网页上完成**手势标定、仿真推流查看、动作录制与回放**全流程。

---

## 🔧 常见问题与排错指南 (FAQ)

### Q1: 串口模式提示 `❌ 串口打开失败: [Errno 13] Permission denied`
* **原因**：Linux 当前用户对 `/dev/ttyUSB*` 端口无读写权限。
* **解决**：赋予设备权限或将用户加入 `dialout` 组：
  ```bash
  sudo chmod 666 /dev/ttyUSB*
  # 或者永久生效:
  sudo usermod -aG dialout $USER
  ```

### Q2: UDP 启动提示 `Address already in use`
* **原因**：8080 端口已被其他后台遥操或测试脚本占用。
* **解决**：查询并释放 8080 端口：
  ```bash
  sudo fuser -k 8080/udp
  ```

### Q3: 机械手大拇指动作幅度小或未动？
* **解决**：进入脚本后选择 `[T]` 执行**大拇指专属精细标定**：
  1. 完全摊平伸直 -> 按回车锁定基准
  2. 极力向下握紧弯曲 -> 按回车锁定屈伸极值
  3. 极力向掌心内收靠拢 -> 按回车锁定侧摆内收极限
  4. 极力向外完全张开 -> 按回车锁定侧摆外展极限
  标定值将自动持久化至本地 JSON 文件，下次启动直接按回车即可加载。

### Q4: 运行遥操脚本后没有看到 MuJoCo 仿真窗口？
* **原因 1（主从关系）**：`teleop` 遥操脚本只负责采集手套数据并发布 ROS 2 控制话题，**不会自动弹窗渲染仿真环境**。需要先启动 MuJoCo 仿真节点：
  ```bash
  cd ~/projects/linker-hand/linkerhand-sim/
  source ./install/setup.bash
  # 启动 MuJoCo 原生 3D 桌面窗口 (支持鼠标拖拽旋转、平移、滚轮缩放)
  ros2 launch linker_hand_mujoco_ros2 linker_hand_mujoco_ros2.launch.py hand_joint:=L6
  ```
* **原因 2（Headless 模式）**：此前节点被固定为 Headless 离屏渲染推流至 `8081` 端口，无桌面 GUI 弹窗。已优化为**双模自适应**：
  * **桌面交互模式（默认）**：检测到 X11/Wayland 桌面（`$DISPLAY`）且 `headless:=false` 时，直接弹出原生 3D 高帧率交互窗口。
  * **Web 推流模式**：传入 `headless:=true` 或处于无屏幕服务器时，开启 MJPEG 流式传输（可在浏览器打开 `http://localhost:8081/video_feed` 或通过 Web UI 访问）。

### Q5: MuJoCo 节点报错 `Error in RetargetingEngine processing: Expected ADC array of length 20, got 6`
* **原因**：仿真节点回调此前被写死为仅接受 20 维原始 ADC 数组，而 `teleop` 发送的是根据手部型号匹配好的电机控制指令（例如 L6 为 6 个控制量）。
* **已解决**：`linker_hand_mujoco_ros2` 现已实现多模式多维度智能自适应：
  1. **电机控制指令模式**：收到 6（L6）、7（L7）、10（L10）、20（L20）、25（L21）维数据时，自动调用对应型号的运动学关节映射表（`range_to_arc` + `JOINT_MAP`）解算驱动仿真。
  2. **原始 ADC 数组模式**：收到 20 维原始传感器通道数据时，自动启用 `RetargetingEngine` 进行运动学重定向解算。
  3. **URDF 关节角度模式**：收到与 URDF 执行器数（如 11 自由度）严格一致的数据时，直接驱动关节。

### Q6: Web UI 提示“仿真画面流式传输超时”或中心无画面？
* **原因**：MuJoCo 节点在默认桌面模式下会弹出桌面原生 GUI 窗口，此时不会开启 `8081` 端口的高频离屏渲染流。
* **解决**：若希望画面直接嵌入在网页中央显示：
  1. 直接在 Web UI 页面上点击 **【启动仿真引擎】**（系统会自动带上 `headless:=true` 参数启动）；
  2. 或者手动在终端以 Headless 模式运行仿真节点：
     ```bash
     ros2 launch linker_hand_mujoco_ros2 linker_hand_mujoco_ros2.launch.py hand_joint:=L6 headless:=true
     ```
