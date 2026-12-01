#  Double-Hand (Lotus) - 双手异构灵巧手协同遥操全栈系统

![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy%20%7C%20Humble-blue)
![Left Hand](https://img.shields.io/badge/Left%20Hand-Inspire%20Hand%20(RS485)-orange)
![Right Hand](https://img.shields.io/badge/Right%20Hand-Linker%20Hand%20(Modbus%2FROS2)-green)
![Latency](https://img.shields.io/badge/End--to--End%20Latency-~20ms-success)
![Hardware](https://img.shields.io/badge/Glove-STM32%2020ADC%20(52B%20Frame)-red)
![License](https://img.shields.io/badge/License-Apache%202.0-blueviolet)

---

## 📖 项目全景与异构双手架构

**Double-Hand (Lotus)** 是针对具身智能（Embodied AI）双手协同操作场景打造的**异构灵巧手遥操作系统**。
本项目打破了不同厂家机械手在通信总线、控制协议、驱动范式与坐标极性上的壁垒，成功将**左手因思培（Inspire Hand）**与**右手凌客（Linker Hand）**整合成一套统一、高实时、低抖动的双手协同遥控平台。

### 异构双手核心特性对比矩阵

| 特性维度 | 左手：因思培灵巧手 (Inspire Hand) | 右手：凌客灵巧手 (Linker Hand L6) |
| :--- | :--- | :--- |
| **机械传动** | 6 独立微型直线电缸连杆直驱 | 腱绳传动·欠驱动柔性自适应结构 |
| **控制范围** | `0 ~ 1000` (电缸行程，高位伸直，低位弯曲) | `0 ~ 255` (角度开度，高位伸直，低位弯曲) |
| **驱动架构** | **物理串口直连模式** (上位机直接发寄存器帧) | **ROS 2 分层驱动模式** (发布 JointState 话题) |
| **底层总线** | RS485 / UART (`0xEB 0x90` 115200 bps) | RS485 Modbus RTU (`/dev/ttyUSB0` 115200 bps) |
| **控制接口** | 脚本直接独占打开 `/dev/ttyUSB1` | 经由 `/cb_right_hand_control_cmd` 话题转接 |
| **防抖与滤波** | EMA 低通 (`α=0.35`) + `DEADZONE=6` 死区防抖 | EMA 低通 (`α=0.8`) + 极性解耦映射 |
| **心跳保活** | 500ms 强制重发维持力矩 | ROS 2 定时器周期广播 (20~40Hz) |

---

## 📂 核心工程架构与规范目录

```
double-hand/                                   # 项目根工作空间
├── README_lotus.md                            # [本文件] 双手遥操系统全栈开发与操作指南
├── run_teleop.sh                              # 🚀 一键串口赋权与启动辅助脚本 (支持 UDP/UART 双模式)
├── teleop-udp.py                              # 📡 【新增】双手协同遥操主程序 (UDP 无线直连 / 设备ID辨别)
├── teleop-udp,py -> teleop-udp.py             # 符号链接 (兼容输入法逗号输入习惯)
├── teleop_udp.py -> teleop-udp.py             # 符号链接 (支持 Python 模块式 import)
├── teleop-uart.py                             # 🌟 双手协同遥操主程序 (UART 串口直连)
├── teleop-uart,py -> teleop-uart.py           # 符号链接 (兼容输入法逗号输入习惯)
├── teleop_uart.py -> teleop-uart.py           # 符号链接 (支持 Python 模块式 import)
│
├── inspire_hand_485_ros2/                     # 【左手工程】因思培灵巧手 ROS 2 / 串口直连工作空间
│   ├── hand_calibration.json                 # 左手历史标定参数文件 (自动回退加载)
│   ├── serial/                                # C++ 串口底层支持库
│   ├── service_interfaces/                    # 左手自定义服务接口
│   └── inspire_hand/
│       └── src/scripts/
│           ├── teleop.py                      # 原始单左手串口遥控脚本 (算法参考源)
│           └── teleop-udp.py                  # 原始 UDP 版遥控脚本
│
└── linker-hand/                               # 【右手工程】Liker灵巧手 ROS 2 SDK 与仿真工作空间
    ├── README_lotus.md                        # Linker Hand 专属开发指南
    └── linker_hand_ros2_sdk/                  # 右手物理硬件驱动包
        ├── hand_calibration_dual.json         # 右手历史标定参数文件 (自动回退加载)
        ├── launch/
        │   └── linker_hand.launch.py          # 右手 Modbus 硬件驱动节点启动脚本 (配置 /dev/ttyUSB0)
        └── scripts/teleop/
            ├── teleop-uart.py                 # 原始单右手 ROS 2 串口手套遥控脚本 (算法参考源)
            └── teleop_dual.py                 # 原始双端虚实同频遥控脚本
```

---

## ⚙️ 全链路控制拓扑与数据流图

系统支持**单手套模式（一双手套同时驱动双手镜像运动）**与**双独立手套模式（左右手独立采集驱动）**。整体通信拓扑如下：

```mermaid
flowchart TD
    subgraph 采集端 ["遥操数据源 (Glove Input)"]
        GloveLeft["左手套: STM32 ID=1 (dev_id=1)<br>(UDP 8080 / @10.72.224.108)"]
        GloveRight["右手套: STM32 ID=2 (dev_id=2)<br>(UDP 8080 / @10.72.224.108)"]
    end

    subgraph 调度引擎 ["teleop-udp.py 核心控制中枢"]
        Parser["52字节定长帧解析<br>CRC16-CCITT查表校验<br>智能设备ID路由分流器"]
        Calib["标定管理引擎<br>自动继承历史 JSON 参数<br>支持全局四步法 / 拇指专属精细标定"]
        
        subgraph 左手通道
            MapLeft["通道映射: [17, 13, 9, 5, 1, 0]<br>0~1000 范围安全行程计算<br>EMA平滑 (α=0.35) + DEADZONE=6 防抖<br>500ms 强制心跳保活机制"]
            CtrlLeft["InspireHandController<br>串口写入线程 (45Hz)"]
        end

        subgraph 右手通道
            MapRight["通道映射: L6 [1, 0, 5, 9, 13, 17]<br>极性解耦: 侧摆(0~255) / 屈伸(255~0)<br>EMA平滑 (α=0.8)"]
            CtrlRight["LinkerHandTeleopNode<br>ROS 2 话题发布者 (30Hz)"]
        end
    end

    subgraph 执行端 ["硬件执行器 (Physical Actuators)"]
        InspireHand["左手: Inspire 灵巧手<br>RS485串口直连 (/dev/ttyUSB1)<br>0xEB 0x90 寄存器协议"]
        LinkerDriver["Linker Hand ROS 2 驱动节点<br>(linker_hand.launch.py)"]
        LinkerHand["右手: Linker Hand 灵巧手<br>RS485 Modbus RTU (/dev/ttyUSB0)"]
    end

    GloveLeft --> Parser
    GloveRight --> Parser
    Parser --> Calib
    Calib --> MapLeft
    Calib --> MapRight

    MapLeft --> CtrlLeft
    CtrlLeft -- "串口写入 (write6: 1522/1498/1486)" --> InspireHand

    MapRight --> CtrlRight
    CtrlRight -- "ROS 2 话题广播<br>/cb_right_hand_control_cmd" --> LinkerDriver
    LinkerDriver -- "Modbus RTU 驱动" --> LinkerHand
```

---

## 🔬 核心控制算法与双端差异详解

### 1. 遥操手套工业级通信标准 (52 字节定长帧)
手套采用 STM32G431 配合 DMA 硬件采样，通过小端模式打包为工业级定长 52 字节帧（`SensorPacket_t`）：
- `[00..01]` 帧头：`0x55, 0xAA` (`b"\x55\xAA"`)
- `[02..03]` 设备编号：`dev_id` (`uint16`)
- `[04..05]` 流水序号：`frame_seq` (`uint16`)
- `[06..09]` 单片机时间戳：`timestamp_ms` (`uint32`)
- `[10..49]` 20 路 ADC 采样：`20 × uint16`（0~4095 原始值）
- `[50..51]` 校验码：前 50 字节的 `CRC16/CCITT` 校验码（查表预计算，多项式 `0x1021`）

**抗漂移时钟跟踪**：针对单片机晶振与主机时钟之间微小的 ppm 级温漂，代码通过 `host_base_time += drift * 0.001` 进行自适应微调，彻底解决长时间运行后延时数值虚高的问题。

### 2. 左手 Inspire 控制核心
- **物理通道映射**：
  `HAND_MAP = [17, 13, 9, 5, 1, 0]`，分别对应：`[电缸1(小指), 电缸2(无名指), 电缸3(中指), 电缸4(食指), 电缸5(拇指屈伸), 电缸6(拇指侧摆)]`。
- **安全行程计算**：
  $$\text{percentage} = \frac{\text{clamp}(\text{adc}, \min, \max) - c_{\min}}{c_{\max} - c_{\min}}$$
  $$\text{angle} = (1.0 - \text{percentage}) \times 1000.0$$
  若未标定或行程差值 $< 20.0$，置零安全保护，杜绝底噪放大。
- **死区防抖与爬行消除**：
  引入 `DEADZONE = 6`。只有目标行程变化超过门限，或距离上次发送超过 `500ms`（心跳保活）时才触发串口写入，极大降低总线占用，避免电缸微动发热。
- **底层帧封装**：
  格式为 `[0xEB, 0x90, id, len, 0x12, addr_L, addr_H, data..., checksum]`。

### 3. 右手 Linker Hand 控制核心
- **型号拓扑兼容**：
  内置 `L6 [1, 0, 5, 9, 13, 17]`、`L10`、`L20` 预设，默认启用 L6（6 自由度）。
- **侧摆与屈伸极性解耦**：
  * **屈伸关节 (`adc_idx % 4 != 0`)**：手掌伸直对应 `255`（张开），握拳弯曲对应 `0`（闭合），公式为 `(1.0 - percentage) * 255.0`。
  * **侧摆关节 (`adc_idx % 4 == 0`)**：大拇指内收贴合掌心对应 `0`，向外张开展开对应 `255`，公式为 `percentage * 255.0`。彻底修正动作与手势反向的问题。
- **ROS 2 话题发布规范**：
  * 话题名称：`/cb_right_hand_control_cmd`
  * 消息格式：`sensor_msgs/msg/JointState`
  * QoS 策略：`ReliabilityPolicy.RELIABLE`, `HistoryPolicy.KEEP_LAST`, `depth=10`，全面向下兼容 Linker Hand 硬件驱动与 MuJoCo 仿真节点。

### 4. 为什么左手要指定机械手串口，而右手不需要？
- **左手（Inspire）**：属于**单体直连架构**。脚本内部集成了串口协议驱动，需要独占并直接打开左手串口（`--left-hand-port`）。
- **右手（Linker）**：属于 **ROS 2 分层驱动架构**。右手机械手的物理端口（`/dev/ttyUSB3`）已由独立运行的后台节点（`linker_hand_sdk`）独占管理。遥控脚本只需将手套姿态广播到 ROS 2 话题，由驱动节点负责 Modbus 通信。若遥控脚本再打开右手机械手串口，会导致 Linux 报 `Device or resource busy` 冲突。

---

## 🎯 标定体系（Calibration Architecture）

系统提供两级标定保障，支持参数自动继承与精细化微调：

1. **历史标定自动继承**：
   * 左手自动检索并加载：`inspire_hand_485_ros2/hand_calibration.json`
   * 右手自动检索并加载：`linker-hand/linker_hand_ros2_sdk/hand_calibration_dual.json`
   * 启动时只需按 **【Enter 回车】** 即可直接加载历史标定，免去重复标定烦恼。
2. **全局手势标定 (`[C] / [CL] / [CR]`)**：
   * `[动作 1/4]`：手掌完全摊平，手指自然向前伸直（记录伸直基准）；
   * `[动作 2/4]`：全力握紧拳头并保持稳定（记录屈伸极值）；
   * `[动作 3/4]`：手掌平摊，五指极力向内收拢并拢（记录侧摆极值 1）；
   * `[动作 4/4]`：手掌平摊，五指极力向外张开外展（记录侧摆极值 2）。
3. **大拇指专属精细标定 (`[TL] / [TR]`)**：
   专为高难度的大拇指对捏与侧摆调优设计，终端实时显示 `ADC 0~3` 四个通道的读数变化，针对大拇指内收/外展极限进行毫米级校准。

---

## 🚀 实战操作与多模式运行指南

### 1. 硬件接线与端口分配建议
当前系统推荐的标准端口分配如下：
- **`/dev/ttyUSB2`**：遥操手套（STM32 高频输出 20 路 ADC 数据）
- **`/dev/ttyUSB1`**：左手 Inspire 灵巧手（RS485 转接器）
- **`/dev/ttyUSB3`**：右手 Linker Hand 灵巧手（Modbus 485 转接器）

### 2. 步骤 1：配置 USB 串口权限
在运行前，执行以下命令确保所有串口具有读写权限：
```bash
sudo chmod 666 /dev/ttyUSB*
```

### 3. 步骤 2：终端 1 启动右手 Linker 驱动节点
```bash
cd ~/projects/double-hand/linker-hand/linker_hand_ros2_sdk
source install/setup.bash
ros2 launch linker_hand_ros2_sdk linker_hand.launch.py
```
> **提示**：该驱动节点已配置为自动连接 `/dev/ttyUSB3`，并监听 `/cb_right_hand_control_cmd` 话题。

### 4. 步骤 3：终端 2 启动双手协同遥操系统

#### 【方案一：UDP 无线网络模式 (teleop-udp.py)】
通过手套帧内置的【设备 ID (dev_id)】自动识别左右手套（左手默认 ID=1，右手默认 ID=2）：
```bash
cd ~/projects/double-hand

# 1. 双手遥操 (推荐：双无线手套分别控制左右灵巧手)
python3 teleop-udp.py --mode dual --left-hand-port /dev/ttyUSB1

# 2. 单无线手套镜像控制双手 (--single-glove)
python3 teleop-udp.py --mode dual --single-glove --left-hand-port /dev/ttyUSB1

# 3. 自定义左右手套设备 ID
python3 teleop-udp.py --mode dual --left-dev-id 1 --right-dev-id 2 --left-hand-port /dev/ttyUSB1
```

#### 【方案二：UART 串口直连模式 (teleop-uart.py)】
适用于有线 USB 串口手套连接方案：
```bash
# 单手套控制双手示例
python3 teleop-uart.py --mode dual --single-glove --left-glove-port /dev/ttyUSB2 --left-hand-port /dev/ttyUSB1

# 双独立串口手套示例
python3 teleop-uart.py --mode dual --left-glove-port /dev/ttyUSB2 --left-hand-port /dev/ttyUSB1 --right-glove-port /dev/ttyUSB0
```

#### 【方案三：Web UI 双手可视化协同遥操作系统 (全新升级)】
提供免命令行黑窗口的图形化全功能交互平台（http://localhost:5000）：
```bash
cd ~/projects/double-hand-web
# 方式 1: 直接运行专属启动脚本
./run_web_ui.sh

# 方式 2: 使用一键选择脚本，输入编号 3
./run_teleop.sh
```
* **主界面功能一览**：
  - **1. 启动物理真机引擎**：可视化分配与测试左右机械手串口（右手 Modbus 485 / 左手 RS485 直连），支持一键启动双手硬件驱动。
  - **2. 启动数字孪生引擎**：一键拉起 MuJoCo 双手异构数字孪生仿真流（左手 Inspire Hand URDF + 右手 Linker Hand L6 共同并排建模，共 23 自由度执行器驱动，订阅 `/cb_left_hand_control_cmd` 与 `/cb_right_hand_control_cmd`），支持在网页内鼠标按压拖拽旋转与滚轮缩放。
  - **3. 双手协同遥操与录制**：支持选择遥控模式（双手协同 / 仅左手 / 仅右手）、手套链路（UDP 8080 / 串口直连）、单手套镜像驱动，集成 4 步动态手势标定流程，支持同步录制 ROS 2 Bag。
  - **4. 历史动作回放**：自动扫描与自愈修复 ROS 2 Bag 包，支持向物理真机、数字孪生仿真或虚实同步回放。
  - **5. 硬件 DOF 配置监视**：动态监视双手 12 DOF（左手 6 DOF 电缸行程 0~1000 + 右手 6 DOF 关节开度 0~255）及 40 通道传感器。
  - **6. 一键紧急停机**：安全平滑终止所有真机、仿真、遥操与回放节点。

### 5. 终端仪表盘实时监控指标解读
启动成功后，终端将保持单行平滑刷新控制台仪表盘：
```text
🖐️ [左-Inspire 🟢] 1000|1000|1000|1000| 350| 420 ｜ 🖐️ [右-Linker 🟢] 255|255|255|255|120|180 (+1.2ms)
```
- `🟢`：手套在线并正在高速同步（若离线超过 0.5s 则显示 `🔴断线`）；
- `[左-Inspire]`：显示当前下发至电缸 1~6 的行程数值（`0 ~ 1000`）；
- `[右-Linker]`：显示当前发布至 ROS 2 话题的关节开度数值（`0 ~ 255`）；
- `(+1.2ms)`：手套经 STM32 时间戳与主机时钟对齐后的端到端通信抖动时延。

---

## 🛠️ 故障排查与常见问答（FAQ）

### Q1：启动后终端显示 `🔴断线`，手套角度完全不动？
* **原因**：手套串口端口指定错误，将静默端口（如灵巧手端口）当成了手套端口。
* **排查方法**：运行以下指令，观察哪个端口正在持续吐出数据：
  ```bash
  python3 -c "import serial; ser=serial.Serial('/dev/ttyUSB2', 115200, timeout=1); print('读取到字节数:', len(ser.read(100)))"
  ```
  能够读到数据（>0 字节）的端口才是手套！

### Q2：提示 `Permission denied: '/dev/ttyUSB*'`？
* **解决**：Linux 默认串口需要 dialout 权限。运行 `sudo chmod 666 /dev/ttyUSB*`，或将当前用户添加进串口用户组：
  ```bash
  sudo usermod -aG dialout $USER
  ```
  然后注销并重新登录生效。

### Q3：右手 Linker 机械手不动作，驱动报找不到串口？
* **排查**：
  1. 确保终端 1 的 `ros2 launch linker_hand_ros2_sdk linker_hand.launch.py` 驱动节点已正常运行且没有报红色错误；
  2. 检查 `linker_hand.launch.py` 中的 `"modbus"` 参数是否配置为了右手的实际串口（当前已更新为 `/dev/ttyUSB3`）；
  3. 执行 `ros2 topic echo /cb_right_hand_control_cmd`，验证遥控脚本是否正在正常发送关节指令。

### Q4：机械手在静止时出现微小抖动或爬行？
* **解决**：在 [teleop-uart.py](file:///home/admi/projects/double-hand/teleop-uart.py) 中微调平滑与死区参数：
  - 左手 Inspire：增大 `INSPIRE_DEADZONE`（默认为 6，可调整为 8~10），或减小 `self.ema_alpha`（默认为 0.35，越小越平滑）；
  - 右手 Linker：减小 `self.ema_alpha`（默认为 0.8，可调整为 0.5~0.6）。
