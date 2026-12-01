# Inspire Hand ROS 2 Workspace

本项目是一个基于 ROS 2 的 Inspire（因时）灵巧手控制工作空间，主要用于灵巧手的串口通信控制以及基于数据手套的实时遥操控制。

## 📖 项目概况

本项目包含以下三个主要 ROS 2 功能包：
- `inspire_hand`: 核心功能包，包含灵巧手的节点控制逻辑，以及基于数据手套的交互式遥操 Python 控制脚本（`teleop.py`）。
- `serial`: 用于与底层硬件（灵巧手、传感器手套等）进行串口通信的底层依赖包。
- `service_interfaces`: 自定义 ROS 2 服务接口，用于查询灵巧手的电流、温度、错误状态，及下发设置指令。

**核心亮点**：
- 支持 **数据手套遥操控制灵巧手** 的一站式解决方案。
- 自带终端引导向导，支持串口动态识别和硬件边界防呆校准，提供平滑滤波保证控制稳定。

---

## 🛠️ 环境搭建

### 1. 系统要求
- 操作系统：Ubuntu (测试支持主流版本)
- ROS 框架：ROS 2 
- 编程语言：Python 3 / C++17

### 2. 依赖安装
首先，确保您已经安装了 ROS 2 的基础构建工具（如 `colcon`）以及 Python 开发环境。
遥操脚本 `teleop.py` 需要用到 `pyserial` 库以实现与终端交互及数据读取：

```bash
# 使用 pip 安装
pip3 install pyserial

# 或使用系统包管理器安装
sudo apt update
sudo apt install python3-serial
```

### 3. 编译工作空间
在项目根目录下编译整个 ROS 2 工作空间：

```bash
# 1. 进入工作空间
cd /home/admi/projects/inspire_hand_485_ros2

# 2. 清理旧缓存（可选）并编译
rm -rf build install log
colcon build

# 3. 刷新环境变量
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

*(💡 建议：可将 `source /home/admi/projects/inspire_hand_485_ros2/install/setup.bash` 加入到您的 `~/.bashrc` 中，避免每次新开终端都要执行。)*

---

## 🚀 运行启动步骤

### 1. 硬件准备与串口权限配置
使用前请确保：
- 数据手套 和 Inspire 灵巧手 均已通过 USB 转串口模块接入电脑。
- 如果提示“Permission denied”，请为相关串口赋予读写权限：

```bash
# 临时赋权
sudo chmod 777 /dev/ttyUSB*

# 或将当前用户永久加入串口用户组 (需重启生效)
sudo usermod -aG dialout $USER
```

### 2. 启动遥操节点
加载好环境变量后，使用 ROS 2 标准指令直接启动遥控交互程序：

```bash
ros2 run inspire_hand teleop.py
```

### 3. 按引导交互与标定
脚本启动后为终端交互模式，请按提示操作：
1. **选择串口**：程序会扫描电脑上的可用串口，请按数字序号分别选择【遥操手套】与【Inspire灵巧手】对应的串口。
2. **标定模式**：
   - 输入 `c`（全局标定）：首次佩戴或更换使用者时，系统会引导您做出“摊平”、“握拳”及“大拇指侧摆”等动作，以记录您手部的弯曲物理极值。
   - 输入 `t`（拇指标定）：仅针对大拇指重新进行物理标定。
   - `直接回车`：直接加载上次保存在本地的 `hand_calibration.json` 参数文件。
3. **开始同步**：标定参数下发完毕后，程序将开始实时低延迟下发控制指令。此时，手套的动作将直接一对一映射给 Inspire 灵巧手！

*(提示：要结束遥控，请在终端按 `Ctrl+C`，程序会自动下发安全停止命令并断开设备。)*

---

## 📂 目录结构概述

```text
inspire_hand_485_ros2/
├── inspire_hand/           # 灵巧手控制与操作上层包
│   ├── src/                # C++ 节点实现 (Poor.cpp, Hand_control.cpp)
│   └── scripts/            # Python 脚本资源 
|       └── teleop.py       # 有线-不带力反馈遥操
|       └── teleop-wifi.py  # 无线-不带力反馈遥操
|       └── teleop-pifu.py  # 有线-带力反馈遥操
├── serial/                 # 底层串口收发驱动包
├── service_interfaces/     # ROS 2 SRV / MSG 接口定义包
└── README.md               # 本文档
```
