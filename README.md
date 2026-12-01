# data_collection-station

数采 + 遥操系统工程快照（含 station 上位机）。

## 目录结构

为避免与仓库内其他项目互相覆盖，本仓库按来源目录拆成两个顶层工程：

| 路径 | 说明 |
|------|------|
| `vmc_tracker/` | VMC/SlimeVR 动捕、station 上位机、数采与遥操主工程 |
| `projects/` | 设备 bringup、灵巧手遥操、相机/雷达等 ROS2 相关工程（对应本机 `/home/guoen/projects`） |

## 快速入口

- Station 设计与操作说明：`vmc_tracker/STATION_DESIGN.md`、`vmc_tracker/STATION_操作说明书.md`
- Station 启动脚本：`vmc_tracker/station.sh`、`vmc_tracker/run_vmc_devices.sh`
- 灵巧手遥操：`projects/1/teleop-udp.py`、`projects/1/teleop-uart.py`
- 全设备 bringup：`projects/bringup_all_devices.launch.py`

## 说明

- 已排除 `build/`、`install/`、`log/`、`node_modules/`、`.venv/` 等编译/依赖产物。
- 嵌套 git 仓库以普通文件形式纳入，避免子模块冲突。
