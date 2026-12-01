# SlimeVR 追踪器「连接超时」跳变（USB / 外设干扰）

更新：2026-11-20。状态：**已定位**（外设拔除对照确认；同日另见左腕掉线个案）。

## 现象

- SlimeVR GUI 刚连上追踪器时显示「已连接」。
- **穿戴 / 晃动某一颗**时，仅该追踪器在「已连接」与「连接超时」之间快速跳变；未晃动的追踪器保持「已连接」。
- 遥操时触发动捕掉线（`vmc_receiver` STALE / mocap 报警）→ 机械臂停止跟随。
- 曾怀疑 11 月 11 日之后开发上位机时改坏了 SlimeVR Server 超时逻辑。
- **同日个案（已修好）**：`run_vmc_real.sh` 下 home 时左腕正常，一开遥操左腕下垂，像 J6/J7 无力；见下文「左腕追踪器掉线 → 遥操腕下垂」。

## 结论（一句话）

**主因是 USB / 总线侧干扰（硬件环境），不是上位机改坏了超时逻辑。**  
软件只是按既有规则把「约 2 s 收不到该追踪器旋转包」显示成「连接超时」。

2026-11-20 真机对照：**拔掉两只手、相机、雷达等其它传感器后，跳变消失，连接稳定。**

## 机制（软件如何把丢包显示成超时）

硬件：8× 无线 IMU → SlimeNRF USB 接收器（`1209:7690`，HID）→ Server。

HID 追踪器在 Server 里以 `usesSleep = true` 注册；主循环若约 **2 s**（`TIMEOUT_MS`）收不到该追踪器旋转包，则标为 `TrackerStatus.TIMED_OUT`，GUI 译为「连接超时」。包恢复后变回「已连接」。

因此：

- **单颗**跟晃动绑定跳变 → 该节点到接收器的无线包断了（或接收器一时处理不过来），不是整根接收器 USB 整机掉线（整机掉线会全员一起断）。
- 与「改了肘角约束 / HumanSkeleton」无关；那只影响骨架幅度，不碰连接状态。

相关代码（未因 station 开发改超时阈值）：

- `SlimeVR-Server-main/server/core/.../hid/HIDCommon.kt`（`usesSleep = true`）
- `SlimeVR-Server-main/server/core/.../Tracker.kt`（`TIMEOUT_MS = 2000`）

## 排查过程摘要

| 步骤 | 结果 |
| --- | --- |
| 对照 11/11 之后 Server Kotlin | 超时相关逻辑无回归；`Main.kt` 与导入版一致（stdin 不退出，与超时无关） |
| station 侧 | 只负责起 Server、查 `vrconfig`、SolarXR 读骨骼、发 reset，不改 tracker 超时 |
| 当日 Server 日志 RawIMU | 右大臂等冻结采样比例明显高于胸口；左手 `E7B0D24861D8` 几乎无姿态数据（另案） |
| 加重因素（非根因） | 本地仍开着 `debugDumpRawImu = true`；VMC 开着但 `39539` 无人听时刷 `PortUnreachableException` |
| **外设拔除对照** | 拔掉双手 / 相机 / 雷达后 **正常** → 定因 USB / 外设共总线干扰 |

本机 USB 拓扑备忘（排查当日）：SlimeNRF 与手套用 CH340 等设备同在 **Bus 001**；相机等多在 Bus 002。操作说明书已约定主板口 **1-4 留给 SlimeNRF**，手不要占该口（见 `STATION_操作说明书.md` §14.1）。

## 根因分层

| 层 | 角色 |
| --- | --- |
| **硬件 / USB 环境（根因）** | 双手串口适配器、相机、雷达等与 SlimeNRF 共机或共总线时，晃动场景下更容易出现单追踪器丢包 → GUI 超时跳变 |
| **软件（表现）** | 2 s 无旋转包 → `TIMED_OUT` → GUI「连接超时」→ 动捕监控掉线 → 遥操停 |
| **非原因** | station 上位机开发引入的 Server 超时逻辑回归 |

「以前不明显」更可能是：接线 / 口位 / 同时在线外设组合不同，或未在「边晃边盯 GUI」下复现；不是超时阈值被改短。

## 处置与规避

1. **优先**：SlimeNRF 直插约定口（主板 **1-4**），手套 CH340 / 因时手等不要挤占该口或劣质 Hub 与接收器抢电。
2. 遥操前尽量保证 USB 树稳定；若再出现单颗超时跳变，先减外设或换口做对照（本记录已验证减外设有效）。
3. 可选减负（非必须）：关掉 Server 里 `debugDumpRawImu`；先起 `vmc_receiver` 再开 VMC，避免 `PortUnreachable` 刷屏。
4. 左手 `E7B0D24861D8` 无姿态数据需单独查电量 / 配对，与本次「拔外设后全身稳定」可分开跟踪。
5. 遥操前看 GUI：各部位（尤其 **Left Hand / 左腕**）为「已连接」且动手腕时姿态在动；掉线后必须 **重连 + 重新 Full / Mounting reset**，再 `start`。

## 左腕追踪器掉线 → 遥操腕下垂（2026-11-20，已修好）

### 现象

- Home / STOP：`/left/arm_target_q` 与 `/left/joint_states` 的 J6/J7 ≈ 0，腕部姿态正常（电机能保持）。
- 一发 `start`：左腕垂下，像 6、7 关节没力矩。
- `/slimevr/joint_states_raw` 的 `left_wrist_pitch_joint` **一直约 ±1.57 rad（±90° 限位）**，人手怎么摆都不跟。
- 翻「左手」那颗物理追踪器：左臂 7 关节 raw **不变**；翻左大臂追踪器时腕角反而大变。

### 包对照（`vmc_tracker` 本机）

| 包 | 操作 | `/slimevr/bone/LeftHand` | 左腕 raw |
| --- | --- | --- | --- |
| `vmc_20261120_113543` | 其它不动，翻左手追踪器 | 相对起始 ≤ **0.1°**（冻住） | J7 钉在 **−90°**；七轴几乎不动 |
| `vmc_20261120_113622` | 其它不动，翻左大臂追踪器 | 与 Upper/Lower 一起转 ~180°；大量 `LeftHand`/`LeftLowerArm` STALE | J7 约 **81%** 时间贴 ±90° |

静止帧重跑腕解：`LeftHand` 相对 `LeftLowerArm` 的 `hand_delta` ≈ **105°** → `q7` 顶死 −90°。  
STOP 时命令仍保持 home；`start` 后曲线追 raw → 机械臂把腕压到下垂。

### 结论

| 层 | 说明 |
| --- | --- |
| **根因** | **左腕（Left Hand）追踪器自己掉线**，VMC 的 `LeftHand` 骨不再被那颗追踪器更新 |
| **软件表现** | 腕映射仍用过期 / 错误的手姿态 → J7 限位；开遥操后跟随该错误目标（**不是** `arm_bridge` / 阻抗 / J6J7 电机故障） |
| **为何像「跟大臂」** | 大臂动时 SlimeVR 臂链带着 Lower/Hand 转（并 STALE），腕角被拖动；左手追踪器本身未进 `LeftHand` |
| **修复** | 追踪器 **重新连接** 后 **重新标定**（部位确认 → Full reset → Mounting reset）→ 正常 |

### 以后怎么一眼区分

1. Home 能撑住、只有 `start` 后垂 → 先查动捕 / raw，不要先怀疑腕部电机。  
2. `ros2 topic echo /slimevr/bone/LeftHand`：翻左手追踪器时 orientation **必须变**；不动 = 掉线或部位未绑到 `LeftHand`。  
3. 伸直腕时 raw 的 `left_wrist_roll/pitch` 应接近 0；长期钉在 ±90° = 手骨输入坏了。

## 复现 / 回归对照

1. 插齐手、相机、雷达 + SlimeVR，晃右大臂 → 易见该追踪器超时跳变。  
2. 拔掉双手 / 相机 / 雷达，仅保留 SlimeNRF + 追踪器，再晃 → **应不再跳变**（2026-11-20 已确认）。  
3. 左腕下垂个案：GUI 确认 Left Hand 已连接且 `/slimevr/bone/LeftHand` 随手动；raw 腕角不再钉死 ±90° 后再 `start`。

## 相关文档

- 操作速查：`STATION_操作说明书.md` §14（常见问题）、§14.1（Linker / SlimeNRF 口位）
- 设计与修订：`STATION_DESIGN.md`
- 既有 USB / 串口踩坑（手套误选接收器口等）：历史排查对话与 §14.1
- 腕映射与 home：`vmc_receiver.py`（`WRIST_*`、`Q_SAFE_RAD`）；真机 launch：`run_vmc_real.sh` / `teleop_vmc_real.launch.py`
