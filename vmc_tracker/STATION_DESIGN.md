# 采集与遥操一体化上位机（station）设计文档

更新：2026-11-20。状态：P0–P3 已实现（`station/`、`station.sh`），待真机验收。因时手实测回读仍推迟。界面显示名「数据采集系统」（包名 / 目录仍为 `station`）。手套工程根目录现为 `/home/guoen/projects/1`（见 16.8）。

本文档规划把现有的启动脚本（`run_vmc_devices.sh`、`run_vmc_real.sh`、`record_bag.sh`、`命令.txt` 里的手工步骤，以及手套项目 `/home/guoen/projects/1` 的 `run_web_ui.sh` / `run_teleop.sh`）合并成一个上位机系统，覆盖启动、自检、SlimeVR 标定、手套标定、遥操、数据采集和可视化。

标「已核实」的条目按本机源码或配置确认过；标「待实测」的需要上真机验证后定稿；标「待确认」的需要使用者给出信息。

修订记录：

| 日期 | 内容 |
| --- | --- |
| 2026-11-12 | 初稿 |
| 2026-11-13 | 新增遥操手套与灵巧手模块（第 8 节）；因时手、灵心巧手改为随手套启动；确认因时手装左臂、Linker 装右臂，手套 UDP 和 UART 都支持；SlimeVR 标定姿势维持现状，T 姿胸部问题改为后续评估；导出格式定为 MCAP + `episode.json`；新增录制话题清单（第 12 节） |
| 2026-11-13 | P0 实现。与原计划的差异见 16.1 |
| 2026-11-13 | P1 实现；udev 固定名补上（P0 推迟项）。与原计划的差异见 16.2；第 2、4–15 节按实现同步 |
| 2026-11-13 | SlimeVR 标定 reset 前改为「5 s 摆姿势 → 连续 3 s 保持不动（偏离 ≤ 8°）」，不再用逐帧角速度判静止（7.3） |
| 2026-11-13 | 修 T 姿检查误报：reset 发出后加「继续保持、确认」段，T 姿要求手臂抬平才开始计时，T 姿检查拆成水平朝向和仰角（7.3、7.4） |
| 2026-11-13 | P2 实现（`recorder` 模块、录制预设、录制页）。与原计划的差异见 16.3；第 4、10–15 节按实现同步 |
| 2026-11-16 | SlimeVR 完整标定改为只做两步 reset（与官方一致），生效检查归档；P3：`viz`、参数面板、`analyze_vmc_bag` 集成、外参可编辑静态 TF。见 16.4 |
| 2026-11-18 | 真机排查：Linker udev 口位按当前接线定为 `1-4`；ARM_LOST 默认关掉「数值冻值」误报（静止 / 收包抖动）。见 8.2、9.3、16.2、16.5 |
| 2026-11-18 | 手套遥操改为按手独立：连上哪只手套哪只手跟；因时手串口未插不再挡启动（`odev:`）。见 5、8.2.1、8.3、8.7、16.5 |
| 2026-11-19 | Linker udev 口位改为 `1-2`（主板 `1-4` 现为 SlimeNRF）；因时手 Hub 口改为 `1-3.4`。见 8.2、16.7 |
| 2026-11-19 | 界面显示名改为「数据采集系统」并做科技风外观；火柴人改在 NiceGUI 可旋转 3D 预览（Foxglove 默认隐藏 markers）；两腕 RealSense 驱动关 RGB、开双路红外。见 3、7.1、10.1、12、13、16.6 |
| 2026-11-19 | 手套工程：旧 `double-hand-web` 已删 → 短暂不完整 `glove_teleop` → 整仓重导入 `/home/guoen/projects/1`；station 配置 / 文档路径同步；`/glove/*/adc|status`（`GloveRawPublisher`）在新工程脚本恢复；udev 两手口位与 8.2 / 16.7 一致（已装规则核对）。见 1.3、4.5、8、14.1、16.7、16.8 |
| 2026-11-20 | 真机：晃追踪器时 GUI「已连接/连接超时」跳变；拔掉双手/相机/雷达后消失。定因 USB/外设干扰致单追踪器丢包（非 Server 超时逻辑回归）。见 `station/docs/slimevr_tracker_timeout_usb_interference.md`、操作说明书 §14 |

---

## 0. 目标与原则

### 0.1 目标

- 一个入口（`./station.sh`）拉起全部服务，不再手开多个终端。
- 启动前自检设备、串口和端口，问题在启动前暴露。
- SlimeVR 标定由上位机引导完成（与官方一致：I 姿 Full + T 姿 Mounting）；可选「仅验证」跑动态检查。
- 遥操手套的启动和标定由上位机引导完成，两只灵巧手随手套启动，手的模型在 Foxglove 里实时动。
- 遥操有互锁：没标定、没对齐、急停后未恢复时，不允许进 RUN。
- 数据按「一段演示」采集，录哪些传感器可以选，每段带元数据；格式为 MCAP + `episode.json`。
- 显示哪些传感器也可以选。

### 0.2 原则

1. **上位机不进实时控制环。** 机械臂 500 Hz 控制仍由 `vmc_receiver.py` 和 `arm_bridge` 完成；灵巧手仍由手套遥操脚本和 Linker 驱动完成。上位机挂了不影响控制，只是失去启停和录制。
2. **硬件急停是唯一可靠的急停。** 软件里的 STOP 只是「停止跟随」。本机的硬件急停直接切断机械臂电源（第 9 节）。
3. **后端解耦。** 核心层不依赖 ROS，也不依赖界面；功能模块之间不直接 import；对外只有一个 API；界面只是 API 的一个客户端。
4. **设备差异写在配置里。** 增减或更换传感器、串口、手套 ID 只改 YAML，不改代码。
5. **对现有代码的改动尽量小，且向后兼容。** 现有 `.sh`、launch 文件、手套项目保留，作为后备启动方式。

---

## 1. 现状（已核实）

### 1.1 手工流程

```text
终端 1  cd SlimeVR-Server-main && env -u http_proxy ... ./gradlew :server:desktop:run --no-daemon
终端 2  cd SlimeVR-Server-main && pnpm gui        （分配部位、Full reset、Mounting reset）
终端 3  ./run_vmc_devices.sh [参数]              （臂、因时手、相机、雷达、foxglove_bridge、urdf_asset_server）
终端 4  ros2 topic pub --once /slimevr/teleop_cmd std_msgs/msg/String "{data: start|stop|home}"
终端 5  ./record_bag.sh
终端 6  cd ~/projects/1 && ./run_web_ui.sh   （手套 Web UI :5000，再由它开 gnome-terminal 起 Linker 驱动和手套遥操）
另开    Foxglove Studio 3.0.0（/usr/bin/foxglove-studio）
```

### 1.2 SlimeVR 实际生效的配置

`gradlew :server:desktop:run` 的工作目录是 `server/desktop`，实际读写的配置是：

```text
/home/guoen/vmc_tracker/SlimeVR-Server-main/server/desktop/vrconfig.yml
```

而不是 `INTERFACES.md` §1.2 写的 `~/.config/dev.slimevr.SlimeVR/vrconfig.yml`（那份是 09-28 的旧文件，`mode: BACK`、`vmc.enabled: false`）。当前生效值：

| 项 | 值 | 含义 |
| --- | --- | --- |
| `resetsConfig.mode` | `TPOSE_UP` | Full reset 用 I 姿（臂下垂）；Mounting reset 用 T 姿（臂侧平举） |
| `skeleton...enforceConstraints` | `false` | 已关约束 |
| `vmc.enabled` / `portOut` / `address` | `true` / 39539 / 127.0.0.1 | VMC 已开 |
| `trackers.*.designation` | chest、waist、左右 upper_arm / lower_arm / hand | 8 个部位已分配 |
| `resetsConfig.fullResetDelay` / `mountingResetDelay` | 3.0 / 3.0 | 只作用于 GUI 和快捷键；WebSocket 动作不走这个延时（见 6.2） |

`TPOSE_UP` 的语义来自 `ResetsConfig.kt` 和 `TrackerResetsHandler.kt`：

- `resetFull`：只有 `TPOSE_DOWN` 才加 `tposeDownFix`，所以 `TPOSE_UP` 下 Full reset 的参考姿势是 **I 姿**。
- `resetMounting`：`TPOSE_UP` 下左臂追踪器的 yaw 加 +90°、右臂 −90°，参考姿势是**双臂侧平举的 T 姿**。

### 1.3 遥操手套与灵巧手（`/home/guoen/projects/1`）

工程根目录现为 `/home/guoen/projects/1`（旧 `double-hand-web` 已删；迁移说明见 16.8）。目录内含遥操脚本、标定 JSON、`linker-hand/`（含 `linker_hand_ros2_sdk/install`）、`inspire_hand_485_ros2/`（含左手 URDF）、`web_ui/`、`run_teleop.sh` / `run_web_ui.sh`。

| 项 | 现状 |
| --- | --- |
| 手套 | STM32，20 路 ADC，52 字节定长帧（`0x55 0xAA` 帧头、`dev_id`、`frame_seq`、`timestamp_ms`、20 × uint16、CRC16/CCITT）。UDP 模式：主机监听 `0.0.0.0:8080`，按 `dev_id` 分左右（默认左 = 1、右 = 2）；另有 UART 模式 |
| 遥操主程序 | `teleop-udp.py`（UDP）/ `teleop-uart.py`（串口），`--auto-start` 跳过菜单直接用已有标定启动。station 经 `paths.glove_project` 以该目录为 `cwd` 拉起；另发 `/glove/<left|right>/adc` 与 `/glove/*/status`（8.6，`GloveRawPublisher`） |
| 「左手」通道：因时 Inspire（6 电缸，0–1000） | **遥操脚本自己打开串口直驱**（`--left-hand-port`；脚本默认 `/dev/ttyUSB1`，**station 传 `/dev/hand_inspire`**），约 45 Hz，死区 6、EMA / 平滑（工程内 `motion_smooth`），500 ms 心跳重发。同时把下发值发到 `/cb_left_hand_control_cmd`（`JointState`，`actuator_0..5`，0–1000） |
| 「右手」通道：灵心巧手 Linker L6（6 DOF，0–255） | 遥操脚本发 `/cb_right_hand_control_cmd`（`JointState`，`joint0..5`，30 Hz）；Linker 驱动节点（`linker_hand_ros2_sdk`，Modbus RTU）订阅它控制真手，并发布实测 `/cb_right_hand_state`、`/cb_right_hand_info`。station 的 `linker_driver` 用 `-p modbus:=/dev/hand_linker`，不改 launch 文件 |
| Linker 驱动参数 | 节点声明 `hand_type`、`hand_joint`、`is_touch`、`can`、`modbus` 参数。手套旧 Web UI 仍可能用 `sed` 改 launch；**station 不用 Web UI**，串口只走参数 |
| 手套标定 | 四步：手掌伸直、握拳、手指并拢（侧摆内收）、手指张开（侧摆外展），每步取 50 帧均值；可选拇指精细标定。`i % 4 == 0` 的通道是侧摆（min = 并拢、max = 张开），其余是屈伸（min = 伸直、max = 握拳）。文件格式 `{"calib_min", "calib_max", "calib_straight"}`，各 20 个数 |
| 标定文件查找 | 脚本按相对路径候选列表找第一个存在的（左：`hand_calibration_udp_left.json` 优先；右：`hand_calibration_udp_right.json` 优先），**依赖当前工作目录**；`--calib-left/--calib-right` 指定的文件不存在时**静默回退**。station 在 `hands.yaml` 写绝对路径并传给脚本，避免 cwd 歧义 |
| Web UI（`web_ui/app.py`，Flask :5000） | 用 `gnome-terminal` 开子进程、`pkill -f` 按名字杀进程；标定时先 `pkill teleop-udp.py` 腾出 8080。**不与 station 同时运行** |

当前在用的两份标定文件（工程根下 `hand_calibration_udp_left.json`、`..._right.json`）各通道行程都正常（拇指侧摆 128–167，其余 224–1454 ADC），没有死通道。

### 1.4 主要缺口

| 缺口 | 影响 |
| --- | --- |
| 无启动前自检 | 设备缺失、端口占用、共享内存残留要到启动失败才知道 |
| 启动顺序靠固定延时（3.5 / 4.5 / 5.5 s） | 慢的设备没起来，后面的已经开始依赖它 |
| 标定与遥操无互锁 | RUN 中做 reset，骨骼跳变 0.2 s 后被 `MocapMonitor` 认作新基准，臂跟着跳 |
| 标定是否生效只能凭感觉 | Mounting 方向错了要到遥操时才发现 |
| 因时手被两边重复启动 | `bringup_vmc_devices.launch.py` 起 `Hand_control`（串口硬编码 `/dev/ttyUSB0`），手套遥操也直开因时手串口，两者抢同一个设备 |
| 因时手安装位置写错 | 实物装在左臂；bringup 按右手型号挂在右臂 `right_hand_Link` 上 |
| `ttyUSB` 编号不稳定 | `Hand_control` 写死 `ttyUSB0`；手套项目默认因时 `ttyUSB1`、Linker `ttyUSB0`（README 写 `ttyUSB3`）；插拔顺序一变就错 |
| 手套模式下没有因时手实测和 URDF 话题 | 遥操脚本独占串口，`Hand_state` 起不来，`/inspire_hand/*` 全部消失；只剩 `/cb_left_hand_control_cmd`（命令值） |
| 手套原始数据没有进 ROS | 录不到操作员的手指输入（ADC），只能录映射后的命令 |
| 录包缺手、相机、报警，无元数据 | 不能直接用于模仿学习 |
| `teleop_state` 只在变化时发一次 | 后启动的界面拿不到当前状态 |
| 急停（断电）后软件无感知 | 恢复上电时存在跳变风险（第 9 节） |

---

## 2. 总体架构

```text
┌──────────── 操作员 ────────────┐
│  数据采集系统（NiceGUI 浏览器） │   Foxglove Studio（臂 / 手 / 雷达 / 相机）
│  · 启停标定录制 · 火柴人 3D    │
└───────┬────────────────────────┘          │
        │ HTTP REST + WebSocket             │ ws://127.0.0.1:8765
┌───────▼──────────────────────────┐        │
│ station 后端（Python，一个进程） │        │
│  api/      对外唯一接口          │        │
│  core/     配置·事件·模块·进程·互锁│        │
│  modules/  ros_gateway · sensors · health · slimevr · skeleton ·
│            calibration · glove · teleop · recorder · viz
└───┬───────────────┬──────────────┘        │
    │ 子进程        │ ws://127.0.0.1:21110   │
    ▼               ▼                        │
 ros2 launch …   SlimeVR Server ─VMC/OSC 39539→ vmc_receiver → arm_bridge → 天机控制器
 rosbag 录制                                   foxglove_bridge ◄────────────┘
 /viz 转发                                     urdf_asset_server :8799
 手套遥操 teleop-udp.py / teleop-uart.py ◄─UDP 8080 或串口─ 手套 ×2
   ├─串口→ 因时手（左臂）
   └─/cb_right_hand_control_cmd→ Linker 驱动 ─Modbus→ 灵心巧手（右臂）
 hands_viz 服务：hand_state_adapter → 两只手的 joint_states → robot_state_publisher ×2 → /tf
 后端自己（经 ros_gateway）：火柴人 MarkerArray + /tf（录制 / 回放用；Foxglove 默认不显示）、
                           对照箭头、标定期望方向、手套标定预览；API /api/skeleton/bones 供界面 3D
```

端口与独占资源：

| 资源 | 用途 |
| --- | --- |
| TCP 8790 | 数据采集系统后端 API（REST + WebSocket） |
| TCP 8791 | NiceGUI 控制面板（显示名「数据采集系统」） |
| TCP 8765 | `foxglove_bridge`（已有） |
| TCP 8799 | `urdf_asset_server.py`（已有） |
| TCP 21110 | SlimeVR WebSocket（SolarXR + JSON 动作） |
| UDP 39539 | VMC/OSC → `vmc_receiver.py`（已有） |
| UDP 8080 | 手套 → `teleop-udp.py`（只能一个进程监听） |
| `/dev/hand_inspire`、`/dev/hand_linker` | 灵巧手串口（udev 按物理 USB 口建的固定名，见 8.2）。`hand_linker` 是 `linker_driver` 硬依赖；`hand_inspire` 对 `glove_teleop` 为可选（`odev:`，未插不挡启动，见 8.3） |
| `/dev/glove_left`、`/dev/glove_right` | 手套串口，UART 模式用（计划用 udev 固定名；手套串口还没接，规则未写，`hands.yaml` 暂写 `ttyUSBx`） |
| TCP 5000 | 手套项目旧 Web UI。**不与 station 同时运行**：它的 `pkill -f teleop-udp.py` 会杀掉 station 拉起的进程 |

除 UDP 8080（手套从网络发来，必须绑 `0.0.0.0`）外，全部只绑 127.0.0.1。

---

## 3. 界面：NiceGUI 控制 + Foxglove 显示

界面窗口标题与顶栏品牌为「数据采集系统」（代码包 / 目录 / CLI 入口仍用 `station`，避免大规模重命名）。外观为深色科技风（网格底、青色高亮面板），实现在 `station/ui/app.py` 的 CSS。

### 3.1 分工

| | NiceGUI「数据采集系统」 | Foxglove Studio |
| --- | --- | --- |
| 内容 | 启停、自检结果、SlimeVR 标定向导、手套标定向导、遥操按钮、录制、传感器选择矩阵、日志、手指数值条；**可旋转 3D 火柴人预览**（标签页上方常显） | 3D（双臂、两只灵巧手、雷达、IK 目标、两肩对照箭头；**默认不显示火柴人**）、相机画面、关节曲线 |
| 数据来源 | station API（含 `GET /api/skeleton/bones`） | ROS 话题（经 `foxglove_bridge`） |
| 挂了的影响 | 失去控制入口；后端按心跳超时发 `stop`（可配） | 只是看不到画面，控制不受影响 |

两个窗口并排放。Foxglove 布局文件放在仓库里（`station/config/foxglove/station_layout.json`），首次在 Foxglove 里导入一次；布局改了要重新导入。

### 3.2 以后换界面的成本

界面层只做两件事：调 API、显示 API 推来的状态。业务逻辑（互锁、标定判定、录制流程）全部在后端。因此：

- 换成 React 网页或 Foxglove 扩展面板：只重写 `station/ui/`，后端和配置不动。
- API 用 pydantic 定义数据结构，FastAPI 自动生成 OpenAPI 文档（`http://127.0.0.1:8790/docs`），新界面照着接即可。
- 约束：**不允许在 `ui/` 里写业务判断**。代码评审时以此为准。

---

## 4. 后端：解耦设计

### 4.1 分层

```text
station/
  core/                 只依赖 Python 标准库 + pydantic + pyyaml
    config.py           加载、校验、合并 YAML（含配置预设）
    bus.py              进程内事件总线（asyncio，发布 / 订阅，事件带类型）
    registry.py         模块注册、按依赖排序启动、能力查询
    supervisor.py       子进程管理（第 5 节）
    interlock.py        互锁（4.4）
    env.py              组装 ROS 环境（4.5）
  modules/<name>/
    module.yaml         名字、依赖的模块、互锁条件、事件、提供的动作和能力
    __init__.py         实现 Module 接口
  api/                  FastAPI：REST 动作 + WebSocket 状态流
  ui/                   NiceGUI，只调用 api
  nodes/                station 自带的 ROS 节点和共用换算（手状态转换、手 URDF 处理）
  launch/               hands_viz.launch.py
  third_party/          solarxr_py（flatc 生成，入库）
  config/               station.yaml、sensors.yaml、hands.yaml、profiles/、poses/、foxglove/、udev/
```

### 4.2 模块接口

```python
class Module:
    name: str
    async def start(self, ctx: Context) -> None: ...     # ctx 提供 bus、config、registry、supervisor、interlock
    async def stop(self) -> None: ...
    def status(self) -> BaseModel: ...                    # 推给 API 的状态快照
    def actions(self) -> dict[str, Callable]: ...         # 暴露给 API 的动作，如 "glove.calibrate"
```

规则：

- 模块之间**不直接 import**。要通知别人就发事件（`calibration.finished`、`calibration.invalidated`、`glove.calibrated`、`glove.dropout`、`arm.lost`、`arm.recovered`、`slimevr.reset_seen`、`sensor.rate_low`）；要用别人的能力就通过 `registry` 查（如 `skeleton.snapshot`、`slimevr.server_session`）。纯计算的函数（如 `skeleton/geometry.py`）可以被别的模块 import，它们不持有状态。
- **只有 `ros_gateway` 模块 import rclpy。** 它在独立线程里 spin，提供「订阅并回调到 asyncio」「发布（字段字典或现成的消息对象）」「按类型名取消息类」「话题频率统计」「调用服务」几个能力。要发嵌套消息（MarkerArray、TFMessage）的模块用 `ros.message` 取类构造，自己不 import ROS 包。
- 重活（录包、图像转发、手套遥操、手状态转换）放子进程，不进后端主进程。

### 4.3 模块清单

| 模块 | 职责 | 依赖 |
| --- | --- | --- |
| `ros_gateway` | ROS 订阅、发布、服务调用、频率统计 | — |
| `sensors` | 读 `sensors.yaml`；维护每个传感器「启用 / 显示 / 录制」的选择；按「启用」驱动 supervisor | supervisor |
| `health` | 启动前自检；运行中话题频率、报警监测 | ros_gateway、sensors |
| `slimevr` | 拉起 SlimeVR Server；发 reset 动作；读 `vrconfig.yml` 做配置检查；提供 Server 进程身份 | — |
| `skeleton` | 订阅 SolarXR 骨骼数据，发布火柴人和两层对照箭头到 ROS（7.1、7.2）；提供 `skeleton.ui_bones` 给界面 3D；转发 SlimeVR 广播的 reset 通知 | ros_gateway |
| `calibration` | SlimeVR 标定向导、验证判定、标定记录、`calib.*` 互锁 | slimevr、skeleton、teleop |
| `glove` | 手套遥操、Linker 驱动、手的可视化（`hands_viz` 服务）、手套标定向导、掉线监测（第 8 节） | ros_gateway |
| `teleop` | 机械臂 RUN / STOP / HOME / 重新对齐；臂状态监测；断电检测与恢复（第 9 节） | ros_gateway |
| `recorder` | 按演示录制、元数据、质检（第 11 节） | sensors、ros_gateway |
| `viz` | 按「显示」选择开 `/viz/*` 转发；Foxglove 布局（P3） | sensors、supervisor |

（supervisor、interlock 是 core 的一部分，所有模块经 `ctx` 都能用，不算模块依赖。）

### 4.4 互锁

`interlock` 是一个条件表。各模块登记自己的条件并随时更新真假；动作发起方只问「某动作允许吗」，拿到 `(允许?, 不满足的条件列表)`。

| 条件 | 登记者 | 用于 |
| --- | --- | --- |
| `arm.link_ok` 两臂反馈新鲜 | teleop | arm.run、arm.home、arm.reseed |
| `arm.seeded` 已与实测对齐 | teleop | arm.run、arm.home |
| `arm.not_estopped` 未处于急停 / 断电状态（检测到 ARM_LOST 后为假，「恢复」完成后为真，9.4） | teleop | arm.run、arm.home |
| `mocap.ok` 动捕无 STALE（只有手坏了的 wrist-hold 算正常） | health | arm.run |
| `calib.validated` 本次 SlimeVR 标定已验证通过（失效规则见 7.3） | calibration | arm.run |
| `calib.not_running` 当前不在 SlimeVR 标定流程中 | calibration | arm.run |
| `glove.not_calibrating` 当前不在手套标定流程中 | glove | arm.run（标定手套时操作员要做手势，手腕追踪器会带着臂动）、glove.start、glove.calibrate、calib.start |
| `arm.stopped` 机械臂处于 STOP / WAIT | teleop | glove.calibrate、slimevr.reset、calib.start、calib.reset_yaw、arm.reseed |
| `glove.calib_files_ok` 两只手的标定文件存在且通过检查 | glove | glove.start（避免 `--auto-start` 缺标定时卡在终端交互） |
| `rec.not_recording` 当前没有在录制 | recorder | glove.calibrate（会停手套遥操）、calib.start |
| `ui.heartbeat` 控制面板心跳正常（可配是否启用） | api | arm.run |

动作需要哪些条件写在 `station.yaml` 的 `interlock.rules`，新增条件不需要改发起方的代码。

### 4.5 ROS 环境

`core/env.py` 在后端启动时执行一次：

```bash
bash -c 'source /opt/ros/jazzy/setup.bash && source <各 ws>/install/local_setup.bash ... && env -0'
```

把结果作为所有 ROS 子进程的环境。工作空间列表写在 `station.yaml`，在现有五个之外加上 Linker SDK：`/home/guoen/projects/1/linker-hand/linker_hand_ros2_sdk/install`。

因时手有两份工作空间（`~/projects/inspire_hand_485_ros2` 和 `~/projects/1/inspire_hand_485_ros2`）。station 只 source 前者（bringup 关掉的那些节点都在里面）；左手型号 URDF 只在后者的源码目录里（没编译安装），station 按 `hands.yaml` 里的路径直接读（8.4），换算公式抄自前者的 `Hand_state.cpp`。手套遥操脚本直驱串口，不依赖任何一份。旧工程 `double-hand-web` 已删除，当前手套工程根目录为 `/home/guoen/projects/1`。

Python 依赖装进 `--system-site-packages` 的 venv（能用系统的 rclpy）：`fastapi`、`uvicorn`、`nicegui`、`pydantic`、`pyyaml`、`websockets`、`flatbuffers==22.10.26`、`pyserial`、`httpx`（见 `station/requirements.txt`）。`hands_viz` 等子进程用系统 python3，只依赖标准库、PyYAML 和 ROS。

---

## 5. 进程管理（supervisor）

每个服务在 `station.yaml` 里声明：

```yaml
services:
  slimevr_server:
    cmd: ["./gradlew", ":server:desktop:run", "--no-daemon"]
    cwd: /home/guoen/vmc_tracker/SlimeVR-Server-main
    env_unset: [http_proxy, https_proxy, HTTP_PROXY, HTTPS_PROXY, ALL_PROXY, all_proxy]
    ready: { tcp: 127.0.0.1:21110, timeout_s: 120 }
    exclusive: [port:21110, hidraw:1209:7690]
  arm_stack:
    cmd: ["ros2", "launch", "/home/guoen/vmc_tracker/bringup_vmc_devices.launch.py",
          "enable_inspire_hand:=false", "enable_inspire_hand_state:=false",
          "enable_inspire_hand_rviz:=false", "use_rviz:=false"]
    ros_env: true
    depends_on: [slimevr_server]
    ready: { topics_fresh: [/joint_states, /left/joint_states], timeout_s: 20 }
    exclusive: [shm:/var/tmp/AAA_shm, udp:4730, udp:39539]
    before_stop: teleop.stop_then_hold
  linker_driver:
    cmd: ["ros2", "run", "linker_hand_ros2_sdk", "linker_hand_sdk", "--ros-args",
          "-p", "hand_type:=right", "-p", "hand_joint:=L6", "-p", "is_touch:=false",
          "-p", "modbus:=/dev/hand_linker"]
    ros_env: true
    ready: { topics_fresh: [/cb_right_hand_state], timeout_s: 10 }
    exclusive: [dev:/dev/hand_linker]
  glove_teleop:                 # UDP 版；UART 版换脚本和手套参数，见 8.2.1
    cmd: ["python3", "teleop-udp.py", "--mode", "dual", "--auto-start",
          "--left-dev-id", "1", "--right-dev-id", "2",
          "--left-hand-port", "/dev/hand_inspire", "--linker-type", "L6",
          "--calib-left", "<绝对路径>", "--calib-right", "<绝对路径>"]
    cwd: /home/guoen/projects/1
    ros_env: true
    depends_on: [linker_driver]
    requires: [glove.calib_files_ok]
    ready: { topics_fresh: [/cb_right_hand_control_cmd, /cb_left_hand_control_cmd], timeout_s: 10 }
    exclusive: [udp:8080, odev:/dev/hand_inspire]   # 因时手串口可选：未插放行（8.3）
  hands_viz:                    # 两只手的模型（8.4），P1 新增
    cmd: ["ros2", "launch", "<repo>/station/launch/hands_viz.launch.py",
          "hands_yaml:=<repo>/station/config/hands.yaml"]
    ros_env: true
    ready: { topics_fresh: [/inspire_hand/joint_states, /linker_hand/joint_states], timeout_s: 15 }
```

（以上是示意；实际配置见 `station/config/station.yaml`，路径用 `${paths.repo}` 之类的引用，串口用 `${hands.linker.serial}` 从 `hands.yaml` 取。）

（Linker 驱动的可执行名 `linker_hand_sdk` 已核实：`setup.py` 的 `console_scripts`，与 `linker_hand.launch.py` 一致。串口通过 `-p modbus:=` 传入，不再用 `sed` 改 launch 文件。）

- **就绪判断**：端口可连、话题开始以预期频率发布、文件出现等，替代固定延时。
- **进程组**：每个服务 `start_new_session=True`，停止时对整个进程组依次发 SIGINT → SIGTERM → SIGKILL（各等几秒）。不用 `pkill -f` 按名字杀。
- **独占资源**：启动前检查冲突（例如已有一个 `arm_bridge` 在跑、39539 或 8080 被占、手套旧 Web UI 在跑）。写法见 `station/core/resources.py`：`tcp:` / `udp:` / `dev:`（设备不存在报 missing）/ `odev:`（可选设备：不存在放行，存在则不能被占）/ `shm:` / `hidraw:` / `proc:`。
- **日志**：每个服务的 stdout/stderr 进环形缓冲（推给界面，按服务分标签页）并落盘到 `station/logs/<日期>/<服务>.log`。`teleop-udp.py` 用 `\r` 刷新单行仪表盘，日志收集按 `\r` 断行并限频。
- **过渡方案**：P0 先把 `bringup_vmc_devices.launch.py` 整体当一个服务（用 `enable_*` 参数关掉因时手）；之后再按传感器拆成独立服务，以便单独启停。

---

## 6. SlimeVR 适配

### 6.1 只用最少的接口

| 需要 | 用什么 | 复杂度 |
| --- | --- | --- |
| 触发 reset | WebSocket 21110 发 JSON 文本帧：`calibrate`（只校 yaw）、`full_calibrate`、`mounting_calibrate`、`mounting_clear` | 一行 JSON（已核实，`WebSocketVRBridge.kt` 205–211 行） |
| 配置检查 | 读 `server/desktop/vrconfig.yml`：`resetsConfig.mode`、`enforceConstraints == false`、`vmc.enabled`、端口、8 个部位都已分配 | 读 YAML |
| 骨骼（火柴人） | SolarXR DataFeed 的 `bones`（7.1） | 需生成 Python 版 FlatBuffers 代码，一次性 |

官方 GUI 仍保留，只在**分配部位、改设置**时打开。日常标定不再需要它。

### 6.2 reset 动作的行为（已核实）

- WebSocket 动作调用 `VRServer.resetTrackersFull/Mounting/Yaw`，经 `queueTask` 进主循环，**立即执行，不走 `fullResetDelay` / `mountingResetDelay`**。倒计时由上位机向导自己做。消息格式 `{"type": "action", "name": "full_calibrate"}`。
- **没有回执。** 发出去不知道成没成。
- **Mounting reset 可能被静默拒绝**：`HumanSkeleton.resetTrackersMounting` 在任一追踪器 `needReset` 时直接返回（要求先做 Full reset）。
- 反过来，GUI、快捷键、敲击触发的 reset 走 `scheduleResetTrackers*`，完成时经 SolarXR 给**所有**连接广播 `ResetResponse(FINISHED)`（`RPCResetHandler.sendResetStatusResponse`）。`skeleton` 模块的数据流连接能收到，station 据此知道「有人在 station 外面做了 reset」，让标定验证失效（7.3）。被拒绝的 Mounting reset 照样会广播 FINISHED，所以这个通知只用来让验证失效，不能当回执。

因此 reset 是否生效必须靠观测判定（7.3、7.4），不能只看「已发送」。

---

## 7. SlimeVR 标定向导与可视化验证

### 7.1 火柴人：SlimeVR 自己的骨架

数据源：SolarXR `DataFeed`，`DataFeedConfig.bone_mask = true`。每根骨骼给出（`schema/data_feed/bone.fbs`）：

| 字段 | 含义 |
| --- | --- |
| `body_part` | 部位 |
| `rotation_g` | 全局旋转；单位旋转时骨骼尾端指向 −Y |
| `bone_length` | 骨长（米，来自 SlimeVR 身体比例） |
| `head_position_g` | 骨骼头（靠近父骨骼那端）的全局位置 |

这正是 SlimeVR GUI 画火柴人用的数据，所以界面 / 回放里看到的就是「SlimeVR 自己认为的人体姿态」。

**显示分工（2026-11-19）**：操作员日常对照在 **数据采集系统** 标签页上方的可旋转 3D 预览（NiceGUI `ui.scene`，约 10 Hz 拉 `GET /api/skeleton/bones`）。Foxglove 布局里 `/slimevr/skeleton/markers` **默认 `visible: false`**，3D 只留双臂 / 手 / 雷达 / IK / 对照箭头；话题仍发布，录包与 MCAP 回放仍可用。

实现（`skeleton` 模块）：

1. 用 `flatc 22.10.26`（与 `generate-flatbuffer.sh` 要求的版本一致）从 `solarxr-protocol/schema/all.fbs` 生成 Python 代码，入库为单文件 `station/third_party/solarxr_py/all_generated.py`（22.10.26 的多文件 Python 输出缺跨文件 import，跑不起来，所以用 `--gen-onefile`；命令见同目录 README）。运行时只依赖纯 Python 的 `flatbuffers==22.10.26`。
2. 连接 21110，发 `StartDataFeed`，`minimum_time_since_last = 33`（约 30 Hz），只开 `bone_mask`。断了每 2 s 重连。
3. 坐标换算：SlimeVR 是 Y 上；ROS 是 Z 上、X 前、Y 左。`p_base = Rz(yaw) · M · p_slime`：M 写在 `station.yaml` 的 `skeleton.slimevr_to_base`，默认按 OpenVR 约定（SlimeVR −Z 前、+X 右）；yaw 每次 Mounting reset 时按 T 姿两臂连线自动求（左臂对到 +Y，7.3），存在 `data/state.json`，界面上也能看到。人面朝哪不影响机械臂（`vmc_receiver` 用相对胸口的方向），所以自动求 yaw 不会掩盖真问题。
4. 发布（30 Hz，后端经 `ros_gateway` 直接发）：
   - `visualization_msgs/MarkerArray` `/slimevr/skeleton/markers`：骨骼 `LINE_LIST` + 关节 `SPHERE_LIST`，坐标系 `slimevr_world`。左侧蓝、右侧红、躯干灰；数据流超过 0.5 s 没更新时全部变黄。显示哪些部位由 `skeleton.parts` 决定（默认上身 + 腿）。
   - TF `base_link → slimevr_world`（摆放）、`slimevr_world → slimevr_skel/<部位小写>`（每根骨骼头的位姿）。
   - 能力 `skeleton.snapshot` 给标定模块取最新骨骼（base_link 方向，未摆放）；`skeleton.ui_bones` / `GET /api/skeleton/bones` 给界面：已按 `placement` 摆放的 `head`/`tail`（可 JSON 序列化）。界面侧把 ROS Z-up 换成 Three.js Y-up 再画线 / 球。

火柴人摆放（`station.yaml` 的 `skeleton.placement` 是默认值，界面上可切换）：

| 模式 | 做法 | 用途 |
| --- | --- | --- |
| 并排 `side` | 人体两肩中点放到机器人两肩中点 + `side_offset`（默认机器人左侧 1 m），同朝向，不缩放 | 看人体姿态本身是否正常 |
| 叠加 `overlay` | 把人体两肩中点对到机器人两肩中点，按肩宽缩放 | 直接对比人臂和机械臂的方向 |

人体两肩取两根大臂的骨骼头；机器人两肩取逆解的肩点 S（`vmc_receiver` 启动日志里的 `S=`，写在 `skeleton.robot_shoulders`）。

### 7.2 三层对照

| 层 | 来源 | 出错说明 |
| --- | --- | --- |
| ① SlimeVR 骨架（火柴人） | SolarXR bones | 追踪器标定 / 佩戴问题 |
| ② 接收器理解的人体方向 | 新增 `/slimevr/human_dirs`（7.5）画成箭头：大臂 u、小臂 f | `vmc_receiver` 的坐标换算问题 |
| ③ 机械臂 | URDF（`urdf_asset_server`）+ `/joint_states`；IK 目标腕心、肘点 TF（已有） | IK、限位、防穿模、跟随问题 |

② 是**相对胸口**的方向（`ArmIK` 先算 `Chest⁻¹ · UpperArm` 再换到 base_link），所以对照时 ① 也先换成相对胸口的方向（`SlimeFrame.chest_relative`）。两层都画在机械臂两肩上，话题 `/station/compare/markers`（`base_link` 坐标）：① 是彩色细线（左蓝右红），② 是半透明绿色粗线，肩 → 肘 → 腕按机械臂的臂长画。两者方向差应小于 5°（可配）；超过就是换算问题，不是标定问题。

### 7.3 标定流程（按当前 `TPOSE_UP` 配置，姿势不改）

| 步骤 | 姿势 | 上位机动作 | 通过条件 |
| --- | --- | --- | --- |
| 0 准备 | 追踪器上电后静置 | 强制机械臂进 STOP 并等 `arm.stopped`；检查配置（6.1）；胸口和双臂有骨骼数据；登记 `calib.not_running = false` | 全部满足 |
| 1 Full reset | **I 姿**：站直、臂自然下垂、掌心朝内、与机器人同向站立 | 先 5 s「摆好姿势」（不检测），再 3 s「保持不动」；保持住后发 `full_calibrate`，短确认后长音 | 保持期间各臂骨骼方向偏离起点 ≤ 8°（不再做 I 姿静态检查） |
| 2 Mounting reset | **T 姿**：双臂侧平举 | 手臂仰角都在 ±25° 内才开始保持计时；发 `mounting_calibrate`；短确认采样后按两臂连线求朝向修正（7.1） | 保持门槛同上；**不做** T 姿 / 是否生效判定 |
| 3 完成 | — | 写标定记录（7.7）；`calib.validated = true`（两步 reset 完成，绑定 Server 进程） | — |

（原步骤 3「动态验证」与静态生效检查已从完整标定撤下，见 `station/docs/slimevr_calib_validation_archived.md`；「仅验证」模式仍可跑 7.4-B。）
| 运行中 | 面朝前站好 | 一键只校 yaw（`calib.reset_yaw`），或 SlimeVR 敲击 | — |

**为什么要有确认段**（2026-11-13 真机问题）：P1 版本只有倒计时，倒计时一结束（reset 已发出）操作员就放下手臂，向导 0.8–1.7 s 后才采样，采到的已经不是 T 姿，T 姿检查报 20–80° 误差。当时的标定记录可以印证：一次记录里 reset 后左臂水平朝向是纯侧向（x≈0）、右臂仰角 −70°、大小臂方向一致，说明 mounting 是对的、只是手臂在放下；另一次大臂侧指而小臂指向正前方——按 `TrackerResetsHandler.resetMounting` 的算法，在做 reset 的那个姿势下每根骨骼的水平朝向都会被对到侧向，小臂朝前只能是采样时人在收手。所以现在 reset 后要求继续保持，确认完响长音；确认段里动了不判 mounting 错，而是要求重做这一步。Mounting reset 只看当前姿势、不依赖上一次 mounting（幂等），只重做这一步即可。

「摆好姿势 → 保持不动」不用逐帧角速度判静止：SolarXR 的帧经常成批到达，两帧间隔只有几毫秒，噪声除以这么小的间隔会变成很大的角速度，人站着不动也会被判成在动。改为看「偏离保持开始时的方向」。60 s 内一次都没保持住，向导才暂停。时间和阈值在 `config/poses/slimevr_tpose_up.yaml` 的 `stillness`。

某一步不通过时向导暂停，界面上可以「重做这一步」（`calib.retry`）或「中止」（`calib.abort`）。另有「仅验证」模式（`calib.start mode=verify_only`）：跳过 1、2，只做第 3 步，用来复查已有的标定。

规则：

- 标定期间禁止 RUN；标定结束（无论成败）都停在 STOP。
- `calib.validated` 跟 SlimeVR Server 进程绑定（监听 21110 的 pid + 进程启动时刻），存在 `data/state.json`：Server 没重启、没再做 Full / Mounting reset 就一直有效，station 后端重启也保留。以下情况失效：Server 重启；station 外面做了 Full / Mounting reset（收到 SlimeVR 广播的 `ResetResponse`，6.2）；station 自己发了 Full / Mounting reset 但没走完向导；做过 reset 或有验证项没通过的向导结束。只中途中止「仅验证」时保留原结果。
- 只校 yaw 不清除 `calib.validated`，但要求 STOP 状态下操作。
- 向导里的姿势说明和阈值从 `config/poses/*.yaml` 读取（`station.yaml` 的 `calibration.pose_file` 选哪份）；以后改 SlimeVR 的 reset 模式时，只改配置。插图还没做。

### 7.4 验证项目

在 reset 用过的姿势里检查证明不了什么（那个姿势下一切按定义都对）。Mounting 方向错误只在离开 reset 姿势后才暴露，所以验证以动态动作为主。

A. 静态检查（确认 reset 已执行）：

| 姿势 | 期望 |
| --- | --- |
| I 姿 | 大臂、小臂方向朝下（−Z），误差 < 10° |
| T 姿 | 水平朝向：左臂朝 +Y、右臂朝 −Y，误差 < 10°（看 mounting 有没有生效）；仰角在 ±25° 内（看手臂抬平没有，超了也判不通过，但提示是姿势问题）。都用 reset 后确认段的数据 |

B. 动态检查（确认 Mounting 方向正确）：

| 动作 | 期望 | 能查出的问题 |
| --- | --- | --- |
| 前平举（从 I 姿抬到正前方） | 大臂仰角在 ±20° 内的帧里，大臂、小臂与 +X 夹角的中位数 < 10° | 上臂 / 前臂 mounting yaw 错 |
| 屈伸肘（前平举状态下反复屈肘） | 屈肘幅度 ≥ 40°；小臂偏出「大臂所在竖直面」的角度 95 分位 < 10° | 前臂 mounting 错 |
| 前臂旋转（掌心朝上、朝下交替） | 手转动 ≥ 60°；手的转轴和小臂方向的夹角中位数 < 20°；小臂方向变化 ≤ 15° | 手和前臂的扭转、铰链对齐 |
| 鞠躬（躯干前倾 30°） | 胸口前倾 ≥ 20° 的帧里，前倾方向的侧向偏角中位数 < 10°；朝后倒判不通过 | 胸部 mounting yaw 错 |
| 与②对照 | 用前面几项采集的全部帧，①（相对胸口）与②的方向差 95 分位 < 5°；没有 `/slimevr/human_dirs` 时判不通过 | 接收器换算问题 |

左右臂分别判。采不到有效数据（例如没抬平、屈肘幅度不够）记为不通过并说明原因。阈值写在 `config/poses/*.yaml`，可调。每项给出数值和通过 / 不通过（判定函数在 `station/modules/calibration/checks.py`）。

### 7.5 需要 `vmc_receiver.py` 新增的诊断话题

`/slimevr/human_dirs`（30 Hz，`std_msgs/String` 装 JSON）：每侧的大臂方向 u、小臂方向 f、手相对小臂的旋转，都是进入 `ArmIK.step` 之前（侧摆修正、前推之前）的值，相对胸口再换到 `base_link`（已实现）：

```json
{"t": 1794552412.8, "frame": "chest→base_link",
 "sides": {"Left": {"u": [0, 0.02, -1], "f": [0.01, 0.03, -1], "elbow_deg": 2.1,
                    "hand_q": [0, 0, 0, 1], "stale": false}, "Right": {"...": "..."}}}
```

同时加回 P0 的 `/slimevr/teleop_status`（2 Hz JSON），并新增字段 `seed_t`（每臂最近一次对齐实测的时刻），给断电恢复确认 reseed 完成（9.4）。

### 7.6 后续评估项：T 姿下胸部的 Mounting（不改动，只观察）

按 `TrackerResetsHandler.resetMounting` 的算法（用追踪器向上向量的水平投影求 yaw），躯干直立时胸部追踪器的 yaw 可能不稳定；`vmc_receiver.py` 用 `Chest⁻¹ · UpperArm`，胸部 yaw 错会让两臂一起偏。

当前决定：**姿势不改**。7.4-B 的「鞠躬」项会把这个问题量化出来；标定记录里保留每次的结果，积累几次后再评估是否需要调整姿势或改 SlimeVR。

### 7.7 标定记录

每次标定生成 `station/data/calibrations/slimevr_<YYYYmmdd_HHMMSS>.json`：

```json
{
  "calib_id": "slimevr_20261112_193012",
  "mode": "full",
  "slimevr_reset_mode": "TPOSE_UP",
  "steps": [
    {"name": "prepare", "t": 1794482405.0},
    {"name": "full_reset", "t": 1794482412.3, "still_ok": true, "max_drift_deg": 2.4, "restarts": 0},
    {"name": "mounting_reset", "t": 1794482420.8, "applied": true, "change_deg": 23.5,
     "max_drift_deg": 3.1, "restarts": 1, "heading_fix_deg": -4.2}
  ],
  "checks": [{"id": "forward_raise.left", "side": "left", "err_deg": 4.2, "max_err_deg": 10,
              "pass": true, "detail": "大臂 4.2°、小臂 3.9°（与 +X）", "step": "forward_raise"}],
  "validated": true,
  "aborted": false,
  "server_session": {"pid": 654646, "start": 123456789},
  "skeleton_snapshot": {"i_pose": {"LEFT_UPPER_ARM": [0, 0, -1]}, "t_pose": {"...": "..."}}
}
```

中止或失败的向导也会写记录（`validated: false`），便于积累 7.6 那样的数据。

---

## 8. 遥操手套与灵巧手（`glove` 模块）

### 8.1 职责

1. 启动和停止：Linker 驱动、手套遥操（`teleop-udp.py` / `teleop-uart.py`）、手的可视化服务 `hands_viz`（`hand_state_adapter` + 两只手的 `robot_state_publisher` + 安装位姿静态 TF）。
2. 手套标定向导（8.5），代替终端里的 `input()` 交互和旧 Web UI。
3. 手的可视化：两只手的 URDF 在 Foxglove 里随手指实时动（8.4）。
4. 状态：手套在线、帧率、CRC 错误、延迟（来自 `/glove/*/status`）；两只手的命令和实测频率；掉线记录（8.7）。

`bringup_vmc_devices.launch.py` 里的因时手部分（`Hand_control`、`Hand_state`、`Hand_skeleton_viz`、因时手 RViz、安装 TF、`robot_state_publisher`）在 station 下全部关闭（`enable_inspire_hand:=false`、`enable_inspire_hand_state:=false`、`enable_inspire_hand_rviz:=false`），由 `glove` 模块接管。单独跑 `run_vmc_devices.sh` 时行为不变。

### 8.2 手、手套、机械臂的对应关系：`config/hands.yaml`

实物安装（2026-11-13 确认）：**因时手装左臂，灵心巧手 Linker L6 装右臂**。这与手套项目的通道一致（因时 = 左通道、Linker = 右通道，左手套 `dev_id = 1`、右手套 `dev_id = 2`，都是脚本默认值），不需要对调手套。

需要纠正的是 `bringup_vmc_devices.launch.py`：它把因时手按右手型号 R5.27（`R_hand_base_link`）挂在**右臂** `right_hand_Link` 上，安装 TF 和模型都不对。station 下这部分已关闭（8.1），改由 `glove` 模块按下面的配置发布；`run_vmc_devices.sh` 单独使用时如需显示因时手，也要改这几个参数（14.1）。

对应关系统一写在配置里，代码不假设左右（下面是主要字段，完整内容见 `station/config/hands.yaml`；每只手另有 `channels`、`channel_labels`、`script_mapping`、`raw_range`，以及可视化用的 `urdf`、`viz` 两段，见 8.4）：

```yaml
hands:
  inspire:
    model: inspire_hand_l           # 左手型号 URDF（8.4）
    arm_side: left
    mount_parent: left_hand_Link
    # 按 mesh 包围盒估算：绕 X 转 180°，腕端落到法兰外端面、手指沿 +z；绕法兰 z 的朝向待实物调
    mount_xyz_rpy: [0.0762, -0.2487, -0.0731, 3.14159, 0, 0]
    serial: /dev/hand_inspire
    teleop_channel: left            # 脚本里因时手固定走 left 通道
    glove_dev_id: 1                 # UDP：--left-dev-id
    glove_serial: /dev/glove_left   # UART：--left-glove-port
    calib_file: /home/guoen/projects/1/hand_calibration_udp_left.json
  linker:
    model: linkerhand_l6_right
    arm_side: right
    mount_parent: right_hand_Link
    mount_xyz_rpy: [0, 0, 0.03, 0, 0, 0]   # 手指本来就沿 +Z，只平移到法兰外端面；朝向待实物调
    serial: /dev/hand_linker
    teleop_channel: right
    glove_dev_id: 2                 # UDP：--right-dev-id
    glove_serial: /dev/glove_right  # UART：--right-glove-port
    calib_file: /home/guoen/projects/1/hand_calibration_udp_right.json
gloves:
  transport: udp                    # udp | uart，界面上可切换（存在 data/state.json）
  udp_port: 8080
  calib_check: {...}                # 标定文件检查阈值（8.5）
  offline_s: 2.5                    # 掉线判定（8.7）
  calib_wizard: {countdown_s: 3, frames: 50, max_std_adc: 15}
```

标定文件跟着**手套**走（每只手套的 ADC 特性不同）。UDP 和 UART 是同一副手套的两种连接方式，默认共用同一份标定；如果实测两种方式下 ADC 读数有偏差，再在配置里分开指定。

串口固定名：用 udev 规则建立 `/dev/hand_inspire`、`/dev/hand_linker`、`/dev/glove_left`、`/dev/glove_right`，不再依赖 `ttyUSB` 编号。本机的 USB 转串口都是 CH340（`1a86:7523`），**没有序列号**，只能按物理端口路径（udev 的 `ID_PATH`）绑定：

| 固定名 | 设备 | 物理口（2026-11-19） | `ID_PATH` |
| --- | --- | --- | --- |
| `/dev/hand_linker` | 灵心巧手 | `1-2`（主板口；`1-4` 现为 SlimeNRF） | `pci-0000:00:14.0-usb-0:2:1.0` |
| `/dev/hand_inspire` | 因时手 | `1-3.4`（Genesys Hub 第 4 口；Hub 在主板 `1-3`） | `pci-0000:00:14.0-usb-0:3.4:1.0` |
| `/dev/glove_left`、`/dev/glove_right` | 手套（UART 模式） | 还没接 | 接好后补 |

规则文件 `station/config/udev/99-station-hands.rules`，安装一次：`sudo station/config/udev/install.sh`。换了 USB 口（或 Hub 换了主板口）就要改规则里的 `ID_PATH`；自检的「串口清单」列出每个 ttyUSB 对应的物理口和它被谁用（按真实设备比对，固定名也能认出）。固定名不存在时自检提示去安装规则。

注意：

- **设备必须已枚举成 tty**。规则装好了、手没插或 CH340 掉线时，`/dev/hand_linker` / `/dev/hand_inspire` 仍不会出现（没有 `/dev/ttyUSB*` 可挂）。先 `lsusb | grep 1a86`、`ls /dev/ttyUSB*`，再查固定名。Linker 未出现会挡 `linker_driver`；因时手未出现**不**挡 `glove_teleop`（见 8.3）。
- **口位以现插为准**。同一根线换插后 `ID_PATH` 会变（曾在 `usb-0:2` / `usb-0:4` 间换过；2026-11-19 起 `1-4` 被 SlimeNRF 占用，Linker 固定用 `1-2`）；装规则前后都应用 `udevadm info -q property -n /dev/ttyUSB0 | grep ID_PATH=` 核对，对不上就改规则再 `install.sh`。

### 8.2.1 两种手套连接方式（都支持）

| | UDP（无线） | UART（有线） |
| --- | --- | --- |
| 遥操脚本 | `teleop-udp.py` | `teleop-uart.py` |
| 手套来源参数 | `--port 8080`，`--left-dev-id 1 --right-dev-id 2` | `--left-glove-port /dev/glove_left --right-glove-port /dev/glove_right` |
| 左右区分 | 帧里的 `dev_id` | 串口本身 |
| 独占资源 | UDP 8080；因时手串口 `odev:`（未插放行） | 两个手套串口与因时手串口均为 `odev:`（缺哪侧不挡启动） |
| 其余参数 | `--mode dual --auto-start --left-hand-port /dev/hand_inspire --linker-type L6 --calib-left/right <绝对路径>`，两种方式相同 | |

`glove` 模块按 `gloves.transport` 选择脚本和参数，其余流程（启动顺序、标定、话题）不变。标定采集用一个「手套数据源」抽象：UDP 版绑 8080 按 `dev_id` 分流，UART 版分别打开两个串口；帧解析（帧头、CRC16、20 路 ADC）两者共用。

**按手独立遥操（2026-11-18）**：`--mode dual` 仍起左右两侧控制，但不要求两只手套同时在线，也不要求因时手串口已插入。脚本里左右各自看本侧 `is_connected()`：连上哪只手套哪只灵巧手跟；未连的一侧保持上次姿态（启动时默认张开）。因时手串口打不开时脚本回退仿真话题，仍可只遥操 Linker 侧。

### 8.3 启动顺序

```text
自检（只报告，不一律硬拦）：
      /dev/hand_linker 存在且可打开（linker_driver 仍要求）；
      /dev/hand_inspire 未插 → 警告，不挡 glove_teleop（exclusive 用 odev:）；
      UDP 模式：8080 空闲；UART 模式：手套串口用 odev:，未接不挡；
      旧 Web UI（:5000）没在跑；两只手的标定文件存在并通过 8.5 的检查
  → linker_driver（就绪：/cb_right_hand_state 有数据）
  → 探测手套 1 s（探测完释放）：记录各侧在线与否；单只在线或暂时都无数据仍继续启动
  → glove_teleop（按 transport 选脚本；--auto-start；就绪：两个命令话题有数据——未连手套时也发保活/张开姿态）
  → hands_viz（hand_state_adapter、两只手的 robot_state_publisher、安装 TF；就绪：两个 joint_states 有数据）
```

运行中：手套后连上即开始跟对应手；掉线则该侧保持姿态（8.7）。不必两只都连上才能动。

`hands_viz` 也在「一键启动」里（`autostart`），不依赖手套：手套没开时两只手按张开姿态显示，模型先能看到。

停止时先停 `glove_teleop`（SIGINT，脚本会「保持当前姿态」后退出），再停 Linker 驱动。

### 8.4 手的状态与可视化

| 手 | 有什么 | 转成什么 |
| --- | --- | --- |
| 因时手 | 只有命令 `/cb_left_hand_control_cmd`（0–1000，`actuator_0..5`：小指、无名指、中指、食指、拇指屈伸、拇指侧摆，约 45 Hz）。遥操脚本独占串口，**没有实测** | `hand_state_adapter` 按 `Hand_state.cpp` 相同的换算（屈伸 1000 = 张开；拇指侧摆 0 = 靠近四指）转成 URDF 关节角，下限换成左手型号的限位（拇指两关节比 R5.27 各高 0.1 rad），发 `/inspire_hand/joint_states` |
| Linker L6 | 命令 `/cb_right_hand_control_cmd`、实测 `/cb_right_hand_state`（`joint0..5`：拇指屈伸、拇指侧摆、食指、中指、无名指、小指，0–255） | 用实测转成 URDF 关节角（255 = 张开 = 关节下限，按 URDF 限位线性映射；mimic 关节由 `robot_state_publisher` 算），实测 0.5 s 没来时改用命令，发 `/linker_hand/joint_states` |

换算写在 `hands.yaml` 每只手的 `viz.joints` 里：每个 URDF 关节一行 `{from: 输入序号, in: [两端原始量], out: [对应关节角]}`，线性、夹在两端之间（`station/nodes/hand_mapping.py`）。adapter 30 Hz 发布，还没有任何输入时按张开姿态发；另发 `/inspire_hand/joint_states_source`、`/linker_hand/joint_states_source`（`std_msgs/String`，transient_local）说明当前显示的来源：`command` / `state` / `fallback` / `preview` / `none`。手套标定预览时（8.5）后端把映射值发到 `/station/hand_preview/<手>`，adapter 优先用它，Foxglove 里的模型跟着手套动，真手不动。

两只手各一个 `robot_state_publisher`（`robot_description` 发到 `/<手>_hand/robot_description`，不占全局 `/robot_description`），加上安装静态 TF（adapter 发，`mount_parent → urdf.root_link`），两只手就挂进机械臂的 TF 树，Foxglove 3D 里随手指实时动：

| 手 | URDF | 说明 |
| --- | --- | --- |
| 因时手（左） | `~/projects/1/inspire_hand_485_ros2/urdf/inspire_hand_l/urdf/inspire_hand_l.urdf`（包名 `inspire_hand_l`，根连杆 `L_hand_base_link`） | 带演示用的 `world` 根，加载时去掉。该目录有 `COLCON_IGNORE`，没有编译安装，station 按源码路径直接读 URDF 和 mesh（不动手套项目） |
| Linker L6（右） | `~/projects/1/linker-hand/linkerhand-sim/linker_hand_pybullet_ros2/linker_hand_pybullet_ros2/urdf/l6/right/linkerhand_l6_right.urdf`（包名 `linkerhand_l6_right`，根连杆经前缀后为 `linker_hand_base_link`） | 连杆名太通用（`hand_base_link`、`index_proximal` …），所有连杆和关节加前缀 `linker_`；mesh 路径是相对路径，统一改成 `package://linkerhand_l6_right/...` |

URDF 的处理（去 world 根、加前缀、改 mesh 路径）在 `station/nodes/hand_urdf.py`，`hands_viz` 和 `urdf_asset_server.py` 共用，保证连杆名一致。`urdf_asset_server.py` 读同一份 `hands.yaml`，新增 `/inspire_l.urdf`、`/linker.urdf`（mesh 按包名映射到源码目录）；保留 `/hand.urdf`（R5.27）兼容旧布局。

后续（P3）：在 `teleop-udp.py` 的因时手写线程里，每隔几拍插一次实际角度读取（`angleAct` 寄存器），发 `/inspire_hand/joint_states_measured`。会增加串口占用，需要实测对控制延迟的影响。

### 8.5 手套标定向导

和旧 Web UI 的四步法一致，结果写成同样格式的 JSON，`teleop-udp.py` 不用改就能读。

```text
前置：机械臂 STOP（互锁 arm.stopped）；登记 glove.not_calibrating = false
  → 停 glove_teleop（释放 UDP 8080 或手套串口；两只手保持当前姿态）
  → 自己接收手套数据（UDP / UART 共用帧解析），确认要标的手套都有数据（没有就暂停，可重试）
  → 逐步采集（每步 3 s 倒计时，取 50 帧，同时算每通道标准差）：
      1 手掌伸直    2 握拳    3 手指并拢    4 手指张开    （可选）拇指精细四步
      某步抖动超限就暂停，可以重做这一步
  → 计算 calib_min / calib_max / calib_straight（规则同 1.3；拇指四步只覆盖通道 0–3）
  → 检查（见下表）
  → 预览：用新标定实时把手套 ADC 按脚本同一换算映射成两只手的原始量（因时 0–1000、Linker 0–255），
          界面数值条 + Foxglove 手模型同步动（经 /station/hand_preview/<手>，不驱动真手）；可以从头重采
  → 操作员确认（检查有错误时拒绝保存）→ 旧文件 <名字>.bak-<时间> 备份 → 写新文件 → 恢复 glove_teleop（原来在跑才恢复）
  → 写标定记录；登记 glove.not_calibrating = true
中止：标定文件不改，恢复 glove_teleop
```

可以只标一只手套（`glove.calibrate hands=[inspire]`）。动作：`glove.calibrate`、`glove.calib_retry`、`glove.calib_redo`、`glove.calib_gesture`、`glove.calib_confirm`、`glove.calib_abort`。

检查项：

| 检查 | 规则 | 失败提示 |
| --- | --- | --- |
| 采集稳定 | 每步各通道标准差 < 阈值（例如 15 ADC） | 该步手没保持住，重做该步 |
| 有效行程 | 每只手用到的 6 个通道，`|max − min|` ≥ 阈值（例如 100 ADC；脚本自身的下限是因时 20、Linker 10，低于下限该手指直接不动） | 该手指传感器没变化，检查手套佩戴或线路 |
| 方向 | 屈伸通道「握拳」相对「伸直」的变化方向，与旧标定一致 | 可能做反了动作 |
| 所选手套都在 | 本次向导要标的每只手套都采到足够帧（可只标一只） | 手套没电或 ID 配错 |

验证手势（预览阶段，逐项点「对 / 不对」）：握拳 → 全部闭合；张开 → 全部张开；逐指弯曲（食指、中指、无名指、小指依次）→ 只有对应手指动；拇指对捏食指。用来发现通道映射错误。结果写进标定记录，但目前**不强制**全部确认才能保存。

标定记录 `station/data/calibrations/glove_<YYYYmmdd_HHMMSS>.json`：连接方式、每只手套的各步均值和标准差、生成的标定、检查结果、手势确认、写入的文件路径、备份路径和 sha256。中止的也写（`saved: false`）。录制演示时写进 `episode.json`（P2）。

### 8.6 手套原始数据进 ROS（改手套项目，P1）

`teleop-udp.py` 和 `teleop-uart.py` 都增加两个话题（每个手套通道一组，已实现；`left` / `right` 是脚本通道：左 = 因时、右 = Linker）：

| 话题 | 类型 | 内容 |
| --- | --- | --- |
| `/glove/<left|right>/adc` | `sensor_msgs/JointState`，`name = adc_0..19`，`frame_id = glove_<通道>` | 20 路原始 ADC，每收到一帧发一条；`header.stamp` 是按手套时间戳对齐后的采样时刻（主机时钟） |
| `/glove/<left|right>/status` | `std_msgs/String`（JSON，1 Hz） | `dev_id`、`expected_dev_id`（UDP）/ `port`（UART）、`online`、`rate_hz`、`frames`、`crc_errors`、`latency_ms`、`seq`、`age_s` |

实现是脚本里一个只读的 `GloveRawPublisher`，挂在脚本已有的 ROS 节点上，不碰控制线程。旧工程 `double-hand-web` 上曾留 `*.bak-20261113-before-station-p1`；该工程已删，2026-11-19 起在 `/home/guoen/projects/1` 的 `teleop-udp.py` / `teleop-uart.py` 按同接口恢复。用 `JointState` 而不是 `UInt16MultiArray`，是为了带 `header.stamp`。

原始 ADC 加上当次标定文件，可以离线重算任何映射，是模仿学习里「操作员输入」最完整的记录。

### 8.7 手的安全

- 机械臂断电急停**不影响**两只灵巧手。计划让界面的「软件急停」同时停机械臂跟随和 `glove_teleop`（两只手保持当前姿态）；**目前还没做**，界面的 STOP 只停机械臂，手要单独点「停止」。
- **按手独立跟**（与 8.3 一致）：左右控制回路各自看本侧手套是否在线；未连 / 掉线的一侧保持最后姿态（或启动时的张开姿态），不因 ADC 默认 0 把该手拉到极限位，也不要求另一侧先连上。
- 手套掉线：脚本里超过 0.5 s 判断线；手保持最后姿态。`glove` 模块在 `glove_teleop` 运行中看 `/glove/<通道>/status`：报 offline 或超过 `offline_s`（2.5 s）没有状态，发事件 `glove.dropout`，恢复时发 `glove.recovered`（带断线时长），界面显示掉线记录。正在录制的演示标记 `glove_dropout`（P2 由 recorder 订阅这个事件）。
- 因时手串口未插入：不挡 `glove_teleop` 启动（`odev:/dev/hand_inspire`）；脚本对该侧回退仿真话题。自检 `inspire_hand` 用 `missing_level: warn`。Linker 串口仍是 `linker_driver` 的硬依赖（`dev:/dev/hand_linker`）。

---

## 9. 机械臂遥操与急停

### 9.1 遥操控制

- 按钮：RUN（`start`）、STOP（`stop`）、HOME（`home`）、重新对齐（`reseed`，见 9.4；要求 STOP 且两臂反馈正常）。快捷键还没做。
- RUN 前查互锁，不满足时按钮置灰并列出原因。
- 显示 `teleop_state`、两臂对齐、动捕状态、`mocap_alarm` / `speed_alarm` 记录（来自 `/slimevr/teleop_status`）；两臂反馈延迟和数值冻结时长、两臂使能状态（`/arm_enabled`、`/left/arm_enabled`）、控制器 ping。
- 参数面板：`hw_speed_ratio`、`hw_acc_ratio`、`impedance_kp/kd`、`cmd_hz` 是 launch 参数，修改需重启 `arm_stack`，界面明确提示。

### 9.2 硬件急停 = 直接断机械臂电源

断电时：臂失去力矩；控制器若同时断电则停止发 DCSS 状态帧；`arm_bridge` 的 `IsEnabled()` 是软件状态，不会自动变 false；`vmc_receiver.py` 的插补曲线按内部状态继续算，**不知道臂掉电了**。

主要风险在**恢复上电**：如果此时 `vmc_receiver` 还在发和实测姿态不同的目标，`arm_bridge` 一上使能，阻抗控制就会把臂猛拉过去。

### 9.3 检测断电

候选信号有三种：

1. `arm_bridge` 新增 `/arm_status`（需改 C++）：每臂一条，含状态帧计数 / 帧龄、控制器错误码、使能状态。**P1 不做**（使用者决定先不动 C++），后两条不够用时再加。
2. 后端监测 `/joint_states`、`/left/joint_states`：**话题停发**（超过 `lost_s`）。`arm_bridge` 以 50 Hz 发 SDK 缓存的关节角（`GetCurrentQ()`），状态帧断了照样发、只是数值冻住——单靠「数值完全不变」分不清「真断状态帧」和「臂静止 / 本机收包抖动」。2026-11-18 在 station 负载下实测收包间隔可到 0.4 s，旧的 0.3 s 冻值阈值会误报。
3. 定期 ping 控制器 `192.168.10.190`（只在控制器同时断电时有效）。

当前实现（`teleop` 模块，阈值在 `station.yaml` 的 `teleop` 段）：

- **默认**：任一臂实测超过 `lost_s`（0.5 s）没来；或控制器连续 `ping_fail_count`（3）次 ping 不通 → `ARM_LOST`。
- **冻值检测默认关闭**（`freeze_detect: false`）。若手动打开：必须**仍在收包**（年龄 ≤ `freeze_rx_s`）且数值（不含手指关节）完全不变超过 `freeze_s`，才算冻值；只停更时 `last_change` 变老不算。真要区分状态帧中断，应加 `/arm_status` 帧计数。

只在 `arm_stack` 运行、且两臂都正常过一次之后才开始判，避免启动时误报。

软件区分不了「急停断电」和「网线掉了」，统一按 `ARM_LOST` 处理。

### 9.4 断电后的处理和恢复

```text
检测到 ARM_LOST
  → 立即发 stop（vmc_receiver 停止跟随，曲线停在当前点）
  → interlock: arm.not_estopped = false（RUN、HOME 被拦住）
  → 发事件 arm.lost（P2：正在录制的演示自动结束，标记 interrupted）
  → 界面红色常亮「机械臂断电 / 失联」和原因

操作员恢复上电，点「恢复」（arm.recover），以下自动按顺序完成，任一步失败就停下并显示原因：
  1 等两臂实测恢复（无 ARM_LOST 条件），且 0.5 s 内各关节变化 < 0.5°（最多等 30 s）
  2 发 reseed：vmc_receiver 先停，清掉对齐标记，用下一帧实测角重接曲线（清掉期间不下发命令）
  3 等两臂都重新对齐（teleop_status.seed_t 晚于发 reseed 的时刻；vmc_receiver 版本旧、没有 seed_t 时直接报错）
  4 调 /arm_enable、/left/arm_enable 上使能
  5 再发一次 stop，确认实测没有再断 → arm.not_estopped = true，发事件 arm.recovered
  停在 STOP。绝不自动进 RUN
误报时（实测已经正常）可以「直接清除」（arm.clear_lost），不走恢复流程、不上使能。
```

**为什么先 reseed 再上使能**（已核实）：SDK 的 `AlgoInterface::SetEnabled(true)` 先把目标设成当前实测角、预载几拍再切 TORQUE，所以上使能那一刻不跳；但 `vmc_receiver` 在 STOP 时仍以 500 Hz 发曲线上的旧点，`arm_bridge` 收到就把目标改回旧点，臂被猛拉过去。先 reseed，`vmc_receiver` 发的就是实测角，再上使能就安全。

软件看不出控制器是否掉了使能（断电后 `IsEnabled()` 仍为真），所以「恢复」总是调一次上使能；对已使能的臂再调一次只是用当前实测角重新预载，不会动。整个流程在 P1 真机验收时做一次受控断电测试（臂在停靠姿态、低速比）后定稿。

---

## 10. 传感器选择：启用、显示、录制

### 10.1 传感器目录 `config/sensors.yaml`

```yaml
head_camera:
  label: 头部 Orbbec
  service: arm_stack            # P0 随 bringup 一起起；拆分后改成独立服务
  streams:
    color:       { topics: [/head_camera/color/image_raw/compressed, /head_camera/color/camera_info], hz: 30 }
    depth:       { topics: [/head_camera/depth/image_raw/compressedDepth, /head_camera/depth/camera_info], hz: 30 }
left_wrist_camera:              # 话题前缀 /wrist_camera/wrist_camera，序列号 348122075076
  label: 左腕 RealSense         # bringup：enable_color:=false，enable_infra1/2:=true（右腕同）
  streams:
    infra1: { topics: [.../infra1/image_rect_raw/compressed, .../infra1/camera_info], hz: 30 }
    infra2: { topics: [.../infra2/image_rect_raw/compressed, .../infra2/camera_info], hz: 30 }
    depth:  { topics: [.../depth/image_rect_raw/compressedDepth, .../depth/camera_info,
                       .../extrinsics/depth_to_infra1], hz: 30 }
# right_wrist_camera 同结构（前缀 /right_wrist_camera/right_wrist_camera）
lidar:
  label: RoboSense Airy
  streams:
    points:  { topics: [/LIDAR/POINTS], hz: 10 }
    packets: { topics: [/rslidar_packets] }
arms:     { required: true, streams: {...} }
mocap:    { required: true, streams: {...} }
inspire_hand: { service: glove_teleop, group: hands, streams: {...} }
linker_hand:  { service: linker_driver, group: hands, streams: {...} }
gloves:       { service: glove_teleop, group: hands,
                streams: { left:  { topics: [/glove/left/adc, /glove/left/status] },
                           right: { topics: [/glove/right/adc, /glove/right/status] } } }
```

（`hands_viz` 没有对应的传感器条目，总是启用。）

腕部 RealSense（2026-11-19）：驱动侧关掉 RGB，只开 `infra1` / `infra2`（深度仍开）。`viz` 默认显示流含两腕双路红外（`left/right_wrist_camera.infra1|infra2`），Foxglove 图像面板默认绑 `infra1`，操作员可在面板里改选 `infra2`。

完整话题见第 12 节。话题名在 P0 自检时用 `ros2 topic list` 自动核对。P2 给录制补了几组数据流：`arms.enabled`、`mocap.bones`（7 根骨骼全列）、`mocap.ik`（加 IK 目标）、`mocap.events`（启停和报警）、`mocap.diag`（`human_dirs`、`teleop_status`）、`linker_hand.info`。事件类数据流写 `monitor: false`，运行监测不看它们（平时本来就没消息）。

### 10.2 三个独立开关

| 开关 | 作用 | 约束 |
| --- | --- | --- |
| 启用 | 对应的驱动服务开不开 | `required: true` 的（臂、动捕）不能关 |
| 显示 | 是否把该数据流转发到 `/viz/<传感器>/<流>` | 必须先启用 |
| 录制 | 是否写进录包 | 必须先启用 |

- **显示的实现**：`viz` 模块对勾选的数据流开一个转发子进程，降帧（图像 / 红外默认 10 Hz、点云默认 5 Hz）后发到 `/viz/...`。`stream_max_hz` 把 `color`、`depth`、`infra*` 都当图像类。Foxglove 布局里的面板都绑定 `/viz/...`。没勾选的面板显示无数据，也不占带宽。（P3）
- **录制的实现**（P2）：勾选单位是数据流 `<传感器>.<流>`，另有一组不属于传感器的话题（TF、模型、可视化、系统），勾选存在 `data/state.json`。传感器没启用时它的数据流自动跳过，记进 `episode.json` 的 `skipped_streams`。
- **录制预设** `config/profiles/*.yaml`，见 12.3。

---

## 11. 数据采集（recorder）

### 11.1 流程

```text
选择录制预设 / 调整勾选 → 填写任务名、操作员、场景、备注
  → 预检：勾选的话题频率（有期望频率的看偏低）和发布者；按实测码率估算每分钟占用，磁盘剩余空间够
  → 开始（按钮或 F9）→ 录制中实时显示各话题频率和最大间隔
  → 结束（按钮或 F9）→ 标注 成功 / 失败 / 丢弃（按钮或 1 / 2 / 3）→ 写 episode.json → 自动质检
```

实现（`recorder` 模块，2026-11-13 定的规则）：

- **只有磁盘问题拒绝开始**：外置盘没挂载、目录不可写、剩余空间按实测码率不够录 `min_free_minutes`（默认 10 分钟，另留 `reserve_gb` 5 GB）。话题缺失、频率偏低、SlimeVR 标定没验证、手套标定文件有问题都只警告。
- 码率用 `ros_gateway` 的 raw 订阅统计序列化后的大小（不反序列化），没计 zstd 压缩，估算偏保守。图像、点云这些统计是录制临时加的，空闲 60 s 后释放。
- **录制和机械臂 RUN / STOP 不联动**。机械臂断电 / 失联（`arm.lost`）、`ros2 bag record` 意外退出、录制中磁盘低于 `reserve_gb` 时自动结束，标 `interrupted` 和原因，仍然要标注。
- 录制期间的事件记进 `episode.json` 的 `events`：手套掉线 / 恢复、机械臂断电 / 恢复 / 模式切换 / 报警、标定失效、服务退出、话题频率偏低、SlimeVR reset。
- 标注前不能开始下一段。丢弃的整个目录移到 `<root>/_discarded/<任务>/<时间>/`，不删。
- 结束时对 `ros2 bag record` 的会话发 SIGINT，等它写完 `metadata.yaml`（最多 20 s），再 SIGTERM / SIGKILL。
- 互锁 `rec.not_recording`：录制中不能开始手套标定（会停手套遥操）和 SlimeVR 标定。

### 11.2 格式（已定）：MCAP + `episode.json`

- 录包用子进程 `ros2 bag record --storage mcap --storage-preset-profile zstd_small -b 3000000000`，话题由勾选结果生成；沿用 `record_bag.sh` 的参数。
- 每段演示一个目录：`<recorder.root>/<任务>/<YYYYmmdd_HHMMSS>/`，内含 `*.mcap`、`metadata.yaml` 和 `episode.json`。`recorder.root` 默认是外置盘 `/media/guoen/BAG_STORAGE/station_episodes`（根分区只剩约 10 GB）；`require_mount` 指定的挂载点不在时拒绝录制，不退回根分区。
- 不做其他格式导出。MCAP 可以直接用 Foxglove 打开回放（URDF 模型仍从 `urdf_asset_server` 的 HTTP 地址取，回放时该服务要开着）。
- 启停命令由后端自己的 ROS 节点发，不再有 `ros2 topic pub` 被录包抢订阅的问题。

### 11.3 `episode.json`

```json
{
  "episode_id": "pick_cup/20261113_104501",
  "task": "pick_cup", "operator": "guoen", "scene": "lab_table_1", "notes": "",
  "label": "success",
  "t_start": 1794537901.2, "t_end": 1794537943.8,
  "profile": "showcase",
  "recorded_topics": ["/tf", "/tf_static", "/joint_states", "..."],
  "calibration": {
    "slimevr": "slimevr_20261113_102012",
    "glove": "glove_20261113_102530",
    "glove_files": {"inspire": "<路径> sha256", "linker": "<路径> sha256"}
  },
  "hands": {"inspire": {"arm_side": "right", "glove_dev_id": 2}, "linker": {"arm_side": "left", "glove_dev_id": 1}},
  "launch_params": {"hw_speed_ratio": 40, "impedance_kp": 25.0, "...": "..."},
  "devices": {"left_wrist_camera": "348122075076", "right_wrist_camera": "348122070772", "...": "..."},
  "code_version": {"vmc_receiver.py": "<sha256>", "teleop-udp.py": "<sha256>", "arm_bridge": "<sha256>"},
  "events": [{"t": 1794537920.1, "type": "glove_dropout", "side": "left", "duration_s": 0.6}],
  "interrupted": false,
  "qa": {"max_gap_s": {"/joint_states": 0.03}, "...": "..."}
}
```

实际写入的字段（P2）：上面这些，外加 `duration_s`、`selection`（预设和勾选）、`skipped_streams`、`bag`（文件和大小）、`interrupt_reason`、`precheck`（开始时各话题频率和码率）、`live.max_gap_s`（录制中监测到的最大间隔）、`qa_expected_hz`（质检用的期望频率）、`devices`、`services`（开始时各服务状态）、`skeleton`（火柴人朝向修正）。`calibration.glove` 是最近一次保存成功的手套标定记录，`glove_files` 带 sha256 和修改时间；`launch_params` 是 bringup 的默认值加 station 实际传的 `name:=value`；`code_version` 是仓库 git commit（含是否有未提交改动）和 `recorder.code_files` 里各文件的 sha256。`hands` 按 `hands.yaml` 写（因时在左臂、Linker 在右臂），上面示例里左右是旧的写法。

质检（`station/modules/recorder/qa.py`，标注后自动跑，丢弃的不跑）：系统 python3 子进程用 `rosbag2_py` 读每条消息的接收时刻，统计每个话题的条数、平均频率、最大间隔。有期望频率的话题（`sensors.yaml` 的期望频率；传感器数据流里开始时在发的话题按实测；`qa.continuous_topics` 里的 `/tf` 等）查断档：间隔超过 `max(0.5 s, 5 / 期望频率)` 记一次；开头晚于 2 s 才有数据、结尾提前 2 s 没数据、平均频率低于期望的 60% 也记问题。事件类话题只统计条数。结果写回 `episode.json` 的 `qa`，界面「最近的演示」里显示。`analysis/analyze_vmc_bag.py` 的集成放 P3。

---

## 12. 录制话题清单

按「展示时每个传感器都有可视化数据、URDF 模型实时动」来选。原则：

- **URDF 模型在 Foxglove 里动，靠的是 `/tf`**（`robot_state_publisher` 由关节角算出各连杆位姿）。所以 `/tf`、`/tf_static` 必录；关节角话题另录一份，用于数据分析。
- 图像只录压缩版。以 640×480、30 Hz 为例，一路原始 RGB 约 27.6 MB/s，三台相机就超过 80 MB/s；JPEG 压缩后通常小一个数量级。
- 同一画面的多种编码（`theora`、`zstd`、color 的 `compressedDepth`）只留一种。
- 具体码率以 P2 预检时 `ros2 topic bw` 实测为准。

### 12.1 逐项结论（基于 2026-11-13 提供的话题列表）

**机械臂与动捕（小，全录）**

| 话题 | 结论 | 理由 |
| --- | --- | --- |
| `/tf`、`/tf_static` | 录 | 模型动画、骨骼调试帧、手的安装位姿 |
| `/robot_description` | 录 | latched，很小；记录当次 URDF |
| `/joint_states`、`/left/joint_states` | 录 | 实测关节角 |
| `/arm_target_q`、`/left/arm_target_q` | 录 | 下发命令（500 Hz，但每条只有 7 个数） |
| `/arm_enabled`、`/left/arm_enabled` | 录 | 事件 |
| `/slimevr/joint_states_raw`、`/slimevr/ik_target/Left`、`/Right` | 录 | 逆解原值和目标腕心 |
| `/slimevr/bone/*`（7 根） | 录 | 动捕输入（10 Hz 抽样） |
| `/slimevr/teleop_cmd`、`teleop_enable`、`teleop_state`、`mocap_alarm`、`speed_alarm` | 录 | 启停和报警事件 |

**灵巧手与手套（随手套启动后）**

| 话题 | 结论 | 理由 |
| --- | --- | --- |
| `/cb_left_hand_control_cmd` | 录 | 因时手命令（0–1000） |
| `/cb_right_hand_control_cmd`、`/cb_right_hand_state` | 录 | Linker 命令和实测（0–255） |
| `/inspire_hand/joint_states`、`/linker_hand/joint_states`（新增，adapter 发） | 录 | 手的 URDF 关节角；对应的 TF 已在 `/tf` 里 |
| `/inspire_hand/joint_states_source`、`/linker_hand/joint_states_source`（新增） | 录 | 很小；说明模型显示的是命令、实测还是标定预览 |
| `/glove/*/adc`、`/glove/*/status`（新增） | 录 | 操作员原始手指输入 |
| `/station/hand_preview/*` | 不录 | 只在手套标定预览时有 |
| `/cb_right_hand_info` | 录 | 很小，记录设备信息 |
| `/inspire_hand/state`、`/joint_coordinates`、`/skeleton`、`/skeleton_array`、`/robot_description` | 手套模式下不存在 | 这些由 `Hand_state` 等节点发，手套模式下因时手串口被遥操脚本独占，它们不运行。手指骨架可视化由 URDF 模型代替 |

**相机**

| 话题 | 结论 | 理由 |
| --- | --- | --- |
| 头部 `/head_camera/color/image_raw/compressed` + `camera_info` | 录 | 头部仍为彩色主画面 |
| 腕部 `.../infra1|infra2/image_rect_raw/compressed` + `camera_info` × 2 相机 × 2 路 | 录（「展示」默认勾双路） | 驱动已关 RGB；红外为腕部主画面，Foxglove 自选 infra1 / infra2 |
| 腕部 `.../color/...` | 不录（驱动不开） | `bringup_vmc_devices.launch.py`：`enable_color:=false` |
| 头部 `/head_camera/depth/image_raw/compressedDepth` | 可选（「全量」预设录） | 无损 PNG，体积较大；Foxglove 图像面板能以伪彩色显示 |
| 腕部 `.../depth/image_rect_raw/compressedDepth` × 2 | 可选（同上） | 同上 |
| 头部 `.../depth/camera_info`；腕部 `.../depth/camera_info`、`.../extrinsics/depth_to_infra1` | 随深度一起录 | 腕部深度与红外对齐（关 RGB 后不再用 `depth_to_color`） |
| 原始未压缩图、`.../theora`、`.../zstd`、color 的 `compressedDepth`、depth 的 `compressed` | 不录 | 体积过大或重复编码；`compressed`（JPEG）对 16 位深度有损 |
| `/head_camera/depth/points` | 不录 | 可由深度图 + 内参离线重建；体积很大 |
| 各路 `metadata`、`/head_camera/device_status`、`/head_camera/depth_filters/status` | 不录（排查时可临时开） | 设备状态可从 `/diagnostics` 看 |

**雷达**

| 话题 | 结论 | 理由 |
| --- | --- | --- |
| `/LIDAR/POINTS` | 「展示」预设录 | Foxglove 3D 直接显示点云；体积大。按原始 10 Hz 录，不降频（2026-11-13 决定；本机也没装 `topic_tools`） |
| `/rslidar_packets` | 「全量」预设录 | 原始包，比点云紧凑，可用 `rslidar_sdk` 离线重放成点云；Foxglove 不能直接显示 |

**系统**

| 话题 | 结论 | 理由 |
| --- | --- | --- |
| `/diagnostics` | 录 | 低频，事后排查有用 |
| `/rosout` | 录 | 日志，Foxglove 日志面板可看；量小 |
| `/parameter_events` | 不录 | 无用 |

**新增的可视化话题（station 发，建议录）**

| 话题 | 理由 |
| --- | --- |
| `/slimevr/skeleton/markers` | 回放时能看到 SlimeVR 火柴人（日常操作在数据采集系统 3D 预览；骨骼 TF 在 `/tf` 里） |
| `/station/compare/markers` | 两肩处 SlimeVR 与接收器的方向对照（7.2） |
| `/slimevr/human_dirs`、`/slimevr/teleop_status` | 诊断和状态 |
| `/station/calib/markers` | 不录；只在标定向导里有 |

### 12.2 一个限制

相机、雷达到 `base_link` 的外参目前没有发布（`INTERFACES.md` §7.5）。没有外参时，图像只能在 2D 图像面板里看，点云在 3D 里的位置也和机器人对不上。展示前可以先按 CAD 估一个静态 TF 顶上，P3 做正式标定。

### 12.3 录制预设

| 预设 | 内容 | 用途 |
| --- | --- | --- |
| `showcase`（展示，默认） | 12.1 中所有「录」+ 头部彩色 + 两腕双路红外压缩图 + `/LIDAR/POINTS`（10 Hz） + 新增可视化话题 | 展示回放：每个传感器都有画面，模型实时动 |
| `full`（全量） | `showcase` + 三路深度 `compressedDepth` 及其内参、外参（腕部外参为 `depth_to_infra1`）+ `/rslidar_packets` | 训练数据，信息最全 |
| `minimal`（调试） | 机械臂、动捕、手和手套话题，不录图像和点云 | 调 IK、调手套映射 |

预设只是初始勾选，界面上还能单独增减（也能加预设里没有的话题）。预设文件里 `streams` 是传感器数据流，`topics` 是其余话题，`extends` 继承另一份（`full` 继承 `showcase`）。两只手各自的 `robot_description`（`/inspire_hand/robot_description`、`/linker_hand/robot_description`）在展示预设里也录，记下当次的手 URDF。

---

## 13. Foxglove 显示

布局 `config/foxglove/station_layout.json`（入库，首次导入）：

| 面板 | 内容 |
| --- | --- |
| 3D | URDF 图层 `http://127.0.0.1:8799/arm.urdf`、`/inspire_l.urdf`、`/linker.urdf`；对照箭头 `/station/compare/markers`；标定期望方向 `/station/calib/markers`；IK 目标；点云 `/viz/lidar/points`；Z 向上。`/slimevr/skeleton/markers` **默认隐藏**（火柴人在数据采集系统里看） |
| 图像 | 头部 `/viz/head_camera/color`；左腕 / 右腕默认 `/viz/.../infra1`（`/viz/.../infra2` 已转发，面板里可改选） |
| 曲线 | 两臂命令与实测关节角；两只手的命令与实测 |
| 状态 | `/slimevr/teleop_state`、报警话题、`/glove/*/status` |

RViz 窗口默认关闭（`use_rviz:=false`；因时手 RViz 已随 `enable_inspire_hand_rviz:=false` 关闭）。

布局改了要在 Foxglove 里重新导入一次。URDF 图层里的手要 `urdf_asset_server` 是新版（随 `arm_stack` 重启）才有。

---

## 14. 改动清单

### 14.1 对现有代码

| 文件 | 改动 | 阶段 | 兼容性 |
| --- | --- | --- | --- |
| `vmc_receiver.py` | `teleop_state` 改 transient_local | P0（14:10 被覆盖丢失，P1 重新加回）✓ | 现有订阅者不受影响 |
| `vmc_receiver.py` | 新增 `/slimevr/teleop_status`（2 Hz JSON；P1 加 `seed_t`） | P0（同上）✓ | 新增 |
| `vmc_receiver.py` | 新增 `/slimevr/human_dirs`（7.5） | P1 ✓ | 新增 |
| `vmc_receiver.py` | `teleop_cmd` 新增 `reseed` | P1 ✓ | 新增命令 |
| `arm_bridge.cpp` | 新增 `/arm_status`；核实并保证重新上使能时先保持实测角 | 推迟（上使能已核实安全，9.4；断电先按数值冻结判，9.3） | 新增；需重编 `ros2_ws_src` |
| `urdf_asset_server.py` | 增加 `/inspire_l.urdf`、`/linker.urdf`，读 `station/config/hands.yaml`，URDF 处理与 `hands_viz` 共用 `station/nodes/hand_urdf.py`（8.4） | P1 ✓ | 新增路由，`/hand.urdf` 保留 |
| `bringup_vmc_devices.launch.py` | 只在注释里标明因时手那组参数已过时（实物在左臂、型号是左手）；默认值没改 | P1 ✓ | 不影响行为 |
| `/home/guoen/projects/1/teleop-udp.py`、`teleop-uart.py` | 新增 `/glove/*/adc`、`/glove/*/status`（8.6）；旧工程备份已随 `double-hand-web` 删除，2026-11-19 在新工程按同接口恢复 | P1 ✓ | 新增话题，原有行为不变 |
| `/home/guoen/projects/1/teleop-udp.py` | （P3）因时手实际角度回读，发 `/inspire_hand/joint_states_measured` | P3 | 需实测延迟影响 |
| SlimeVR Server | 无 | — | — |
| launch 文件、`.sh`、手套项目旧 Web UI | 不改，保留为后备（旧 Web UI 不与 station 同时运行） | — | — |
| `INTERFACES.md` §1.2 | 更正 SlimeVR 配置路径和 reset 姿势（`TPOSE_UP`） | P0 | 文档 |

### 14.2 station 新增

| 内容 | 阶段 |
| --- | --- |
| `hand_state_adapter`（因时命令 → URDF 关节角；Linker 实测 → URDF 关节角；安装 TF；标定预览） | P1 ✓ |
| 两只手的 `robot_state_publisher` 的 launch `hands_viz.launch.py`（参数来自 `hands.yaml`） | P1 ✓ |
| udev 规则 `99-station-hands.rules` + `install.sh` | P0 推迟到 P1 ✓（手套串口的规则待接线后补） |
| 模块 `skeleton`、`calibration`；`glove` 加标定向导和掉线监测；`teleop` 加断电检测与恢复 | P1 ✓ |
| SolarXR Python 生成代码 `third_party/solarxr_py/` | P1 ✓ |
| 模块 `recorder`（预设与勾选、预检、录制、事件、标注、episode.json、质检）；录制预设 `config/profiles/`；界面「录制」页和快捷键 | P2 ✓ |

---

## 15. 目录结构

```text
vmc_tracker/
  station.sh                      唯一入口：source ROS → 启动后端 → 启动 UI → 打开浏览器
  STATION_DESIGN.md
  station/
    core/  api/  ui/
    modules/                      ros_gateway sensors health slimevr skeleton calibration glove teleop recorder
    nodes/
      hand_state_adapter.py       手的原始量 → URDF 关节角、安装 TF（hands_viz 拉起）
      hand_mapping.py             换算（adapter、launch、后端预览共用）
      hand_urdf.py                手 URDF 处理（hands_viz、urdf_asset_server 共用）
    launch/hands_viz.launch.py    两只手的 robot_state_publisher + adapter
    third_party/solarxr_py/       flatc 生成的 all_generated.py，入库
    config/
      station.yaml                服务、端口、工作空间、互锁规则、火柴人 / 标定 / 断电检测参数
      sensors.yaml
      hands.yaml                  手、手套、机械臂的对应关系；手的 URDF、换算、安装位姿；手套标定参数
      profiles/                   录制预设 showcase / full / minimal
      poses/slimevr_tpose_up.yaml SlimeVR 标定的姿势说明和阈值（手套标定的在 hands.yaml）
      foxglove/station_layout.json
      udev/99-station-hands.rules、install.sh
    data/                         不入库
      calibrations/               slimevr_*.json、glove_*.json
      （演示数据不在这里，在 recorder.root：外置盘 /media/guoen/BAG_STORAGE/station_episodes）
      state.json                  界面上改的选择、火柴人朝向修正、标定验证结果
      run/services.json           服务会话号（认遗留进程用）
    logs/
    tests/                        core 和各模块的单元测试（不依赖真机）
```

---

## 16. 分阶段计划与验收

| 阶段 | 内容 | 验收 |
| --- | --- | --- |
| P0 | core（配置、事件、注册、supervisor、env、互锁框架）；`ros_gateway`、`sensors`（只有「启用」）、`health`、`slimevr`（启动 + 配置检查）；`glove`（只做启动和停止：Linker 驱动、手套遥操，因时手从 bringup 中移除）；udev 规则；API；NiceGUI（一键启停、自检结果、状态灯、分服务日志）；Foxglove 布局初版；`vmc_receiver` 的 P0 改动 | 一个命令拉起全部设备，因时手不再被重复打开；自检能发现拔掉的相机、缺失的手串口和被占的端口；一键关闭后无残留进程、共享内存可再次使用 |
| P1 | `skeleton`（火柴人）；SlimeVR 标定向导与验证；手套标定向导；`hand_state_adapter` 和两只手的 URDF 可视化；手套原始数据话题；机械臂遥操控制台与互锁；断电检测与恢复；对应的代码改动 | 火柴人与真人动作一致（现于数据采集系统 3D 预览对照，见 16.6）；故意装反一个追踪器，验证能判不通过；手套标定后逐指弯曲只动对应手指；两只手模型随手指实时动；受控断电测试中恢复上电无跳变 |
| P2 | `recorder`：录制预设（`showcase` / `full` / `minimal`）、勾选、按演示录制、`episode.json`、质检 | 录 10 段演示，元数据完整，各话题无异常断档；用 Foxglove 直接打开 MCAP，所有传感器有画面、模型实时动 |
| P3 | `viz`：显示选择和 `/viz` 转发；参数面板；分析脚本集成；因时手实测回读；灵巧手安装位姿、相机和雷达外参标定 | 显示开关即时生效；关掉的显示不占带宽 |

### 16.1 P0 实现记录（2026-11-13）

与上表的差异（按使用者决定）：

- **udev 规则推迟**（P1 已补上，见 8.2、16.2）。本机灵巧手 / 手套的 USB 转串口是 CH340（`1a86:7523`），没有序列号，只能按物理 USB 口绑定。P0 先在 `hands.yaml` 里直接写 `/dev/ttyUSBx`；自检的「串口清单」列出每个 ttyUSB 对应的物理口，插拔顺序变了对照它改 `hands.yaml`。
- **机械臂 RUN / STOP / HOME 提前到 P0**（基础版 `teleop` 模块）：互锁只用 `arm.link_ok`、`arm.seeded`、`ui.heartbeat`（RUN）；断电检测、`reseed`、急停处理仍在 P1。
- **SlimeVR Server 已在运行时沿用**（`adopt_external`），状态显示「外部运行」，station 关闭时不停它。
- `station.sh` 顺带打开 Foxglove Studio（独立会话，station 退出时不关）；SlimeVR GUI 是手动服务，面板上一键打开。

实现要点：

- 后端 `python -m station` 先按 `station.yaml` 组装 ROS 环境再 exec 自己，`station.sh` 不需要 source 任何东西。
- supervisor 按**会话**（`start_new_session`）停进程，`ros2 launch` 的子节点换了进程组也能清掉；会话号记在 `data/run/services.json`，后端异常退出后再启动能认出遗留进程（状态 `orphan`），可停止、不重复启动。
- 自检只报告；真正拦住启动的是 supervisor 启动前的资源检查（端口、设备、共享内存、进程）和互锁。相机、雷达缺失只报告，不拦 `arm_stack`。
- `vmc_receiver` 把左臂实测转发到 `/joint_states`，所以 `arm.link_ok` 按关节名前缀 `right_` / `left_` 分别判断两臂反馈。
- Foxglove 布局初版直接绑原始话题（`/viz/*` 转发在 P3）；右臂实测和左臂转发混在 `/joint_states` 里，曲线面板右臂只画命令。

### 16.2 P1 实现记录（2026-11-13）

与上表和前面各节的差异（按使用者决定）：

- **udev 规则补上**（P0 推迟项）。CH340 没有序列号，按物理口（`ID_PATH`）绑定。当时（2026-11-13 / 11-18）规则曾写过 `1-4` / `1-10.4`；**现行口位见 8.2、16.7**（2026-11-19：`1-2` / `1-3.4`）。规则 `station/config/udev/99-station-hands.rules`，安装 `sudo station/config/udev/install.sh`；`hands.yaml` 用固定名 `/dev/hand_*`。换 USB 口要改规则里的 `ID_PATH`。手套串口没接，规则里还没有。
- **`arm_bridge.cpp` 不改**（14.1 那行推迟）。断电检测不用 `/arm_status`。2026-11-18 修正：默认只按「某臂实测 0.5 s 没来」和「控制器连续 3 次 ping 不通」判 `ARM_LOST`；**关掉**「数值完全不变 0.3 s」默认冻值检测——臂静止时读数可以连续相同，station 负载下收包也会抖到 0.3–0.4 s，会误报。可选 `freeze_detect: true` 时要求仍在收包才算冻值。要可靠识别状态帧中断，再加 `/arm_status`。
- **重新上使能的第一帧已核实**（9.4 待核实项）：SDK `AlgoInterface::SetEnabled(true)` 先把目标设成当前实测角再切 TORQUE，上使能本身不跳。风险在 `vmc_receiver`：STOP 时它仍以 500 Hz 发曲线上的旧点，下一拍就覆盖回去。所以恢复顺序固定为：等两臂实测稳定（0.5 s 内各关节变化 < 0.5°）→ `reseed` → 两臂都按实测重新对齐（看 `teleop_status.seed_t`）→ 调 `/arm_enable`、`/left/arm_enable` → 停在 STOP。整个流程由「恢复」按钮自动完成，不会自动进 RUN。
- **`calib.validated` 绑定 SlimeVR Server 进程**（监听 21110 的 pid + 启动时刻）：Server 没重启、没再做 Full / Mounting reset 就沿用，后端重启也保留（存在 `data/state.json`）。只校 yaw 不影响。GUI、快捷键、敲击做的 reset 会经 SolarXR 广播 `ResetResponse`，station 收到就让验证失效；WebSocket JSON 触发的 reset 不广播，所以只认 station 自己发的。
- **SlimeVR 坐标前向不再「待实测」**：换算 `p_base = Rz(yaw) · M · p_slime`，M 默认按 OpenVR 约定（−Z 前），yaw 在每次 Mounting reset 时按 T 姿两臂连线自动求（左臂对到 +Y），存进标定记录。人朝哪不影响机械臂（`vmc_receiver` 用相对胸口的方向），所以这样不会掩盖真问题；前平举、屈伸肘等动态项照样能查出 mounting 错误。
- `vmc_receiver.py` 的 P0 改动（`teleop_status`、transient_local 的 `teleop_state`）在 2026-11-13 14:10 被覆盖丢失，P1 重新加回，并加了 `reseed` 命令、`teleop_status.seed_t`、`/slimevr/human_dirs`。备份：`py-backup/vmc_receiver.py.bak-20261113-before-station-p1`。
- `/slimevr/human_dirs` 的 u、f 是**相对胸口**再换到 base_link 的（与 `ArmIK` 一致），不是世界方向。和 SlimeVR 骨架对照（7.2）时，骨架也先换成相对胸口的方向。

实现要点：

- reset 前不是「点了就倒计时」：先给 5 s 摆姿势（不检测），再要求连续 3 s 各臂骨骼方向偏离起点 ≤ 8° 才发 reset；动了只把保持计时清零，60 s 内保持不住才暂停。不用逐帧角速度判静止：SolarXR 的帧成批到达，间隔只有几毫秒，噪声会被放大成很大的角速度。阈值在 `config/poses/slimevr_tpose_up.yaml` 的 `stillness`。
- 新模块 `skeleton`（SolarXR 客户端，火柴人 `/slimevr/skeleton/markers` + TF `base_link → slimevr_world → slimevr_skel/<部位>`，两肩对照箭头 `/station/compare/markers`）和 `calibration`（向导、判定、记录 `data/calibrations/slimevr_*.json`、期望方向箭头 `/station/calib/markers`）。姿势说明和阈值在 `config/poses/slimevr_tpose_up.yaml`。
- SolarXR Python 代码用 flatc 22.10.26 的**单文件**模式生成（`station/third_party/solarxr_py/all_generated.py`，多文件模式缺跨文件 import），运行时依赖 `flatbuffers==22.10.26`（已装进 venv、写进 requirements）。
- 手的可视化是新服务 `hands_viz`（`station/launch/hands_viz.launch.py`）：两个 `robot_state_publisher` + `station/nodes/hand_state_adapter.py`（原始量 → URDF 关节角、安装静态 TF）。换算、URDF 路径、连杆前缀、安装位姿全在 `hands.yaml`。Linker 连杆加了 `linker_` 前缀。安装位姿按 mesh 包围盒估算（绕法兰 z 的朝向没实测）。`urdf_asset_server.py` 读同一份 `hands.yaml` 发 `/inspire_l.urdf`、`/linker.urdf`，mesh 直接从源码目录取。
- 手套标定向导在 `glove` 模块：停 `glove_teleop` → 自己收手套数据（UDP / UART 共用帧解析）→ 每步 3 s 倒计时取 50 帧 → 算标定、查稳定 / 行程 / 方向 → 预览（映射值发 `/station/hand_preview/<手>`，adapter 优先用它驱动 Foxglove 里的模型，真手不动）→ 确认 → 旧文件 `*.bak-<时间>` 备份、写新文件 → 恢复 `glove_teleop`。检查有错误时拒绝保存。
- `teleop-udp.py`、`teleop-uart.py` 加了 `/glove/<left|right>/adc`（每帧一条，带对齐后的手套时间戳）和 `/glove/<…>/status`（1 Hz）。改前备份在原目录 `*.bak-20261113-before-station-p1`（手套项目不是 git 仓库）。`glove` 模块据此在遥操运行中监测掉线，发 `glove.dropout` / `glove.recovered`（P2 录制时标进 `episode.json`）。
- 控制面板分三页：总览（加了断电横幅、恢复步骤、重新对齐、使能状态、ping）、SlimeVR 标定、手套标定；倒计时有提示音，向导进行中 0.25 s 刷新。
- `arm.run` 的互锁现在是 `arm.link_ok`、`arm.seeded`、`arm.not_estopped`、`mocap.ok`、`calib.validated`、`calib.not_running`、`glove.not_calibrating`、`ui.heartbeat`。

P1 范围内还没做的：界面的软件 STOP 不会同时停手套遥操（8.7）；手套标定的验证手势只记录、不强制；遥操按钮没有快捷键（9.1）；标定向导没有姿势插图（7.3）；手套串口的 udev 规则（没接线）。

待真机验收：火柴人与真人一致（数据采集系统 3D 预览）；故意装反一个追踪器能判不通过；手套标定后逐指弯曲只动对应手指；两只手模型方向和安装朝向（调 `mount_xyz_rpy`）；Linker 拇指侧摆方向；受控断电测试（数值是否冻结、恢复上电无跳变）。

P1 真机反馈（2026-11-13）：SlimeVR 标定的 T 姿检查误差 20–80°，原因是 reset 后人立刻放下手臂、向导采样太晚（7.3「为什么要有确认段」）。已改；要重新验收一次完整标定。手套标定还没验证。

### 16.3 P2 实现记录（2026-11-13）

与上表和第 11、12 节原计划的差异（按使用者决定）：

- **演示存外置盘**：`recorder.root = /media/guoen/BAG_STORAGE/station_episodes`，`require_mount = /media/guoen/BAG_STORAGE`。外置盘没挂载时拒绝录制，不退回根分区（根分区只剩约 10 GB）。
- **雷达点云不降频**：展示预设按原始 10 Hz 录 `/LIDAR/POINTS`。
- **录制和遥操不联动**：开始 / 结束录制不发 RUN / STOP；只在机械臂断电 / 失联时自动结束录制。
- **只有磁盘不够拒绝开始**，其余预检问题只警告。
- **丢弃的移到 `_discarded/`**，不删。

实现要点：

- 新模块 `recorder`（`station/modules/recorder/`）：`selection.py`（预设、勾选、预检判定、磁盘估算）、`episode.py`（目录、`episode.json`、代码版本、launch 参数、手套标定文件）、`qa.py`（质检，系统 python3 子进程按文件路径跑，只依赖 `rosbag2_py`）。动作见 `module.yaml`：`rec.set_profile`、`rec.set_stream`、`rec.set_topic`、`rec.precheck`、`rec.start`、`rec.stop`、`rec.label`、`rec.qa`、`rec.list`。
- `ros_gateway` 新增能力 `ros.topic_bw`（字节率）、`ros.publishers`（发布者数）、`ros.watching`、`ros.unwatch`（录制临时统计图像、点云后释放 raw 订阅）。
- 配置在 `station.yaml` 的 `recorder` 段：存储、阈值、质检参数、快捷键、`code_files`。
- 控制面板新增「录制」页：任务名 / 操作员 / 场景 / 备注（上次的值存在 `state.json`），开始 / 结束 / 预检按钮，标注按钮，录制中各话题频率和最大间隔，预检结果，勾选矩阵，最近的演示和质检结果。顶栏录制中显示红色标记。快捷键 F9 开始 / 结束，1 / 2 / 3 标成功 / 失败 / 丢弃（输入框里不响应；按键在 `recorder.hotkeys` 改）。
- 冒烟测试（2026-11-13，临时把 `root` 指到 `/tmp`）：真 `ros2 bag record` 录了 100 Hz 的 `/joint_states`，`ros2 bag info` 能读，质检正确报出「有期望频率但没消息」的话题；界面上 F9 开始 / 结束、3 丢弃都走通。

P2 范围内还没做的：录制前不提示 Foxglove 布局要重新导入（`analyze_vmc_bag.py` 集成已在 P3）。

待真机验收（16 节表格里的 P2 验收）：外置盘挂好后录 10 段演示，元数据完整、质检无断档；用 Foxglove 直接打开 MCAP，所有传感器有画面、模型实时动（`urdf_asset_server` 要开着）；实测展示 / 全量预设的码率（预检里显示 MB/min），确认 USB 带宽和磁盘写入跟得上。

### 16.4 P3 实现记录（2026-11-16）

与上表的差异（按使用者决定）：

- **SlimeVR 完整标定简化**：只做 I 姿 Full + T 姿 Mounting（保留 5 s 摆姿 → 3 s 保持、T 姿后朝向修正）；不做静态 / 动态「是否生效」检查，两步做完即 `calib.validated`。「仅验证」暂保留。原检查说明归档在 `station/docs/slimevr_calib_validation_archived.md`。
- **外参 / 安装位姿**：方案 A——界面可编辑 xyz/rpy，写 `data/extrinsics_overrides.yaml`，`extrinsics_tf` 热重载发 `/tf_static`（相机 / 雷达初值为 CAD 占位；手从 `hands.yaml` 读）。正式标定板流程未做。
- **因时手实测回读**：仍推迟（先做 viz / 参数面板 / 分析 / 外参）。

实现要点：

- 新模块 `viz`：勾选存在 `state.json` 的 `sensors_display`；写 `data/run/viz_relays.yaml`；服务 `viz_relay`（`station/nodes/viz_relay.py`）降帧转发，关掉的流从配置删除并退订。Foxglove 布局改为绑 `/viz/...`。
- 参数面板：`arm.set_params` 改 `hw_speed_ratio` 等，写入 `state.json`，经 supervisor `cmd_hooks` 传给 `arm_stack`；改了标 `pending_restart`。
- `rec.analyze`：对演示目录跑 `analysis/analyze_vmc_bag.py --bag … --out <dir>/analysis`，结果写回 `episode.json`。
- 新模块 `extrinsics` + 服务 `extrinsics_tf`；`hands_viz` 默认 `--no-mount-tf`，安装 TF 改由 `extrinsics_tf` 发，便于热更新。

### 16.5 真机修正（2026-11-18）

相对单独跑 `run_vmc_devices.sh` 时的差异与误报，按现场排查与操作反馈改了以下项（正文 5、8.2、8.3、8.7、9.3 已同步）：

1. **Linker udev 口位（当日）**：当时只插右手，CH340 在主板口 `1-4`，`ID_PATH=pci-0000:00:14.0-usb-0:4:1.0` → `/dev/hand_linker`。规则曾短暂写成 `1-2`（另一次插法），对不上就不会出固定名。安装 `sudo station/config/udev/install.sh` 后须手已枚举（有 `/dev/ttyUSB*`）；未插或掉线时固定名不存在属正常。因时手仍按 `1-10.4` 预留。**此后口位再次变更，现行见 16.7。**
2. **ARM_LOST 冻值误报**：旧逻辑「数值完全不变 0.3 s」在臂静止、以及 station + Foxglove 负载下 `/joint_states` 收包抖到 0.3–0.4 s 时会误报断电。`station.yaml` 的 `teleop.freeze_detect` 默认改为 `false`；失联只按实测停更（`lost_s`）和控制器 ping。可选打开冻值时须**仍在收包**（`freeze_rx_s`）才算。界面反馈灯与阈值一致。相关单测：静止相同值不丢联、收包间隙不当冻值、停更才丢联并可恢复。
3. **手套遥操按手独立**：点击「启动手套遥操」后，不要求两只手套都连上。`teleop-udp.py` / `teleop-uart.py` 左右回路各自看 `is_connected()`：连上哪只哪只跟，未连保持姿态（启动默认张开）。探测步骤只记录在线情况，单只或暂时都无仍继续启动。
4. **因时手串口未插不再挡启动**：原先 `glove_teleop` 的 `exclusive` 用 `dev:/dev/hand_inspire`，设备不存在即「受阻」。改为 `odev:`（可选设备）；UART 下手套串口同样 `odev:`。自检 `inspire_hand` 设 `missing_level: warn`。脚本在因时手串口打不开时回退仿真话题，仍可单侧遥操 Linker。`resources` 新增 `odev:` 类型；相关单测：`odev` 缺失可启动、`dev` 缺失仍拦截。

改配置 / 规则后需重装 udev（若改了规则）并**重启 station 后端**才生效；手套脚本改动需停再启 `glove_teleop`。

### 16.6 界面与腕部相机（2026-11-19）

相对原「Foxglove 含火柴人 + 腕部 RGB」约定的变更：

1. **显示名与外观**：NiceGUI / API 标题改为「数据采集系统」；深色科技风 CSS（包名仍为 `station`）。
2. **火柴人**：日常在数据采集系统标签页上方可旋转 3D 预览（`GET /api/skeleton/bones` ← `skeleton.ui_bones`）。Foxglove 布局默认隐藏 `/slimevr/skeleton/markers`；话题与录制仍保留。标定文案改为对照上方预览。
3. **腕部 RealSense**：`bringup_vmc_devices.launch.py` 两台腕部 `enable_color:=false`、`enable_infra1/2:=true`（深度仍开）。`sensors.yaml` / `viz` 默认显示 / `showcase` 录制改为 `infra1`+`infra2`；深度外参话题改为 `.../extrinsics/depth_to_infra1`。Foxglove 腕部图像默认 `infra1`，可改选 `infra2`。

生效：重启后端与 `arm_stack` / `viz_relay`；Foxglove 重新导入布局。若红外 `.../compressed` 话题本机未出现，再改为绑 raw 图。

### 16.7 Linker / 因时手 udev 口位（2026-11-19）

现象：控制面板里「灵心巧手 Linker 驱动」报 `/dev/hand_linker 不存在`（受阻），「手套遥操」因依赖未就绪一并受阻。

原因：规则仍绑主板口 `1-4`，但该口已被 **SlimeNRF**（`1209:7690`）占用；右手 CH340 实际在 **`1-2`**。Genesys Hub 也从主板 `1-10` 挪到 **`1-3`**，因时手预留口从 `1-10.4` 变为 **`1-3.4`**。CH340 无序列号，只能按 `ID_PATH` 绑定，口位不对就不会出 `/dev/hand_*`。

现行绑定（与 `station/config/udev/99-station-hands.rules`、`hands.yaml` 注释一致）：

| 固定名 | 物理口 | `ID_PATH` |
| --- | --- | --- |
| `/dev/hand_linker` | `1-2` | `pci-0000:00:14.0-usb-0:2:1.0` |
| `/dev/hand_inspire` | `1-3.4` | `pci-0000:00:14.0-usb-0:3.4:1.0` |

约定：右手不要再插回主板口 `1-4`（留给 SlimeNRF）。`hands.yaml` 里路径保持 `/dev/hand_linker` / `/dev/hand_inspire`，**只改规则里的 `ID_PATH`**。

改完后须：`sudo station/config/udev/install.sh`（手已插上、有 `/dev/ttyUSB*`）→ 确认 `ls -l /dev/hand_linker` → **重启 station 后端**再启驱动。

下次换口或再报「固定名不存在」时（操作员步骤亦见 `STATION_操作说明书.md` §14.1）：

1. `lsusb | grep 1a86`、`ls -l /dev/ttyUSB* /dev/serial/by-path/` — 确认 CH340 已枚举  
2. `udevadm info -q property -n /dev/ttyUSBx | grep ID_PATH=` — 读现插口（两只手都插时对照串口清单分清左右）  
3. 改 `99-station-hands.rules` 对应行的 `ID_PATH`，同步本表与 8.2  
4. `sudo station/config/udev/install.sh` → 核对 `/dev/hand_*` → 重启后端  

### 16.8 手套工程迁移到 `/home/guoen/projects/1`（2026-11-19）

旧工程 `/home/guoen/projects/double-hand-web` 已整仓删除；中间曾短暂指向不完整的 `glove_teleop`（缺 `linker-hand/` / `inspire_hand_485_ros2/` 内容），后整仓重新导入为 **`/home/guoen/projects/1`**（遥操脚本、标定、Linker SDK install、左手 / Linker URDF 齐全）。上位机与脚本侧同步如下。

**路径（配置）**

| 项 | 新值 |
| --- | --- |
| `paths.glove_project`（`station/config/station.yaml`） | `/home/guoen/projects/1` |
| ROS `workspaces` 中 Linker SDK | `/home/guoen/projects/1/linker-hand/linker_hand_ros2_sdk/install` |
| 标定（`hands.yaml`） | `/home/guoen/projects/1/hand_calibration_udp_{left,right}.json` |
| 因时左手 URDF / `package_root` | `.../1/inspire_hand_485_ros2/urdf/inspire_hand_l/...` |
| Linker L6 右手 URDF / `package_root` | `.../1/linker-hand/linkerhand-sim/.../urdf/l6/right` |
| 服务 `glove_teleop` 的 `cwd` | `${paths.glove_project}`（即 `/home/guoen/projects/1`） |
| 录制 `code_files` 中的遥操脚本 | `${paths.glove_project}/teleop-udp.py`、`teleop-uart.py` |

**脚本（手套工程内）**

- 在 `/home/guoen/projects/1/teleop-udp.py`、`teleop-uart.py` 按 8.6 恢复只读 `GloveRawPublisher`：发 `/glove/<left|right>/adc`（`JointState`）与 `/glove/*/status`（JSON，1 Hz），供 station 掉线监测与录制。
- 兼容文件名 `teleop_udp.py` / `teleop_uart.py` / `teleop-udp,py` / `teleop-uart,py` 改为指向上述主脚本的符号链接（station 启动命令仍用带连字符的主文件名）。

**文档与注释**

- 正文 1.3、4.5、5、8.2、8.4、8.6、14.1 中的工程路径改为 `/home/guoen/projects/1`（服务名仍叫 `glove_teleop`，勿与工程目录混淆）。
- `station/modules/glove/frames.py`、`calib.py` 注释中的脚本路径同步。

**udev（未改口位，仅核对）**

- `station/config/udev/99-station-hands.rules` 已与 8.2 / 16.7 一致：Linker `1-2` → `/dev/hand_linker`，因时 `1-3.4` → `/dev/hand_inspire`。
- 本机已安装规则与仓库文件一致；当日核对：`/dev/hand_linker` → `ttyUSB0`（`ID_PATH=...-usb-0:2:1.0`）；因时手未插时 `/dev/hand_inspire` 不出现属正常。

**生效**

改配置后**重启 station 后端**；手套脚本改完后停再启服务 `glove_teleop`。旧 Web UI（:5000）仍不要与 station 同时开。若工程目录以后改名，只改 `paths.glove_project`、`hands.yaml` 绝对路径与 ROS 工作空间列表中的 Linker install 路径。

---

## 17. 风险与待确认

| 项 | 说明 | 何时确认 |
| --- | --- | --- |
| 两只手的安装位姿 | 已按 mesh 包围盒估算写进 `hands.yaml`（16.2）；绕法兰 z 的朝向没有依据，对照实物调 | P1 真机验收 |
| 因时手型号与换算 | 按左手型号 `inspire_hand_l`，换算同 `Hand_state.cpp`、下限按左手 URDF；对照实物核对 | P1 真机验收 |
| Linker 0–255 → 关节角 | 按 URDF 限位线性映射，255 = 张开；拇指侧摆方向待核对 | P1 真机验收 |
| UDP 与 UART 的标定是否通用 | 默认共用；如读数有偏差再分开 | P1 |
| 因时手只有命令没有实测 | 模型显示的是命令值；实测回读放 P3 | P3 |
| T 姿下胸部 mounting yaw | 7.6，姿势不改，用「鞠躬」验证项积累数据后再评估 | 积累几次标定后 |
| SlimeVR 坐标轴 | 已解决：朝向按每次 T 姿自动求（16.2）；默认矩阵按 −Z 前 | — |
| 断电信号 | 重新上使能的第一帧已核实（16.2）。冻值检测已默认关闭（16.5）；真断状态帧仍缺 `/arm_status`。恢复上电无跳变待受控断电测试 | P1 真机验收 |
| udev 按物理口绑定 | 换 USB 口或 Hub 换主板口后固定名就不对，要改规则里的 `ID_PATH` 并重装；未插设备时固定名本来就不存在（8.2、16.7；操作说明 §14.1） | 每次改接线 |
| 手套工程目录名 | 当前根目录为 `/home/guoen/projects/1`；若以后改名，只改 `station.yaml` 的 `paths.glove_project` 与 `hands.yaml` / ROS 工作空间路径 | 改名时 |
| `gradlew` 启动慢 | 几十秒；就绪以 21110 可连为准，超时 120 s | P0 |
| USB 带宽 | 两台 RealSense（双红外 + 深度，无 RGB）+ Orbbec 同时出图，加两只手的 USB 串口；录制默认压缩 | P2 真机验收 |
| 腕部红外 compressed | 依赖 image_transport 是否出 `.../infra*/image_rect_raw/compressed`；若无则改绑 raw | 真机核话题 |
| 雷达点云体积 | `/LIDAR/POINTS` 按 10 Hz 录，码率看预检里的 MB/min 实测 | P2 真机验收 |
| 外置盘 | 演示只存外置盘；没挂载就录不了。外置盘的写入速度要跟得上全量预设 | P2 真机验收 |
| SolarXR 协议版本 | 生成代码与 Server 版本绑定；Server 升级时重新生成 | 每次升级 SlimeVR |
| flatc 22.10.26 | 已用它生成代码入库；Server 升级重新生成时再下载（`station/third_party/solarxr_py/README.md`） | 每次升级 SlimeVR |
