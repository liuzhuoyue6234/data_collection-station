# SlimeNRF（nRF52840）接收性能测试

更新：2026-12-01。  
相关：[`slimevr_tracker_timeout_usb_interference.md`](slimevr_tracker_timeout_usb_interference.md)、脚本 `analysis/nrf_rx_perf.py`、结果目录 `analysis/nrf_rx_runs/`。

## 目的

在增减不同数量或类型的外设（相机、手套、无线热点等）时，测量动捕接收器 **SlimeNRF（nRF52840，USB `1209:7690`）** 的接收表现，判断该外设对接收成功率的影响。

---

## 指标含义：固件成功率 vs TPS%

脚本经 SolarXR（`ws://127.0.0.1:21110`）订阅各无线追踪器。两条「成功率」量的是同一条链路上的**不同环节**：

```text
追踪器 ──射频──► SlimeNRF 固件 ──USB──► SlimeVR Server ──► TPS
                 ▲                        ▲
            固件成功率                  TPS成功率
         (1 − packet_loss)         mean_tps / 期望Hz
```

| 指标 | 含义 | 计算 |
| --- | --- | --- |
| **TPS** | Server 侧实测旋转包率（端到端，含 USB 送达） | SolarXR 上报的 `tps` |
| **TPS 成功率** | 相对期望包率的端到端成功率 | `min(mean_tps / 期望Hz, 1)`，默认期望 100 Hz |
| **固件成功率** | 接收器固件窗口统计的「空口侧」成功率 | `1 − packet_loss`（状态包字段） |
| **OK% / 超时%** | 采样中 `OK` / `TIMED_OUT` 占比 | 约 2 s 无旋转包即超时 |
| **RSSI** | 信号强度（dBm） | 固件/状态上报 |

| 组合 | 怎么读 |
| --- | --- |
| 两者都高（≳95%） | 射频与 USB/主机都正常 |
| **固件高、TPS 低（缺口大）** | 空口大体还在，问题多半在 **USB / 主机调度 / Server** |
| 固件也明显掉 | 更像 **射频侧**（同频干扰、距离、多机碰撞） |
| 固件窗口「看起来还行」 | 不可等同真实空口成功率——更新慢、窗口稀疏，丢状态包时还会冻住旧的好数值 |

**对照外设影响时，以 TPS 成功率和最差单颗为准**；固件成功率与「固件% − TPS%」缺口只作辅证（判断问题在空口还是主机侧）。

---

## 用法

### 前提

1. 插入 SlimeNRF 接收器（口位见下文；勿与 CH340 共 Hub）  
2. 打开追踪器电源  
3. 启动 Station / SlimeVR Server（监听 21110）

```bash
cd ~/vmc_tracker
./station.sh
```

### 单次测量

```bash
# 基线（尽量少外设；label 必须反映真实条件，勿把满站标成 baseline）
.venv/bin/python analysis/nrf_rx_perf.py --label baseline --duration 30

ls analysis/nrf_rx_runs/
.venv/bin/python analysis/nrf_rx_perf.py --label +gloves --duration 30 \
  --compare analysis/nrf_rx_runs/<时间戳>_baseline.json
```

测量中可轻轻晃追踪器。结果 JSON 写在 `analysis/nrf_rx_runs/`（已 gitignore）。  
损坏/截断的 FlatBuffers 帧会跳过并计入 `parse_errors`，不中断整次测量。

### 交互扫参 / 实时盯盘

```bash
.venv/bin/python analysis/nrf_rx_perf.py --sweep --duration 20
.venv/bin/python analysis/nrf_rx_perf.py --live
```

### 建议扫参顺序

`baseline` → 每次只改一项外设 → 再拔回 `baseline`。  
**同一次开机内**做完对照，避免跨时段把「会话/射频状态」当成拓扑效应。  
硬对比只采信 **feed ≳ 500 且重连 = 0**；稀疏采样或多次重连的组标\*，不参与定因。

---

## 主机与 USB 拓扑（2026-11-30）

机型：联想扬天 **M460-20IAB**（`90SB0029CD`）。  
CPU / 内存 / GPU：i7-12700F（20 线程）+ 32 GB + RTX 3060。  
板载网：RTL8125 2.5GbE（`enp3s0`，机械臂网段）。  

面板：前 4×USB-A 3.x + 1×Type-C；**后 4×USB 2.0 only**（相机 / WiFi / 雷达 USB 网卡勿插后口）。

### USB 控制器（两颗）

| 控制器 | PCI | 总线 | 原计划用途 |
| --- | --- | --- | --- |
| Intel Alder Lake XHCI | `00:14.0` | Bus 001（USB2）/ Bus 002（USB3，`20000M/x2`） | 相机、WiFi、雷达网卡、CH340、键鼠 |
| **Renesas uPD720201**（PCIe 扩展卡） | `04:00.0` `1912:0014` | Bus 003（USB2，4 口）/ Bus 004（USB3 Gen1 5Gbps，4 口） | 原定 SlimeNRF 独占 |

加卡动机：动捕与相机/CH340 分属不同 XHCI，减少共控制器争用。  
**11-30 实测：仅迁控制器并不能恢复满血；口位定论暂停，见下文总结。**

### 传感器与数据量（算力通常够）

| 源 | 量级 | 说明 |
| --- | --- | --- |
| 三相机合计（保守偏高） | ~1.7 Gbps | 共挂板载 USB3 有源 Hub（上行 5 Gbps）可承受 |
| SlimeNRF 8×~100 Hz | ≪0.1 MB/s | |
| 2×CH340 @115200 | ≪0.03 MB/s | 伤的是调度，不是吞吐 |
| 手套 UDP | ≪0.01 MB/s | |

粗估满载约 7–9 个核当量 / 20 线程。  
**但** `stress-ng --cpu` 实测可把 TPS% 打掉约 52 pp（固件%不变）→ 满核争用会单独伤害主机侧动捕路径；排查时不要在 CPU 压力测试下采基线。

---

## 接线建议（2026-11-30 修订）

> 「Renesas = 动捕保护区」**尚未被验证为已解决问题**。在重新做出可重复的 ≥98% 干净基线前，口位以「可复现、少插拔」为准，而非教条迁卡。

### 原则

1. **先找回可重复的干净基线**，再谈迁卡 / 隔离外设。  
2. **三相机留在板载 USB3 Hub**，不要迁到 Renesas（板载根更宽；卡上 Bus 004 仅 5 Gbps）。  
3. **CH340 尽量不与接收器共 Hub**；若动捕在 Intel，可考虑 CH340 上卡或后口。  
4. **手套热点锁定 5 GHz**；禁止 2.4 GHz AP（11-29 同频组 TPS% ~50%，全场最重）。  
5. **RTL8822BU**：历史满血时棒已在，且可工作在 5 GHz → **不宜再当「干净口仍差」的主因**；仍避免 2.4G 模式。开 / 关热点时断连见下文「开 / 关热点导致 SolarXR 断连」。  
6. 需要拉距时用 **USB2 延长线只挂接收器**，线上勿再挂其它设备。

### 口位表（工作假设，待满血复验）

**PCIe 卡挡板（P1–P4）**

| 口 | 设备 |
| --- | --- |
| P1 | 可选：SlimeNRF（若复验证明卡路径不差于 Intel） |
| P2–P4 | 空，或备选迁 CH340（P1 仍尽量只留给接收器） |

**主机前面板**

| 口 | 设备 |
| --- | --- |
| F1（优先 Gen2） | 有源 USB3 Hub → 左腕 D435i、头 Gemini 335Lg、右腕 D435i |
| F2 | RTL8822BU（仅 5 GHz） |
| F3 / F4 | 闲置或临时插接收器做对照 |
| Type-C（FC） | AX88179 雷达网卡 |

**主机后面板（USB2）**

| 口 | 设备 |
| --- | --- |
| R1 / R2 | Linker / Inspire 的 CH340 |
| R3 | 键鼠小 Hub |
| R4 | 空 |
| 板载 RJ45 | 机械臂 |

换 CH340 口后须重绑 udev：

```bash
udevadm info -q property -n /dev/ttyUSB0 | grep ID_PATH=
sudo station/config/udev/install.sh
ls -l /dev/hand_linker /dev/hand_inspire
```

---

## 开 / 关热点导致 SolarXR 断连（已定因，2026-12-01）

| 组 | feed 帧 | 重连 | 解读 |
| --- | ---: | ---: | --- |
| `+2.4ghz_hotspot` | 291 | 0 | 会话稳，同频射频把 TPS 打到 ~50% |
| `+5GHZ_hotspot` | 21 | 4 | 会话碎：Server 运行中切了网络（见下） |
| `+all5g_but_gloves` | 284 | 0 | 热点先开好再测 → 稳 |
| `baseline_pcie+5G`（11-30） | 44 | 1 | 同上，测量中切过网络 |

**根因是 SlimeVR Server 的 UDP 发现广播 bug，不是 5 GHz 射频，也不主要是 USB 重枚举。**

1. `TrackersUDPServer` 在启动时只算一次网卡广播地址（如客户端模式下 `wlx…` 的 `192.168.121.255`）。
2. 把网卡从客户端切成 AP（`GON-5G` / `Hotspot`），旧地址消失，向它发送抛 `SocketException: 网络不可达`。
3. 旧代码在异常前没更新 `prevPacketTime`，又跳过了带 250 ms 超时的 `receive` → **无休眠忙循环**，每次带完整堆栈写日志。
4. 只用 SlimeNRF（USB）时没有 UDP 追踪器，该发现循环一直在跑，所以必中。

证据：11-30 19:19 切到 `GON-5G` 后，`~/.local/share/dev.slimevr.SlimeVR/logs/slimevr-server_2026-11-30_19-26-37_*.log` 约 2 分钟写满 ~90 MB（32k 次「网络不可达」）；之后 21110 无监听，脚本报 `no close frame received or sent` 且重连后无数据。

**修复（12-01）：**

- `TrackersUDPServer.kt`：每轮重新获取广播地址；单地址发送失败单独捕获、不打断计时；同类警告 30 s 内最多一条。
- `SLIMEVR_UDP_DISCOVERY=0` 关闭发现广播；`station.yaml` 的 `slimevr_server` 已默认设置（只用 SlimeNRF，不需要它）。接 WiFi 追踪器时删掉这一项。
- 改动需要**重启 SlimeVR Server**才生效。

**操作顺序（保险）：** 先开好 5 GHz 热点（或切好要用的网络），再启动 SlimeVR Server；测量 / 采集中不切换网络。切了就重启 Server，并把该组标为不可信。

---

## 2026-11-30 总结（PCIe 卡 / 口位 / 忙闲对照）

### 一句话

**加 PCIe 卡并把接收器迁到 Renesas，没有解决掉速；「干净口仍差」主因也不是 5 GHz 网卡或「系统太闲」。可重复的较好干净组约 84% TPS，仍低于 11-29 的 99.5%；CPU 打满会单独重伤主机侧 TPS。**

### 关键实测（稳会话）

| 条件 | 接收器 | 外设 | TPS% | 固件% | 缺口 | feed |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| baseline（11-29） | Intel | 少外设 | **99.5%** | 94.3% | +5 | 296 |
| +all_but_gloves（11-29） | Intel | 满站 | 70.0% | 92.5% | +23 | 296 |
| baseline_pcie | Renesas | **满站**（标签误像基线） | **74.3%** | 89.9% | +16 | 593 |
| baseline_pcie1 | Renesas | 键鼠+8822 | 40.1% | 92.5% | +52 | 593 |
| A pcie_no_wifi | Renesas | 仅键鼠 | 23.6% | 91.2% | +68 | 548 |
| B intel_clean | Intel | 仅键鼠 | 51.0% | 89.5% | +39 | 436 |
| C intel_wifi_back | Intel | 键鼠+8822 | 17.6% | 88.8% | +71 | 575 |
| baseline_re（重启后） | Intel | 键鼠+8822 | 39.7% | 86.7% | +47 | 296 |
| **idle_baseline** | Intel | 键鼠+8822 | **83.7%** | 89.8% | **+6** | 593 |
| **idle_stress_cpu** | Intel | 同上 + `stress-ng --cpu` | **32.0%** | 89.8% | **+58** | 593 |

\* 省略：`baseline_pcie+5G`、B 复测/back 等 feed 过少或重连组——不参与定因。

### 已否决 / 弱化的说法

| 说法 | 判定 | 依据 |
| --- | --- | --- |
| 迁到 PCIe 卡即可躲开相机/CH340 争用并恢复满血 | **否决** | 满站加卡仅 74%（相对旧满站 +4 pp）；卡上/Intel 干净组午后更差 |
| 「只插接收器」仍差 → 一定是扩展板 USB 口的问题 | **否决为主因** | 差组多次在 **Intel**；满站好组反在 Renesas 独占；卡上空总线可 suspended |
| 拔掉 8822BU 就能救干净口 | **否决为主因** | A 拔棒后更差（24%）；历史满血时棒已在；棒可在 5 GHz；后来 idle 有棒仍 84% |
| 满外设 > 干净 → 系统忙（退出 C-state）有益 | **否决** | `stress-ng --cpu`：TPS 84%→32%，固件不变；方向相反 |
| 午后「干净必然 ~40%」 | **弱化** | 重启并稳定后 `idle_baseline` 达 **83.7%**；说明跨时段/会话混淆很大 |

### 仍成立的结论

1. **对照看 TPS%，用「固件% − TPS%」缺口判断段落**  
   - 缺口小（如 idle +6 pp）：链路较健康  
   - 缺口大且固件仍 ~90%（如 stress +58 pp）：崩在主机侧  
2. **CPU 算力争用会伤害动捕 TPS**（固件可完全不动）。  
3. **2.4 GHz 热点同频干扰仍是 11-29 全场最重**（TPS% ~50%）；5 GHz 热点的「会话碎」是 Server 运行中切网络触发的 UDP 广播 bug（12-01 已修），不是缺公网。  
4. **标签必须诚实**：`baseline_pcie` 实际是满站；误标会导致错误对照。  
5. **扩展板**：未证明有害，也未证明能救命；拆卡对照优先级低于「同开机内可重复基线 + 单变量扫参」。

### idle 组补充

- `idle_baseline`：右臂等接近满血（96–100%），**腰/胸偏弱（57%/69%）**——优先当单颗/位姿问题，不是整机拓扑腰斩。  
- 与 `baseline_re` 同结构却 40%→84%，说明 **插拔/会话/时间** 本身就是巨大噪声源。

### 建议下一步

```text
1. 复测 idle_baseline（确认 ~84% 可重复；盯腰/胸）
2. 同一次开机：干净 → 只加 1 路相机推流 → +CH340（不要用 stress-ng 模拟「忙」）
3. 若干净可稳定 ≥98%：再测 Renesas 独占 vs Intel，决定动捕是否上卡
4. 若干净卡在 ~85%：查腰/胸追踪器、接收器、现场 2.4G；扩展板仅作拆卡对照
```

### 当日文件索引（`analysis/nrf_rx_runs/`）

| 文件 | label |
| --- | --- |
| `20261130_155201_baseline_pcie.json` | 满站@Renesas（误标 baseline） |
| `20261130_155613_baseline_pcie+5G.json` | 满站+5G\* |
| `20261130_161427_baseline_pcie1.json` | 近干净@Renesas+8822 |
| `20261130_162200_baseline_pcie_no_wifi.json` | A 卡上无 WiFi |
| `20261130_162445_baseline_intel_clean.json` | B Intel 干净 |
| `20261130_162600_baseline_intel_clean.json` | B 复测（feed 少） |
| `20261130_162749_baseline_intel_clean_back.json` | B 换口\* |
| `20261130_163017_baseline_intel_wifi_back.json` | C Intel+8822 |
| `20261130_172557_baseline_re.json` | 重启后 Intel+8822 |
| `20261130_174547_idle_baseline.json` | idle 基线 ~84% |
| `20261130_174739_idle_stress_cpu.json` | idle+CPU stress ~32% |

---

## 2026-11-29 实测摘要（加卡前）

每组约 30 s；期望包率 100 Hz。条件名以**文件名**为准（其中 `+2.4ghz_hotspot` 文件内部 `label` 曾误写成 `+5ghz_hotspot`）。  
**当时尚未加 PCIe 卡**，SlimeNRF 与 CH340/相机等同在 Intel XHCI。

命名约定：

- `head_camera_self`：头顶相机**直插主机**（未走拓展坞）  
- `*ghz` / `5g`：无线网卡处于**热点模式**（非 WiFi 客户端）；开热点后主机无公网  
- `+2.4ghz`：热点工作在 2.4 GHz（与动捕同频）  
- `+5GHZ` / `+all5g_*`：热点工作在 5 GHz  
- `+two_hands`：启动上位机**灵巧手驱动**与**手套遥操**两个服务；Bus 001 上可见两颗 CH340，但**左手与手套均未上电**（非「双手硬件全开」）  
- `+LIDAR_arms`：启动雷达 + 臂  
- `+all_but_gloves`：三相机 + 雷达 + 两只灵巧手 + 臂（**未开手套**）  
- `+all5g_but_gloves`：同上全套传感器，并打开 **5 GHz 热点**（仍未开手套）  

### 汇总

| 条件 | 平均 TPS | TPS 成功率 | 固件成功率 | feed 帧 | 重连 | 相对基线 |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| baseline | 116.9 | 99.5% | 94.3% | 296 | 0 | — |
| +arms | 120.6 | 99.5% | 94.9% | 296 | 0 | ≈0 |
| +head_camera（经坞） | 126.6 | 100% | 94.8% | 296 | 0 | ≈0 |
| +head_camera_self（直插） | 116.9 | 90.0% | 94.8% | 296 | 0 | −9.5 pp（左手 20%） |
| +left_camera | 137.4 | 100% | 95.3% | 296 | 0 | ≈0 |
| +right_camera | 93.7 | 87.2% | 94.2% | 296 | 0 | −12.3 pp（右大臂 30%） |
| +right_hand | 104.4 | 95.6% | 94.2% | 296 | 0 | −3.9 pp |
| +two_hands† | 75.2 | 75.2% | 94.9% | 296 | 0 | −24.3 pp |
| +LIDAR_arms | 114.3 | 97.3% | 91.7% | 296 | 0 | −2.2 pp（左小臂 82%） |
| +all_but_gloves | 70.0 | 70.0% | 92.5% | 296 | 0 | −29.5 pp（左小臂 53%） |
| +all5g_but_gloves | 92.3 | 84.6% | 92.0% | 284 | 0 | −14.9 pp |
| **+2.4ghz_hotspot** | **50.3** | **50.3%** | 94.1% | 291 | 0 | **−49.2 pp** |
| +5GHZ_hotspot* | 121.7* | 94.4%* | 92.5% | **21** | **4** | 数据不可信 |

\* 稀疏采样假象；无线网卡 USB 设备号由 002 变为 016（重新枚举）。  
† 条件纠正：仅开灵巧手驱动 + 手套遥操服务，左手与手套未上电；USB 上仍枚举两颗 CH340。

早期单外设组 **超时% = 0**；后几组偶发短超时（`+LIDAR_arms` 约 0.6%、`+all5g_but_gloves` 约 1.4%），主差异仍是 TPS 掉速，不是 GUI「连接超时」跳变。

### 结论（按影响强弱）

1. **2.4 GHz 热点（同频）— 全场最重**  
   USB 树与基线相同，平均 TPS 117→50 Hz；右小臂 TPS 成功率仅 28.5%。主因是射频同频干扰。

2. **全套传感器（未开手套）— 全身掉速**  
   `+all_but_gloves`：平均 TPS 70 Hz、成功率 70%（左小臂约 53%）。Bus 001 两颗 CH340 + Bus 002 三相机/雷达，与 `+two_hands`（75%）同量级，复合负载略更差。  
   叠 5 GHz 热点后（`+all5g_but_gloves`）成功率回升到 84.6%、0 重连——相对 2.4G 同频仍轻得多；此前单独 `+5GHZ_hotspot` 的断连是 Server 运行中切网络触发的 UDP 广播 bug（见「开 / 关热点导致 SolarXR 断连」），而非「全套+5G 必挂」。  
   **加 PCIe 后同拓扑复测（`baseline_pcie`）仅升到 74.3%** → 控制器隔离收益很小；详见上文「2026-11-30 总结」。

3. **灵巧手/手套相关服务与 CH340 — 全身掉速（优先隔离对象）**  
   `+two_hands`（服务已启、左手与手套未上电）：平均 TPS 75 Hz，八颗约 66–90%。Bus 001 上多两颗 CH340，与当时 SlimeNRF **共控制器**，符合既有 USB 干扰结论——**即便末端未上电，枚举在总线上的 CH340 仍可能拖累接收**。  
   量级大于多数「单相机」组 → 接线优先级：**先让 CH340 离开接收器所在控制器/Hub**，再谈相机口位。  
   卡后 CH340 已不共控制器，但满载仍差 → CH340 的影响里至少有一部分是 **EMI/主机负载**，不只是共 XHCI。

4. **右摄 / 头摄直插 — 单颗重伤**  
   - `+right_camera`：右大臂约 30%  
   - `+head_camera_self`：左手约 20%，其余接近满血  
   - 同款头摄经拓展坞（`+head_camera`）反而全绿 → **口位/供电路径比「有没有相机」更关键**

5. **基线 / +臂 / 坞头摄 / 左摄 / +雷达+臂 — 接近无影响或轻微**  
   前几组 TPS 成功率 ≥ 99.5%；`+LIDAR_arms` 97.3%（左小臂约 82%），整体可接受。

### 固件成功率与 TPS 为何常不同步

见文首「指标含义」。11-29 多数掉速组固件仍 92–95%、TPS 已掉 → 当时已指向 USB/主机或统计滞后。  
11-30 在 `idle_stress_cpu` 上再次确认：固件% 可完全不变而 TPS% −52 pp → **主机侧争用**可单独造成大缺口。  
固件明显下滑时才优先查射频；缺口大而固件仍高时优先查 USB/调度/Server。

---

## SlimeVR Server 是否必须联网？

**不需要。**

动捕链路是本机环路：

```text
无线 IMU → SlimeNRF USB → SlimeVR Server → SolarXR ws://127.0.0.1:21110
```

不经过公网。`station.yaml` 里 Server 以 `./gradlew … --offline` 启动。

**证据：** 开 2.4 GHz 热点后主机无外网，该组仍采满 291 帧、0 次重连——断网照常工作。

### 为何 +2.4G 不断连、+5G 断连？

| | +2.4G 热点 | +5G 热点 |
| --- | --- | --- |
| 公网 | 无 | 无 |
| 射频 | 同频，TPS 腰斩 | 异频，按理干扰应更弱 |
| SolarXR 会话 | 稳定（0 重连） | 重连 4 次，仅 21 帧 |
| 原因 | 射频干扰 | Server 运行中切网络 → UDP 发现广播忙循环拖垮 Server（12-01 已修），**不是缺公网** |

脚本在 WebSocket 中途关闭时会在测量窗口内自动重连并保留已采数据；但若 Server 已被拖垮，重连也收不到数据。断连报错不等于「Server 必须联网」。

---

## 操作注意

1. `--compare` 必须填 `ls analysis/nrf_rx_runs/` 看到的**真实文件名**。  
2. 先跑通真正的干净基线（label 如实；尽量少外设），**同一次开机内**再加外设对照。  
3. label 与文件名保持一致（见 2.4G 误标、11-30 把满站标成 `baseline_pcie`）。  
4. 只采信 feed 充足且重连=0 的组；会话碎的组不比射频/拓扑。  
5. 热点锁定 **5 GHz**；禁止 2.4 GHz AP。**先开热点再启 SlimeVR Server**，测量中不切网络。  
6. 排查基线时不要并行 `stress-ng --cpu` / 满核编译。  
7. CH340 尽量不与接收器共 Hub；换口后更新 `99-station-hands.rules` 并 `install.sh`。  
8. 动捕口位（Intel vs Renesas）以可重复满血复验为准，勿把「已迁卡」当成已修复。

---

## 文件索引

| 路径 | 说明 |
| --- | --- |
| `analysis/nrf_rx_perf.py` | 测量脚本 |
| `analysis/nrf_rx_runs/` | JSON 结果（不入库） |
| `station/docs/slimevr_tracker_timeout_usb_interference.md` | 超时跳变 / USB 干扰定因 |
| `station/config/udev/99-station-hands.rules` | CH340 按物理口固定名 |
| `STATION_操作说明书.md` §14 / §14.1 | 常见问题与口位约定（历史主板口 1-4 叙述；现行以本文「接线定版」为准） |
