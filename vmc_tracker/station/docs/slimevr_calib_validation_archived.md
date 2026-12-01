# SlimeVR 标定「是否生效」检查（已从完整标定流程中撤下）

更新：2026-11-16。

完整标定（`calib.start mode=full`）现改为与官方上位机一致：只做两步 reset（I 姿 Full、T 姿 Mounting），
做完即置 `calib.validated = true`，**不再**做静态 / 动态「标定是否真的生效」判定。

「仅验证」（`mode=verify_only`）仍保留，仍走下面的动态项；判定函数仍在
`station/modules/calibration/checks.py`，姿势阈值仍在 `config/poses/slimevr_tpose_up.yaml`。
后续若要加回完整标定里的生效检查，以本文 + 上述文件为准。
删掉原因：elbow_flex经常标定失败，而且标定失败后未提供修复办法，只能重新标定
---

## 原完整流程（P1，2026-11-13）

| 步骤 | 内容 | 通过条件 |
| --- | --- | --- |
| 0 准备 | STOP、配置检查、骨骼数据 | 全部满足 |
| 1 Full reset | 5 s 摆姿 → 3 s 保持 → `full_calibrate` → 确认段采样 | 保持偏 ≤ 8°；确认段晃动 ≤ 8°；双臂朝下（静态 I 姿） |
| 2 Mounting reset | T 姿抬平门控 → 同上 → `mounting_calibrate` → 确认段；两臂连线求 yaw | 确认段未乱动；骨骼有变化或 T 姿检查过；T 姿水平朝向 / 仰角 |
| 3 动态验证 | 前平举、屈伸肘、前臂旋转、鞠躬、与 vmc_receiver 对照 | 每项误差低于阈值 |
| 4 完成 | 写记录，`calib.validated = true` | — |

### 为什么曾有确认段

P1 初版倒计时一结束人就放下手臂，向导 0.8–1.7 s 后才采样，T 姿检查误报 20–80°。
确认段要求 reset 后继续保持约 1 s 再采；确认段里动了要求重做，不直接判 mounting 错。

### 静态检查（原 7.4-A，`checks.static_targets` / `tpose_targets`）

| 姿势 | 期望 |
| --- | --- |
| I 姿 | 大臂、小臂朝 −Z，误差 < 10° |
| T 姿 | 水平：左 +Y、右 −Y < 10°；仰角 ±25°（超了提示姿势，不是 mounting） |

Mounting 另有：发送前后臂方向变化 ≥ 2°（否则可能被 SlimeVR 拒绝）；确认段仰角变化 ≤ 8°。

### 动态检查（原 7.4-B，`checks.EVALUATORS`）

| 动作 | 期望 | 能查的问题 |
| --- | --- | --- |
| 前平举 | 抬平帧里大/小臂与 +X 中位夹角 < 10° | 上臂 / 前臂 mounting yaw |
| 屈伸肘 | 幅度 ≥ 40°；小臂偏出竖直面 95 分位 < 10° | 前臂 mounting |
| 前臂旋转 | 手转 ≥ 60°；转轴与小臂夹角中位 < 20°；小臂方向变 ≤ 15° | 手 / 前臂扭转对齐 |
| 鞠躬 | 前倾 ≥ 20° 帧里侧向偏角中位 < 10°；朝后倒不通过 | 胸部 mounting yaw |
| 与②对照 | ① 相对胸口 vs `/slimevr/human_dirs`，95 分位 < 5° | 接收器换算 |

左右臂分别判。采不到有效数据记不通过。

### 相关代码位置（仍在仓库，完整标定不再调用）

- `station/modules/calibration/checks.py`：全部判定
- `station/config/poses/slimevr_tpose_up.yaml`：`full_reset.check`、`mounting_reset.check`、`dynamic.items`
- `station/tests/test_p1.py`：`test_tpose_check_*`、各 `checks.*` 单测仍覆盖判定函数

### 2026-11-16 之后完整标定保留的部分

- reset 前：5 s 摆姿势 → 连续 3 s 保持不动（含 T 姿仰角门控）
- Mounting 后：短确认采样 + 两臂连线朝向修正（`heading_from_tpose`）
- 不再：I/T 静态通过条件、confirm 段「动了 / 被拒」失败、完整标定末尾的动态验证项
