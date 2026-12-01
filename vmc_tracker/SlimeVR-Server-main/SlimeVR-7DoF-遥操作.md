# SlimeVR 8-IMU → 7-DoF 机械臂遥操作：分析、改动与标定

- 工程目录：`/home/yy/SlimeVR-Server-main`
- 源码形态：zip 解压树（无 `.git`），`solarxr-protocol` 已单独克隆补齐
- 硬件：8 节点 IMU（HID，ICM45686）
- 目标：低延迟遥操作一台 7-DoF 物理机械臂
- Python 大脑：`/home/yy/vmc_receiver.py`（不改）
- SlimeVR 角色：佩戴标定 + 滤波 + VMC 透传；**不再为 VRChat 防穿模削肘角**

配置文件（`gradlew run` 读的是用户配置，不是仓库里那份）：

```
~/.config/dev.slimevr.SlimeVR/vrconfig.yml
```

日志：

```
~/.local/share/dev.slimevr.SlimeVR/logs/
```

VMC 已打开：`127.0.0.1:39539`（与 `vmc_receiver.py` 的 OSC 端口一致）。

---

## 1. 架构

控制链路分两端，**不要在 Kotlin 里重写 Python IK**：

| 端 | 职责 |
|---|---|
| 前端 SlimeVR-Server | IMU 佩戴标定、零位、滤波；VMC/OSC 发人体骨姿态（四元数） |
| 后端 ROS 2 Python | SciPy L-BFGS-B 肩 IK、肘角、腕相对、机臂长度映射、平滑 |

8 节点纯 IMU 的热路径**不是** `IKSolver`。`IKSolver.solve()` 没有接入 `HumanSkeleton.updatePose()`：

```
Tracker.getRotation()
  → HumanSkeleton.updateArmTransforms()
  → Bone.setRotation()
  → TransformNode.update()
  → Bone.updateWithConstraints()
  → VMCHandler 发 Unity 局部四元数
  → vmc_receiver.py  /VMC/Ext/Bone/Pos
```

`vmc_receiver.py` 用的控制量：

- 肩：对齐后的 `Chest⁻¹ * UpperArm` 再加方向 IK
- 肘：`arccos(upper_dir · lower_dir)`（骨矩阵 col0），不是 VMC 欧拉当关节角
- 腕：`LowerArm⁻¹ * Hand`

`/VMC/Ext/Tra/Pos` 的 computed elbow 跟上臂 IMU，**不含肘角**，脚本不用它。

不要先改的文件：`IKSolver.kt`、`IKConstraint.kt`、`TransformNode.kt`。它们不在当前 IMU-only 误差链上。

---

## 2. 肘部幅度只有约 1/3 的根因

触发动作：双臂水平前伸，再同时屈肘，双手收到胸前。肩还能跟，肘明显不够。

### 2.1 前臂 40° 防穿模锥

原约束：

```kotlin
Bone(BoneType.LEFT_LOWER_ARM, Constraint(ConstraintType.LOOSE_HINGE, 0f, -180f, 40f))
```

- 铰链轴：局部 `-X`，角度 `[-180°, 0°]`
- 非铰链锥：**40°**
- 前伸后再屈肘时，解剖肘轴常偏离 `-X`，屈肘被当成非铰链分量，钳到 40°
- `40° / 120° ≈ 1/3`，与现象吻合

上臂是 `TWIST_SWING(120, 180)`，几乎不封顶，所以肩看起来正常。

最快对照（改代码前）：GUI 关掉 `Enforce Constraints`。肘立刻满幅度，即可确认是约束而不是 IMU 没跟上。

### 2.2 上臂四元数抄给前臂

没有独立前臂 IMU 时，原 `updateArmTransforms()` 用：

```kotlin
getFirstAvailableTracker(lowerArmTracker, upperArmTracker)
```

同一颗肘 IMU 同时写给上臂和前臂 → 肘相对角 ≈ 0。手 IMU 走 `handTracker`，不会填进 `lowerArmTracker`。

---

## 3. 已落地的 Kotlin 微创（仅 `HumanSkeleton.kt`）

文件：`server/core/src/main/java/dev/slimevr/tracking/processor/skeleton/HumanSkeleton.kt`

### 3.1 废除前臂 40° 限死

```kotlin
val leftLowerArmBone = Bone(BoneType.LEFT_LOWER_ARM, Constraint(ConstraintType.TWIST_SWING, 180f, 180f))
val rightLowerArmBone = Bone(BoneType.RIGHT_LOWER_ARM, Constraint(ConstraintType.TWIST_SWING, 180f, 180f))
```

`TWIST_SWING(180, 180)` 等价于不限幅。`updateWithConstraints()` 不再切前臂。

### 3.2 前臂赋值：相对旋转投影到铰链，禁止复制

`updateArmTransforms()` 改为：

1. 上臂绝对旋转：`upperArmTracker`，否则 `lowerArmTracker`（肘 IMU 当上臂）
2. 远端：若 `lowerArmTracker` **不是**上臂那颗 Tracker，用它；否则用手 IMU
3. 前臂不再抄上臂。远端：独立前臂 IMU，否则用手 IMU
4. 肘角见 **§10**：相对 Full reset 零点的 `fromTo`，不是绝对 `-X` 钳制

8 节点常见绑法（肘 + 手腕、没有独立前臂 IMU）：肘写上臂，手驱动铰链。若真有独立前臂 IMU，则用前臂相对上臂做铰链，手仍只写 `Hand`。

---

## 4. 改完后 VMC 数据特征（给 Python 后端）

`vmc_receiver.py` 不改。变的是 `LeftLowerArm` / `RightLowerArm`。

| 量 | 改前 | 改后 |
|---|---|---|
| LowerArm vs UpperArm | 常为同一四元数，或屈肘被钳在 ~40° | `Upper * R_{-X}(θ)`，θ 跟真实屈肘 |
| `elbow_flexion = arccos(upper·lower)` | ≈0 或 ≈40° | 可到解剖幅度（约 120°+） |
| `use_fore`（flex ≥ 20°） | 经常不触发 | 贴胸深折会触发，`W_FORE` / 内收生效 |
| `rot_wrist_rel = lower⁻¹ * hand` | 肘缺失时腕吞掉 1-DoF | 腕只剩铰链外的 3-DoF（旋前等） |
| Chest / UpperArm / Hand | 不变 | 不变 |
| computed elbow Tra/Pos | 跟上臂，无肘角 | 仍如此 |

VMC 仍带 Unity ±90° 肩补偿和 OSC 的 z/w 翻转。Python 的 `R_align` 不用动。

对照动作：前伸再屈肘收胸。`slimevr/bone/LeftLowerArm` 与 UpperArm 的 col0 夹角应接近真实屈肘，`left_elbow_joint` 满幅度走。若 GUI 开关 `Enforce Constraints` 肘角几乎不变，说明 40° 钳已离开热路径。

---

## 5. 不用官方安装版 SlimeVR 怎么初始标定

官方安装包和这份 `gradlew run` **不能同时开**（端口 `6969`、`21110` 冲突）。标定做的是同一套 Server 内部数学：`TrackerResetsHandler.resetFull` / `resetYaw` / `resetMounting`。入口可以不是官方 GUI。

Linux 上 `CTRL+ALT+SHIFT+Y/U/I` **无效**（`Keybinding.kt` 只支持 Windows / JIntellitype）。

### 5.0 标定前必须做的两件事

**A. 用这份改过的源码起 Server**

```bash
# 先关掉官方 SlimeVR
cd /home/yy/SlimeVR-Server-main
export JAVA_HOME=/usr/lib/jvm/java-21-openjdk-amd64
export PATH="$JAVA_HOME/bin:$PATH"
env -u http_proxy -u https_proxy -u HTTP_PROXY -u HTTPS_PROXY -u ALL_PROXY -u all_proxy \
  ./gradlew :server:desktop:run --no-daemon
```

HID 应识别 8 个 `ICM45686`。若一本没有 Tracker：把 `~/.config/dev.slimevr.SlimeVR/vrconfig.yml` 里 `hidConfig.trackersOverHID` 设为 `true`，重启 Server。

**B. 给每只 IMU 指定身体部位（否则 reset 不知道谁是胸/臂/手）**

当前配置里 8 只设备的 `designation` 全是 `null`，**未分配则骨骼手臂是空的，VMC 也没有可用的 UpperArm/LowerArm/Hand**。

7-DoF 遥操作建议（有独立前臂 IMU 才写 `lower_arm`，否则肘只写 `upper_arm`，腕写 `hand`）：

| designation | 含义 |
|---|---|
| `body:chest` | 胸 |
| `body:hip` 或 `body:waist` | 髋/腰（若有） |
| `body:left_upper_arm` / `body:right_upper_arm` | 上臂或肘外侧 IMU |
| `body:left_lower_arm` / `body:right_lower_arm` | **仅当**前臂上另有一颗独立 IMU |
| `body:left_hand` / `body:right_hand` | 手腕 |

分配方式二选一：源码 GUI（推荐）或改 yaml。

### 5.1 推荐：源码 GUI（不是官方安装包）

这是本仓库的 Electron GUI，连 **这次** `gradlew run` 的 `ws://localhost:21110`，不会加载安装版 Server。

另开终端：

```bash
cd /home/yy/SlimeVR-Server-main
corepack enable
pnpm i
pnpm gui
```

在 GUI 里：

1. 把 8 只 Tracker 拖到身体部位（见上表）。
2. **Full reset（全身重置）**：直立，目视前方，双臂自然下垂，脚与肩同宽。点按钮后保持姿势；配置里 `fullResetDelay: 3.0`，约 3 秒后生效。
3. **Mounting reset（佩戴方向）**：当前 `resetsConfig.mode: BACK`，用 **滑雪姿势**——微屈膝，上臂往后、前臂往前（手在身前）。再等约 3 秒。
4. 之后若整体绕竖直轴漂了，做 **Yaw reset**（仍直立朝前即可），不必重做 mounting。

日志成功标志：

```
[HumanSkeleton] Reset: full (...)
[HumanSkeleton] Reset: mounting (...)
```

### 5.2 无 GUI：敲击（Tap）

默认敲击部位是腿，8 节点若没有大腿 IMU 则点不着。先改配置（改完重启 Server）：

```yaml
tapDetection:
  yawResetEnabled: true
  fullResetEnabled: true
  mountingResetEnabled: true
  yawResetTracker: "CHEST"            # 胸敲 2 下 → yaw
  fullResetTracker: "LEFT_UPPER_ARM"  # 左上臂敲 3 下 → full（先摆好 I 姿）
  mountingResetTracker: "RIGHT_UPPER_ARM"  # 右上臂敲 3 下 → mounting（先摆好滑雪姿）
  yawResetTaps: 2
  fullResetTaps: 3
  mountingResetTaps: 3
  yawResetDelay: 0.2
  fullResetDelay: 1.0
  mountingResetDelay: 1.0
```

必须先摆好姿势再敲。Full / Mounting 仍会再等 `resetsConfig` 里的 3 秒。

### 5.3 无 GUI：WebSocket JSON（立即生效，无倒计时）

Server 已在 `21110` 同时收 SolarXR 二进制和 JSON 文本。JSON **立刻** reset，发之前人必须已经摆好姿势：

```bash
# 直立朝前、臂下垂  → 全身重置
python3 - <<'PY'
import json, websocket
ws = websocket.create_connection("ws://127.0.0.1:21110")
ws.send(json.dumps({"type": "action", "name": "full_calibrate"}))
ws.close()
PY

# 滑雪姿势  → 佩戴方向
python3 - <<'PY'
import json, websocket
ws = websocket.create_connection("ws://127.0.0.1:21110")
ws.send(json.dumps({"type": "action", "name": "mounting_calibrate"}))
ws.close()
PY

# 直立朝前  → 只校正 yaw 漂移
python3 - <<'PY'
import json, websocket
ws = websocket.create_connection("ws://127.0.0.1:21110")
ws.send(json.dumps({"type": "action", "name": "calibrate"}))
ws.close()
PY
```

依赖：`pip install websocket-client`。也可用 `websocat`：

```bash
printf '%s' '{"type":"action","name":"full_calibrate"}' | websocat -1 ws://127.0.0.1:21110
```

### 5.4 无 GUI：只改 yaml 分配部位，reset 仍要触发一次

停 Server 后编辑 `~/.config/dev.slimevr.SlimeVR/vrconfig.yml` 的 `trackers:`，把对应 MAC/`hidId` 的 `designation` 从 `null` 改成上表字符串，保存再启动。**yaml 只负责绑部位，不代替 full/mounting reset。** 绑好后仍用 5.2 或 5.3 做一次 I 姿 + 滑雪姿。

例：

```yaml
trackers:
  "CDFA86BF6389/0":
    designation: "body:chest"
  "7E7F632E30EE/0":
    designation: "body:left_upper_arm"
  # ... 其余 6 只
```

MAC 以启动日志 / `[RawIMU]` 设备名为准，不要抄示例。

### 5.5 姿势与当前重置模式

`resetsConfig.mode` 现为 `BACK`（上臂往后、前臂往前）：

| 步骤 | 姿势 | 作用 |
|---|---|---|
| Full reset | I 姿：直立、目视前方、臂自然下垂 | 把当前姿态当作零位（俯仰/滚转贴身） |
| Mounting reset | 滑雪姿 | 估计每只 IMU 绕竖直轴的佩戴朝向 |
| Yaw reset | I 姿朝前 | 只对齐 yaw，日常消漂 |

顺序必须是：**分配部位 → Full → Mounting**。颠倒的话 mounting 会被拒绝（日志 `mounting ... failed, reset required`）。

机械臂用途注意：

- 标定后不要再靠 VRChat 视觉判断肘角；看 ROS `joint_states` 或 `slimevr/bone/*`。
- 这次 Kotlin 改的是骨骼赋值/约束，**不替代**佩戴标定。未 reset 时相对四元数是错的，铰链投影也会错。
- 肩 IK 读的是胸→上臂，不要把 30° 的 `LEFT_SHOULDER` 骨当肩关节。

---

## 6. 本机启动（能跑通的做法）

第一次 `./gradlew :server:desktop:run` 失败原因：

1. 不是 git 仓库，`server/android/build.gradle.kts` 里 `git tag` 返回 128
2. `solarxr-protocol` 子模块是空目录
3. 本机 Java 17 只有 JRE；JDK 21 才有编译器
4. 无 Android SDK
5. 环境代理当时不可用

已做的本地启动修补（仅为跑 Server）：

- `settings.gradle.kts`：注释 `include(":server:android")`
- `server/desktop/build.gradle.kts`：git 命令 `isIgnoreExitValue = true`
- `server/core` / `server/desktop`：源码级 17、用当前 JDK 编译
- `gradle.properties`：指向 `/usr/lib/jvm/java-21-openjdk-amd64`
- 已克隆 SolarXR-Protocol → `solarxr-protocol/`

启动命令见 §5.0。必须用这份源码；官方安装版没有前臂透传改动，也不会打 `[RawIMU]`。停服务：该终端 `Ctrl+C`。

---

## 7. 只读 RawIMU 调试打印（已写入源码）

目的：8 只 Tracker 绑在一起做相同物理旋转，对比硬件漂移。

- 备份：`server/core/src/main/java/dev/slimevr/VRServer.kt.bak`
- `VRServer.run()` 在 `tracker.tick()` 之后、`humanPoseManager.update()` 之前调用 `debugDumpRawImuRotations()`
- 只读 `getRawRotation()`；节流 2 Hz；欧拉 YXZ（度）
- 开关：`VRServer.kt` 里 `debugDumpRawImu`（当前为 `true`）

```bash
tail -f ~/.local/share/dev.slimevr.SlimeVR/logs/slimevr-server_*.log | grep --line-buffered RawIMU
```

比较时看四元数。pitch 接近 ±90° 时欧拉会万向节锁。整组抬到约 45° 再一起转更清楚。

还原：

```bash
cp /home/yy/SlimeVR-Server-main/server/core/src/main/java/dev/slimevr/VRServer.kt.bak \
   /home/yy/SlimeVR-Server-main/server/core/src/main/java/dev/slimevr/VRServer.kt
```

原始层 vs 骨骼层：

```
UDP/HID 四元数
  → AXES_OFFSET（绕 X -90°）
  → Tracker.getRawRotation()          ← RawIMU 打印
  → 重置 / 佩戴方向 / 漂移 / 滤波
  → Tracker.getRotation()             ← 骨骼实际用的
  → HumanSkeleton → VMC
```

---

## 8. 关键源码位置

| 文件 | 作用 |
|---|---|
| `server/core/.../skeleton/HumanSkeleton.kt` | **已改**：前臂 `TWIST_SWING(180,180)`、肘零点相对屈肘、手部 `setRotationRaw` |
| `server/core/.../processor/Constraint.kt` | 铰链 / 扭摆约束数学 |
| `server/core/.../processor/Bone.kt` | `setRotation`、`updateWithConstraints` |
| `server/core/.../trackers/TrackerResetsHandler.kt` | Full / Yaw / Mounting 标定数学 |
| `server/core/.../websocketapi/WebSocketVRBridge.kt` | JSON `full_calibrate` / `mounting_calibrate` / `calibrate` |
| `server/core/.../Keybinding.kt` | 全局热键，仅 Windows |
| `server/core/.../osc/VMCHandler.kt` | VMC/OSC 输出 |
| `server/core/.../trackers/Tracker.kt` | `getRawRotation` / `getRotation` |
| `server/core/.../VRServer.kt` | 1000 Hz 主循环、RawIMU 调试打印 |
| `/home/yy/vmc_receiver.py` | ROS 2 7-DoF 大脑（不改） |

---

## 9. 建议的联调顺序

1. 关掉官方 SlimeVR，用 §5.0 启动这份 Server。
2. 分配 8 节点部位（GUI 或 yaml）。
3. Full reset（I 姿）→ Mounting reset（滑雪姿）。
4. 起 `vmc_receiver.py`，看 `/VMC/Ext/Bone/Pos` 是否已有 `Chest / LeftUpperArm / LeftLowerArm / LeftHand`（右侧同理）。
5. 前伸再屈肘收胸：肘角应接近满幅度，而不再是 ~40° 或 ~0°。
6. 需要排硬件漂移时开 `[RawIMU]`，不要和骨骼欧拉混看。

---

## 10. 肘反关节 / 屈肘幅度 / 手部握持（2026-09-23 对话结论）

目标：解开 VRChat 约束后，骨骼不再反关节下折，屈肘收胸要满幅度，手部 VMC 不带手柄握持偏置。

### 10.1 备份文件

| 文件 | 内容 |
|---|---|
| `HumanSkeleton.kt.bak` | 铰链投影、无钳制、手部仍 `setRotation` + `HAND_Y/Z` 握持偏置。幅度够，有反关节 |
| `HumanSkeleton.kt.clamp-neg.bak` | 绕 `-X` 的角钳在 `[-150°, 0]`。反关节好，屈肘约一半 |
| `HumanSkeleton.kt.fromto-hyper.bak` | `fromTo` 对齐骨 `-Y`，`signed > 0` 一律拉直。反关节好，但要先弯一半模型才跟手 |
| `HumanSkeleton.kt.rest-rel.bak` | 相对 reset 零点的 `fromTo`。左臂正常；右臂伸直时在 0° 与外翻约 30° 之间跳变 |
| `HumanSkeleton.kt.right-hyst.bak` | 右臂 35° 滞回，跳变消失，但前 35° 被吃掉，弯曲幅度和人手不一致 |
| `HumanSkeleton.kt.bias-stuck.bak` | 减 bias 但 `signed>0` 一律拉直且 bias 可到 45°。右臂弯 90° 仍不动 |

还原某版：`cp <备份> HumanSkeleton.kt`，再 `gradlew :server:desktop:run`。

### 10.2 试过但证明有问题的做法

1. **`coerceIn(0, 150°)`**  
   符号反了。屈肘在负侧，整段被钳成 0 → 收胸肘不弯；正侧反关节还留约 10°。

2. **`coerceIn(-150°, 0)` / 负侧原样铰链**（`clamp-neg.bak`）  
   反关节消失（左右都有效）。相对旋转只投影到 `-X`，解剖肘轴偏了就丢掉一半角 → 收胸只有一半。

3. **只钳 `0°～35°` 正角，正负大角都放行**  
   右臂下折角 > 35°，反关节回来；左臂在边界跳变。幅度仍一半（问题不在“正侧大角被切掉”）。

4. **`fromTo` + 绝对 `signed > 0 → 拉直`**（`fromto-hyper.bak`）  
   反关节好。I 姿 / 前伸水平时铰链角已经在正侧（标定偏差约几十度），这段全被当成反关节锁死。人要先弯过这段死区，模型才开始动 → “动了一半他才开始动”。

结论：绝对零点 `signed = 0` 不是物理伸直。钳绝对正角 = 反关节好 + 死区；不钳 = 无死区 + 反关节。两版互补，不能靠再翻符号同时满足。

### 10.3 当前算法（须重新编译）

**已退回 `HumanSkeleton.kt.rest-rel.bak`（2026-09-24）。**

文件：`HumanSkeleton.kt` → `hingeProjectLowerArm()`。

- Full reset / Mounting reset 时记下左右臂 `fromTo(upperDir, distalDir)` 作为 **rest**（I 姿伸直）。之后若出现更直的帧，rest 会更新。
- 每帧：`delta = rest⁻¹ * fromTo(当前)`。显示的是相对伸直的增量。
- `delta` 绕上臂铰链轴落在反关节侧（`signed > 0`）时拉直。
- 已知：左臂正常；右臂伸直时可能在 0° 与外翻约 30° 之间跳变。之后的 35° 滞回 / bias / 右臂反号均已撤销。
- 增量幅度上限 150°。

手部仍是 `setRotationRaw(handTracker.getRotation())`，`LEFT_HAND` / `RIGHT_HAND` 的 `rotationOffset` 与长度清零，去掉 `HAND_Y=0.035` + `HAND_Z=0.13`（约 75°～90° 握持补偿）。VMC 另有 `UnityArmature` ±90° 肩补偿，Python `R_align` 已处理，未改。

### 10.4 怎么跑

```bash
cd /home/yy/SlimeVR-Server-main
export JAVA_HOME=/usr/lib/jvm/java-21-openjdk-amd64
export PATH="$JAVA_HOME/bin:$PATH"
env -u http_proxy -u https_proxy -u HTTP_PROXY -u HTTPS_PROXY -u ALL_PROXY -u all_proxy \
  ./gradlew :server:desktop:run --no-daemon
```

起来后 **Full reset（I 姿，臂下垂）→ Mounting reset（滑雪姿）**。日志应有 `Elbow rest recaptured`。此版左臂正常；右臂伸直时可能仍有 0°/30° 跳变。

`vmc_receiver.py` 不改。

---

## 11. 上位机认不到追踪器（2026-09-28 / 09-30）

现象：接收器与追踪器已在射频侧配对，`lsusb` 能看到接收器，GUI 仍是「未检测到追踪器或接收器」/「0 个已分配的追踪器」。不是没配对。

硬件：

| 项 | 值 |
|---|---|
| 设备 | Styria SlimeNRF Receiver Styria R1 |
| VID:PID | `1209:7690` |
| 序列号 | `DF70775FD41DEA18` |
| 节点 | `/dev/hidraw*`（协议走 HID）和 `/dev/ttyACM0`（CDC，本组不用） |
| 追踪器 | 8 个，传感器 ICM45686，编号 0–7 |

SlimeVR 用 hid4java 按序列号打开 HID。打不开时日志每秒一条：

```
[TrackerServer] Unable to open device: DF70775FD41DEA18
```

权限正常时则是：

```
[TrackerServer] (Probably) Compatible HID device detected: DF70775FD41DEA18
[TrackerServer] Added device <tracker-id> for DF70775FD41DEA18, id N
[TrackerServer] Added sensor 0 for <tracker-id>, type ICM45686
```

2026-09-28 17:52 用当时已生效的权限短跑过一次 Server，8 个追踪器都进来了。测完已停掉，避免占着 HID。

### 11.1 安装包自带规则匹配不上

`/lib/udev/rules.d/69-slimevr-devices.rules` 里写的是：

```
SUBSYSTEM=="usb|tty", ATTRS{idProduct}=="7690|7692"
KERNEL=="hidraw*", ATTRS{idProduct}=="7690|7692"
```

udev 255 把 `|` 当普通字符，不是「或」。规则不会命中 `1209:7690`。`/dev/hidraw*` 保持 `root:root`、`600`，普通用户打不开。

`/etc/udev/rules.d/69-slimevr-devices.rules` 是 0 字节，同名文件会盖掉 `/lib` 里那份，自带规则等于没装。

### 11.2 热插拔后权限又丢（09-30）

09-28 写过 `/etc/udev/rules.d/99-slimevr-receiver.rules`（`MODE="0660"` + `TAG+="uaccess"`）。重启后登录流程会补 ACL，当时能打开。

09-30 15:52 在已登录状态下重新插上接收器，`/dev/hidraw2` 又变回 `root:root` `660`，没有 `user:yy:rw-`。当天 15:52 和 15:56 的日志重新出现 `Unable to open device`。

原因：`73-seat-late.rules` 里才执行 `uaccess` builtin。编号 99 的规则在它之后才打上 `uaccess` 标签，热插拔时权限步骤已经跑完，标签在、ACL 不在。开机时 logind 会再扫已有标签，所以只有重启后正常。

`ttyACM0` 在 `dialout` 组，当前用户能打开串口，但 Server 不走这条。

### 11.3 应使用的规则

规则要排在 `73-seat-late.rules` 之前，并直接把组设成 `plugdev`（当前用户已在该组），这样热插拔也不依赖事后补 ACL。删掉 99 那份，避免后执行的规则把组改回去。

```bash
sudo tee /etc/udev/rules.d/70-slimevr-receiver.rules >/dev/null <<'EOF'
SUBSYSTEM=="hidraw", ATTRS{idVendor}=="1209", ATTRS{idProduct}=="7690", GROUP="plugdev", MODE="0660", TAG+="uaccess"
SUBSYSTEM=="tty", ATTRS{idVendor}=="1209", ATTRS{idProduct}=="7690", GROUP="plugdev", MODE="0660", TAG+="uaccess"
EOF
sudo rm -f /etc/udev/rules.d/99-slimevr-receiver.rules
sudo udevadm control --reload-rules
sudo udevadm trigger
```

然后完全退出 SlimeVR 再开。`ls -l /dev/hidraw2` 应为 `root plugdev`。不需要重新配对。

核对：

```bash
ls -l /dev/hidraw* /dev/ttyACM*
python3 -c 'import os; os.close(os.open("/dev/hidraw2", os.O_RDWR|os.O_NONBLOCK)); print("hidraw open ok")'
```

日志里不应再出现 `Unable to open device: DF70775FD41DEA18`。
