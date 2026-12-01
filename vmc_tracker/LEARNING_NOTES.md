# 学习笔记：VMC 设备统一启动 · RealSense · TF/URDF · Foxglove 可视化

> 用途：在新的对话窗口里接着教学。把本文件发给 AI，并附上第 0 节的提示词。
> 最后更新：2026-11-04。已完成模块 1–6，模块 7 的汇总见第 10 节，综合练习待作答。

---

## 0. 新窗口续学提示词（直接复制）

```
请阅读 /home/guoen/vmc_tracker/LEARNING_NOTES.md。这是我之前和 AI 的学习记录。
按第 4 节的教学规则，从第 7 节「模块 5」开始继续教学：
讲透一个模块 → 安排基础/独立/排错练习 → 等我作答后再反馈 → 再进入下一模块。
讲解时以真实文件为准（行号可能已变化，请先 grep 核对），不要编造没做过的操作。
```

---

## 1. 项目背景与最终状态

- 统一启动入口：`/home/guoen/vmc_tracker/run_vmc_devices.sh` → `bringup_vmc_devices.launch.py`。
- 原始问题：
  1. Foxglove 里只看到 TF 坐标轴，看不到机械臂和因时手的 URDF 模型；
  2. 右腕新接的 Intel D435i 相机没有加入统一启动脚本。
- 最终状态：双臂、身体、因时手都能在 Foxglove 中显示；右腕相机 `right_wrist_camera`（序列号 `348122070772`）随脚本启动。
- Foxglove 3D 面板正确配置：
  - 显示参考系 `base_link`；
  - 场景 → 网格上轴「Z 向上」；
  - Custom layers 添加两个 URDF 图层，来源 URL：`http://127.0.0.1:8799/arm.urdf`、`http://127.0.0.1:8799/hand.urdf`；
  - 图层的连杆列表里确认所有 link 可见（曾经 `base_link`、`right_body_link` 被隐藏）。
- 手指出现「数据源未提供参考系」警告 = 没有 `/inspire_hand/joint_states`，根因是 485 串口适配器没被识别（`/dev/ttyUSB0` 不存在，属于硬件问题）。

---

## 2. 任务时间线（实际执行顺序）

| 阶段 | 做了什么 | 结论 |
|---|---|---|
| A | 读启动链；`ps` 发现 foxglove_bridge 是在另一个只 source 了 jazzy + realsense_ws 的终端单独起的；URDF mesh 后缀是大写 `.STL`，bridge 默认白名单正则只认小写 | 把 bridge 收进 launch，放宽白名单（C++ `std::regex` 实测：旧正则匹配 0/32，新正则 32/32） |
| A | `rs-enumerate-devices -s`、`lsusb`、`ros2 param get /wrist_camera/wrist_camera serial_no` 区分两台 D435i | 新增右腕相机，4.5 s 启动，与第一台错开 1 s |
| B | 写 WebSocket 探针向 bridge 请求 mesh → 成功 | 不是 source 问题 |
| B | `view_frames` 发现手在孤立的 `world → R_hand_base_link`，机械臂在 `vr_world → base_link` | launch 里删除手 URDF 的 `world`，加静态 TF `right_hand_Link → R_hand_base_link`（位姿按 mesh 包围盒估算，未实测） |
| C | bridge 日志订阅时间线 + inotify 监听文件打开；tcpdump/strace 因权限失败；DevTools 控制台 | 临时 HTTP 服务对照实验：走 HTTP 时模型能显示 |
| D | 新建 `urdf_asset_server.py` 并由 launch 启动；零件散乱 → 网格上轴改 Z 向上 | 正式方案 |
| E | 身体不显示：清理退化三角形（NaN 报错消失）→ 网格简化（**弯路**）→ three.js 本地解析正常 → 读布局 JSON 发现 `base_link` 被隐藏 | 真正原因是图层连杆开关 |
| F | 手指警告：`launch.log` 中 `Hand_control_node exit code 255`；`/dev/ttyUSB*` 不存在；`lsusb` 无串口芯片 | 硬件问题 |
| G | 讲解手为什么接在机械臂上 | 由静态挂载 TF 决定 |

### 未证实或有保留的结论（教学时要强调）

1. 「Foxglove 3.0 经 bridge 取到的 STL 画不出来」是**推断**。当时的对照实验同时改了获取路径、布局和图层来源，而且网格上轴、隐藏 link 两个干扰因素都还在。
2. 手的安装位姿 `x/y/z = 0.076/0.2487/0.113`、`rpy = 0` 是估算值。绕 z 的朝向需要按实物用 `inspire_hand_mount_yaw` 调整。（2026-11-04 核对：launch 默认值已改为 `x/y/z = -0.100/-0.220/0.0800`、`yaw = 3.0`，`roll`、`pitch` 为 0，不是本笔记记录的操作，以 launch 为准。）
3. 身体网格简化不是必需的，保留它只为减轻 Foxglove 的负担（20 MB 降到 5 MB）。
4. `run_vmc_devices.sh` 注释说「setup.bash 会把前缀链重置」，实验**未复现**：对 realsense_ws、ros2_ws_src 两种 source 方式都能找到包。
5. （2026-11-04 新发现，未验证）bridge 默认 `send_buffer_limit = 10000000`（`/opt/ros/jazzy/share/foxglove_bridge/launch/foxglove_bridge_launch.xml`），launch 没有改这个值，而躯干 STL 有 20 MB。经 bridge 取躯干时可能超过发送上限。现有 bridge 日志里没有 buffer 相关记录。

---

## 3. 文件清单

| 类型 | 路径 | 作用 |
|---|---|---|
| 修改 | `/home/guoen/vmc_tracker/bringup_vmc_devices.launch.py` | 统一启动：foxglove_bridge（白名单）、URDF HTTP 服务、右腕相机、手部 URDF 去 `world` + 挂载 TF |
| 新建 | `/home/guoen/vmc_tracker/urdf_asset_server.py` | HTTP 提供 `/arm.urdf`、`/hand.urdf` 和 mesh；改写 `package://`；清理 STL；路径越界检查；CORS 头；请求日志 |
| 修改 | `VMC_TRAC_IK.md`、`INTERFACES.md` | 设备时序表、参数表、话题表、Foxglove 配置说明 |
| 新建 | `analysis/base_link_decimation.png` | 身体 mesh 简化前后的对比图 |
| 未改 | `run_vmc_devices.sh`、`teleop_vmc_real.launch.py`、各 ROS 包 | — |
| 临时 | `/tmp/fg_fetch.py`、`fg_sub.py`、`republish_urdf.py`、`inotify_watch.py`、`re_test.cpp`、`urdf_http/serve.py`、`stltest/test.mjs` | 排查探针，不属于项目 |

### 关键代码位置（以函数或注释定位，行号会漂移）

- launch：`inspire_hand_mount_args = [`（约 92 行）、`realsense_serial_str = PythonExpression`（约 295 行）、`# t = 0.0s: foxglove_bridge`（约 302 行）、`ExecuteProcess(`（约 325 行，URDF 服务）、`urdf_root = ET.parse`（约 385 行）、`inspire_hand_mount_tf = Node`（约 395 行）、机械臂 `try/except`（约 483–513 行）、右腕相机（约 565–585 行）。
- `urdf_asset_server.py`：`SERVED_PACKAGES`、`clean_binary_stl()`、`decimate()`、`load_hand_urdf()`、`Handler.do_GET()`（`Host` 头改写、越界检查）、`_send()`（CORS 头）。
- RealSense 驱动选相机的逻辑：`realsense_ws/src/realsense-ros/realsense2_camera/src/realsense_node_factory.cpp`，查找 `sn == _serial_no`，以及去掉序列号 `_` 前缀的代码。

---

## 4. 教学规则（学员要求）

- 默认学员没有系统基础，不跳过概念；术语第一次出现时写「中文（English）」。
- 循序渐进，一次讲透一个模块。每个模块按「背景 → 核心概念 → 原理 → 实际步骤 → 代码与命令逐行讲解 → 技术选型 → 常见问题 → 实操流程（成功判据、失败检查） → 排查思路」组织。
- 每个模块讲完后布置：基础练习（复现）、独立练习（类似但不同）、排错练习（推理定位）。**不直接给答案**，先让学员做，错了指出位置并引导。学员明确说跳过时，再给参考答案。
- 引用真实文件、函数和代码位置；不编造没做过的操作；不确定的要标注。
- 涉及硬件、文件丢失、环境破坏的操作必须提前提醒。已掌握的内容可以加快进度。
- 学员在另一台机器 `/home/yy` 上练习，序列号、路径以实际为准。

---

## 5. 模块进度

| 模块 | 状态 | 学员薄弱点（续学时注意巩固） |
|---|---|---|
| 1 ROS 2 环境与启动体系 | 已完成 | 区分 launch **生成阶段**和**运行阶段**；读 launch 时连同 `IfCondition` 和传入参数一起看；`exec` 是**替换**当前进程 |
| 2 多台 RealSense 接入 | 已完成 | 排错假设要具体、可验证；漏了「序列号不匹配」这个最常见原因；`camera_name` 重名会让话题、TF 坐标系、节点名一起冲突 |
| 3 TF 与 URDF | 已完成 | 混淆了**位置**和**位移**（90° 时 `tool_link` 位置是 `(0, 0.3)`，不是 0.3√2）；四元数 = `(轴·sin(θ/2), cos(θ/2))` |
| 4 Foxglove 可视化链路 | 已完成 | `ls foxglove_bridge_*.log \| tail` 按字母序取到了 9 月的旧日志，应该用 `ls -t ... \| head -1`；独立练习和排错练习没做，已给参考答案 |
| 5 STL 网格基础 | 已完成（学员要求跳过练习，已给参考答案） | 未做练习，`84 + 50·n` 判别、退化面判据可在模块 6 练习中顺带巩固 |
| 6 系统化排查方法 | 已完成（学员要求跳过练习，已给参考答案） | 对比死亡时间和 Ctrl+C 时间，区分启动失败与退出时崩溃；节点日志文件为空时，单独在终端运行节点看 stderr |
| 7 知识体系汇总 | **进行中**（汇总见第 10 节，综合练习待作答） | — |

---

## 6. 已完成模块的要点回顾

### 模块 1：ROS 2 环境与启动体系
- 概念：节点、话题、参数、功能包、工作空间（`install/`）、source（只影响当前 shell，环境向子进程继承）、`AMENT_PREFIX_PATH`、ament 索引（`get_package_share_directory`）、底层/覆盖层（underlay/overlay）、launch 文件。
- 脚本：`set -euo pipefail` / `set +u`；`exec`（替换进程，Ctrl+C 信号直达 launch）；`"$@"`（参数原样传递）。
- launch 写法：`DeclareLaunchArgument` / `LaunchConfiguration`、每个设备独立 `try/except PackageNotFoundError`、`TimerAction`、`IfCondition`、`Node` / `IncludeLaunchDescription` / `ExecuteProcess`。
- 坑：纯数字序列号会被当成整数（用 `PythonExpression` 加引号，或命令行写 `serial_no:=_数字`）；未声明的 launch 参数不会报错。
- 命令：`ros2 pkg prefix`、`echo $AMENT_PREFIX_PATH | tr ':' '\n'`、`ros2 launch ... --show-args | grep -A2 关键字`、`| less`、`> file 2>&1`、`~/.ros/log/<时间>/launch.log` 中的 `process has died`。

### 模块 2：多台 RealSense
- 概念：librealsense SDK、`realsense2_camera`、序列号、数据流（color / depth / infra / IMU）、配置档（`rgb_camera.color_profile:=640,480,15`）、独占访问（BUSY）、命名空间 + 节点名决定话题前缀、USB 3 / USB 2 带宽。
- 驱动按 `serial_no` / `usb_port_id` / `device_type` 筛选，空值表示不限制；不填序列号时多台相机的对应关系随机。
- 自下而上排查：`lsusb`（`-t` 看速率）→ `rs-enumerate-devices -s` → 驱动日志（found / NOT found / USB type）→ `ros2 topic hz`、`echo camera_info` → 画面。
- `ros2 topic hz` 本身可能跟不上大图像，用同频率的小话题（`camera_info`）对照。

### 模块 3：TF 与 URDF
- 概念：坐标系、变换（平移 + 旋转，RPY / 四元数）、TF 树（每个坐标系只有一个父节点、只有一个根）、`/tf` 与 `/tf_static`、URDF（link 的 visual / collision / inertial；joint 的 fixed / revolute、origin、axis、limit）、`joint_states`、`robot_state_publisher`、`static_transform_publisher`（新式参数 `--x ... --frame-id ... --child-frame-id`）。
- Foxglove 画零件 = URDF 外观 + TF 位置。TF 树断开就画不出；缺 `joint_states` 时按默认关节角画并给出警告。
- 命令：`ros2 run tf2_tools view_frames`、`tf2_echo A B`、`check_urdf`、`urdf_to_graphviz`、`ros2 topic info -v /tf_static`、`ros2 param get /robot_state_publisher robot_description`。
- 方案对比：启动时删 `world` + 静态 TF（本项目采用）/ 发布 `right_hand_Link → world` / 修改厂商 URDF / xacro 合并（最规范）。

### 模块 4：Foxglove 可视化链路
- 概念：foxglove_bridge（8765 端口）、WebSocket、通道与按需订阅、`fetchAsset`、白名单正则（C++ `std::regex` 不支持 `(?i)`）、transient local QoS、显示参考系、图层与连杆开关、网格上轴、布局 JSON（`~/.config/Foxglove/studio-datastores/layouts-*/lay_*`）、DevTools（Ctrl+Shift+I）、HTTP、CORS、MIME。
- 两条 mesh 获取路径：bridge `package://` 与 HTTP 服务。三个失败点：白名单、bridge 进程环境、（推断的）Foxglove 解析或渲染。
- 五层排查：ROS 数据 → 传输与订阅（bridge 日志 `subscribe request for channel N`、`Advertising new channel N for topic`）→ 获取（`curl` / 自写探针 / inotify）→ 解析（DevTools、本地 three.js）→ 显示设置（**读布局 JSON 最可靠，应该最先查成本最低的一层**）。
- 方法论教训：对照实验**一次只改一个变量**。
- 模块 4 跳过题的参考答案：
  - `curl --path-as-is` 能让 `..` 原样发给服务器，越界请求返回 403。不加这个参数时，curl 自己会合并路径，请求会落到不存在的包名上，返回 404。
  - 远程访问时，`127.0.0.1` 指的是同事自己的电脑。需要启动参数 `urdf_server_host:=0.0.0.0`，Foxglove 里 URL 改成 `http://<本机IP>:8799/arm.urdf`。mesh 地址会通过 `Host` 头自动变成同一个 IP，不用手改。风险是局域网内任何人都能读这两个包目录。
  - **安全隐患**：bridge 当前监听 `0.0.0.0:8765`，并且开启了 `clientPublish` 能力，局域网内任何人都可以连上来**发布话题**（例如遥操作命令 `/slimevr/teleop_cmd`）。不需要远程访问时，应考虑把 bridge 的 `address` 参数设成 `127.0.0.1`，或者用防火墙限制。（目前尚未修改。）
  - 重新设计对照实验：同一个新布局、相同的网格上轴、所有 link 可见，只切换「话题来源图层」和「URL 来源图层」两者之一，同时用 bridge 日志或 inotify 和服务日志记录取文件的情况。

### 模块 5：STL 网格基础（2026-11-04 实测核对）
- 二进制 STL = 80 字节头 + `uint32` 三角形数 + 每面 50 字节；`len == 84 + 50·n` 是判别依据。three.js `STLLoader.isBinary()` 先比大小、再找 `solid`，所以头部以 `solid` 开头的二进制文件也能正确识别。STL 没有单位，也没有朝向：本项目按米解析，Z 向上。
- 躯干文件来历：原始 81 MB / 1,626,363 面（备份在 `~/ros2_ws_src/tools/mesh_backup/base_link.STL`），经 `~/ros2_ws_src/tools/simplify_stl.py`（QEM，`fast_simplification`）简化为 400,000 面 / 20 MB，文件头写有 `simplified by tools/simplify_stl.py`。这一步不是本次学习中做的，谁、何时运行未知。
- 实测 400k 面版本：NaN 顶点 0；按代码判据（叉积长度 ≤ 1e-12）退化面 **20 个**（docstring 写的 21 个不准）；零法向量 17 个，都在退化面上（`simplify_stl.py` 对零长度叉积写入 0 法向量）。服务端处理后剩 100,875 面 / 5,043,834 字节。
- **更正**：「退化面 → 包围球 NaN → 躯干被视锥剔除」**不成立**（在 three.js 0.163 上验证；Foxglove 内置的版本未核对）：`computeBoundingSphere()` 只用顶点坐标，退化面得到的半径是有限值；顶点含 NaN 时半径为 NaN，但 `Frustum.intersectsSphere()` 中 `distance < NaN` 恒为 false，结果返回 true，物体**不会**被剔除。NaN 报错消失只是观察到的现象，来源未查明（也可能来自点云）。
- **更正**：`STLLoader` 只 `setAttribute`、不 `setIndex`，生成的是无索引几何体，16 位索引的 65535 上限不适用。open3d 只出现在 `~/ros2_ws_src/avoid_collision/simplify_stl.py`（为 MuJoCo 的 20 万面上限而写）；open3d 和 fast_simplification 当前都没有安装。
- `decimate()` 去重时会把索引排序，`(a,b,c)` 与 `(a,c,b)` 会被当成同一个面，薄壁的正反两面可能只剩一面（这是潜在风险，未观察到实际影响）。

### 模块 6：系统化排查方法
- 分层：硬件 → 驱动/SDK → ROS → 传输 → 应用 → 界面设置。问题分四类（环境、配置、代码、硬件），各有区分信号。假设要写成可证伪的形式：「如果 X，那么执行 Y 应看到 Z」。
- 证据工具：`ps -eo pid,lstart,args`、`ss -ltnp`、`/proc/<pid>/environ`（启动时的环境）、`/proc/<pid>/io`（`rchar` 包含 socket 读取）、`sudo dmesg -w`、`launch.log`。
- 退出码：正数是程序自己返回的值（255 常见于 `return -1`）；负数是被信号杀死（-2 SIGINT、-6 SIGABRT、-9 SIGKILL）。
- 2026-11-03 17:02 那次日志：`Hand_control_node` 和 `rslidar_sdk_node` 刚启动就以 255 退出；urdf 服务在 Ctrl+C 之后以 -2 退出，属于正常；`Hand_state_node` 在 Ctrl+C 之后 1.1 s 以 -6 退出，是退出阶段的崩溃。两个以 255 退出的节点，各自的日志文件都是空的（报错只打到终端），`rslidar` 的失败原因**未知**。
- `ros2 topic list` 只要有发布者**或**订阅者就会列出话题，不能证明有数据。

---

## 7. 待学模块大纲

### 模块 5：3D 网格文件（STL）基础
- 二进制 STL 格式：80 字节文件头 + 4 字节三角形数 + 每个三角形 50 字节（法向量 3 个 float、3 个顶点各 3 个 float、2 字节属性）；文件大小应等于 `84 + 50·n`。ASCII STL 以 `solid` 开头。
- 法向量与绕序（winding order），背面剔除（backface culling）。
- 退化三角形（面积为 0）、零长度法向量，以及为什么会导致 three.js 包围球（bounding sphere）出现 NaN、整个物体被视锥剔除（frustum culling）。
- 网格上轴（STL 没有朝向信息；ROS 约定 Z 向上）。
- 网格简化：顶点聚类（vertex clustering）与 QEM 二次误差简化（open3d `simplify_quadric_decimation`）的对比；16 位索引的 65535 顶点上限（推断出的风险点）。
- 本项目实操回顾：用 numpy 读 STL、统计 NaN / 退化面 / 零法向量 / 包围盒；`clean_binary_stl()` 和 `decimate()` 逐行讲解；用 node + three.js `STLLoader` 本地解析验证；matplotlib 渲染对比图。
- 练习建议：用 numpy 读取一个 STL，输出三角形数、包围盒、退化面数；手工构造一个含退化面的 STL，观察 `clean_binary_stl()` 的处理；解释为什么只去掉 20 个三角形不会影响外观。

### 模块 6：系统化排查方法
- 分层定位（硬件 → 驱动/SDK → ROS → 传输 → 应用 → 界面设置），以及如何区分环境问题、配置问题、代码问题、硬件问题。
- 证据工具：`ps` / `ss -ltnp` / `/proc/<pid>/io`（rchar 判断是否读过文件）/ `/proc/<pid>/environ` / inotify / `lsusb` / `dmesg` / `ros2` 命令行 / 日志目录 / DevTools / 自写探针（模拟客户端）。
- 方法论：先查成本最低的一层；一次只改一个变量；用数据推翻推理；验证注释和经验说法；记录时间线并对齐多源日志；沙箱或权限限制时换一种取证方式。
- 本项目反面案例复盘：网格简化弯路、对照实验多变量、在旧日志上分析（`ls -t`）。
- 硬件判断：阶段 F 中 `exit code 255` → `/dev/ttyUSB*` → `lsusb` 看不到串口芯片（CH340 / CP210x / FTDI）。
- 官方文档查阅：`ros2 <命令> --help`、包内 `README.md`（如 `realsense-ros/README.md`）、源码 `grep`、foxglove_bridge 的 launch XML 默认参数。

### 模块 7：知识体系汇总
- 技术知识结构图、标准操作流程（新增设备、显示模型、排查可视化）、常用命令表、关键配置文件表、常见报错表、可复用的操作清单。

---

## 8. 常用命令速查

```bash
# 环境与包
ros2 pkg prefix <包名>
echo $AMENT_PREFIX_PATH | tr ':' '\n'
ros2 launch /home/guoen/vmc_tracker/bringup_vmc_devices.launch.py --show-args | grep -A2 <关键字>

# 运行状态
ros2 node list ; ros2 topic list ; ros2 topic hz <话题> ; ros2 topic echo --once <话题>
ros2 param get <节点> <参数>
ps -eo pid,lstart,args | grep <关键字> ; ss -ltnp | grep <端口>

# 日志（注意用 -t 按时间排序）
ls -td ~/.ros/log/20* | head -1                 # 最近一次 launch 的日志目录
ls -t ~/.ros/log/foxglove_bridge_*.log | head -1  # 最新的 bridge 日志

# 相机
rs-enumerate-devices -s ; lsusb ; lsusb -t

# TF / URDF
ros2 run tf2_tools view_frames ; ros2 run tf2_ros tf2_echo <父> <子>
check_urdf <文件> ; urdf_to_graphviz <文件>

# URDF HTTP 服务
curl -s -o /dev/null -w "%{http_code} %{size_download}\n" http://127.0.0.1:8799/arm.urdf
curl --path-as-is -s -o /dev/null -w "%{http_code}\n" "http://127.0.0.1:8799/tianji_robot_description/../../../etc/passwd"
```

---

## 9. 安全提醒

- 运行 `run_vmc_devices.sh` 会启动 `arm_bridge` 并连接真实的机械臂。练习时只用只读命令，或者加 `enable_arm:=false`。同一时间只运行一套系统（SDK 共享内存、8765 端口、`/dev/ttyUSB0`、相机都是独占资源）。
- 停止系统会同时停掉机械臂驱动，先让机械臂处于安全状态。
- bridge 和 URDF 服务对局域网开放时有安全风险，见第 6 节「模块 4」中的安全隐患。

---

## 10. 知识体系汇总（模块 7，2026-11-04 按真实文件核对）

### 10.1 知识结构

```
VMC 设备统一启动
├─ 启动体系   run_vmc_devices.sh：source jazzy + 5 个工作空间的 local_setup.bash → exec ros2 launch
│             bringup launch：DeclareLaunchArgument / IfCondition(enable_*) / TimerAction(*_start_delay) / try-except 包缺失
├─ 设备       RealSense ×2（按序列号选设备）、Orbbec、RoboSense 雷达、因时手（485 串口）、机械臂（arm_bridge，真机！）
├─ 几何       URDF(link/joint) → robot_state_publisher → /tf、/tf_static；静态挂载 TF；STL（84+50n、无单位、无朝向）
├─ 可视化     foxglove_bridge（WS 8765、按需订阅、fetchAsset、白名单、send_buffer_limit 10 MB）
│             urdf_asset_server（HTTP 8799、package:// 改写、STL 清理与简化、越界检查、CORS）
│             Foxglove 3D 面板（显示参考系、网格上轴 Z、URDF 图层、连杆开关、布局 JSON）
└─ 方法       分层定位、四类问题、可证伪假设、单变量实验、先查成本最低的一层、多源日志时间线对齐
```

### 10.2 标准操作流程

**A. 新增一台设备（以 RealSense 为例）**
1. 硬件：`lsusb`（`-t` 看是否 5000M）→ `rs-enumerate-devices -s` 记下序列号。
2. 单独验证驱动：`ros2 launch realsense2_camera rs_launch.py serial_no:=_<序列号> camera_name:=<名字> camera_namespace:=<名字>`，然后 `ros2 topic hz .../color/camera_info`。
3. 写进 launch：`enable_*` / `*_name` / `*_serial` / `*_start_delay` 四个参数；用 `PythonExpression` 给序列号加引号；`IfCondition`；`TimerAction` 与其他相机错开约 1 s；包缺失时 `try/except` 跳过。
4. 验证：`--show-args` 能看到新参数 → `enable_arm:=false` 启动 → 驱动日志里出现 found → `hz` 正常 → 话题、TF 坐标系、节点名都不和已有设备冲突。
5. 更新 `INTERFACES.md`、`VMC_TRAC_IK.md`。

**B. 在 Foxglove 里显示一个新模型**
1. `check_urdf`；查清根 link：TF 树只能有一个根，要接到现有树上（静态 TF 或删掉 `world`）。
2. mesh：`len == 84 + 50·n`、包围盒单位是米、单个文件大小（走 bridge 时注意 10 MB 上限，未验证）。
3. 提供方式二选一：bridge `package://`（白名单、bridge 进程能找到这个包）；或 HTTP（把包加入 `SERVED_PACKAGES`，新增一个 `/xxx.urdf` 路由）。
4. Foxglove：显示参考系 `base_link`、网格上轴 Z 向上、添加图层、所有连杆可见。
5. 成功判据：所有零件都在正确位置，没有「参考系」警告。

**C. 可视化问题排查**：ROS 数据 → 传输与订阅 → 资源获取 → 解析 → 显示设置，按成本从低到高检查，详见第 6 节「模块 4」「模块 6」。

### 10.3 关键配置文件

| 文件 | 作用 |
|---|---|
| `/home/guoen/vmc_tracker/run_vmc_devices.sh` | source 顺序和 `exec` 启动入口 |
| `/home/guoen/vmc_tracker/bringup_vmc_devices.launch.py` | 所有设备的参数、默认值、启动时序 |
| `/home/guoen/vmc_tracker/urdf_asset_server.py` | HTTP 提供 URDF 和 mesh |
| `~/ros2_ws_src/install/tianji_robot_description/share/tianji_robot_description/urdf/new_wheel_urdf.urdf` | 双臂与身体 URDF（引用 `package://new_wheel_urdf/`，由服务改写） |
| `~/projects/inspire_hand_485_ros2/install/inspire_hand/share/inspire_hand/urdf/inspire_hand_r5_27.urdf` | 右手 URDF（26 处 `package://inspire_hand/meshes/r5_27/...`） |
| `/opt/ros/jazzy/share/foxglove_bridge/launch/foxglove_bridge_launch.xml` | bridge 默认参数（port、address、send_buffer_limit、capabilities、白名单） |
| `~/.config/Foxglove/studio-datastores/layouts-*/` | Foxglove 布局 JSON（图层、连杆开关、上轴） |
| `~/.ros/log/<时间>/launch.log`、`~/.ros/log/<节点>_<pid>_*.log` | 启动日志、节点日志（可能是空的） |
| `~/ros2_ws_src/tools/simplify_stl.py`、`tools/mesh_backup/` | 躯干 QEM 简化工具与原始文件备份 |

### 10.4 常见报错

| 现象或报错 | 含义 | 第一步检查 |
|---|---|---|
| `process has died ... exit code 255` | 程序自己以 255 退出 | 对比 Ctrl+C 时间；单独运行节点看 stderr；查设备节点 |
| `exit code -2 / -6 / -9` | 被 SIGINT / SIGABRT / SIGKILL 杀死 | -2 发生在 Ctrl+C 之后属于正常；-6 查异常；-9 查内存不足或被 kill |
| `The requested device with serial number X is NOT found. Will Try again.` | 驱动找不到指定序列号 | `rs-enumerate-devices -s`、`lsusb` |
| `No RealSense devices were found!` | 一台 RealSense 都没找到 | `lsusb`、线缆与供电、是否被别的进程占用 |
| `Package not found` | 当前环境没有 source 这个包 | `echo $AMENT_PREFIX_PATH`、`/proc/<pid>/environ` |
| Foxglove「数据源未提供参考系」 | TF 里缺这个坐标系 | `view_frames`；手指缺 `joint_states` → 查手驱动 |
| 零件散乱、各自转了 90° | 网格上轴设成了 Y 向上 | 场景设置 → 网格上轴 Z 向上 |
| 某个 link 不显示，也没报错 | 连杆开关被关了 | 读布局 JSON |
| `computeBoundingSphere(): Computed radius is NaN` | 某个几何体的顶点含 NaN（不一定是缺失的那个） | 不要直接归因；three.js 0.163 下它不会导致剔除 |
| `Too many active WebGL contexts` | 渲染器过多或被反复重建 | 减少面板；不一定是主因 |
| 端口占用、启动失败 | 旧进程没退出 | `ss -ltnp \| grep <端口>`、`ps -eo pid,lstart,args` |

### 10.5 可复用清单
- **启动前**：机械臂处于安全状态；只运行一套系统；练习时加 `enable_arm:=false`；`ss -ltnp` 确认 8765、8799 空闲。
- **启动后**：`ls -td ~/.ros/log/20* | head -1` → `grep "process has died" launch.log` → `ros2 node list` → 关键话题 `hz` → Foxglove。
- **修改前**：先写假设和判据；一次只改一个变量；记录改了什么、什么时间改的。
- **下结论前**：能否把变量改回去让问题重现？注释、经验说法、旧日志是否核实过？
