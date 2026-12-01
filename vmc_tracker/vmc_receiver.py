#!/usr/bin/env python3
"""VMC / SlimeVR 动捕 → 双臂 7 自由度 Marvin M6-CCS，解析解（闭式）逆运动学版本。

两条周期：
  逆解 IK_HZ（120 Hz）：OSC 局部骨骼旋转 → R_ALIGN
  → 胸口坐标系下的大臂 / 小臂方向 u、f（VMC 的位置恒为 0，只用旋转）
  → 侧平举附近 u、f 一起往前推，让机械臂从 J1 轴前方经过（_side_deflect）
  → 映射到机械臂：肘点 E* = S + L1·u，腕心 W* = S + L1·u + L2·f  → One-Euro
  → 解析解：
       |SW|            → 肘关节 q4（余弦定理，闭式）
       人体肘点投影     → 臂角 ψ（肘在 SW 轴周围的方位，闭式）
       SW 方向 + ψ      → 肩三轴 q1 q2 q3（ZYZ 型欧拉分解，闭式）
       手骨骼相对小臂   → 腕三轴 q5 q6 q7（ZYX 型欧拉分解，闭式）
       q1、q2 按真机跟得上的速度走，追不上时沿目标走过的路径走（_lagged）
  → 七个关节角轻 One-Euro，得到离散路点
  下发 CMD_HZ（500 Hz）：相邻路点做三次 Hermite，拉长时间以满足关节速度/加速度上限，
  再采样成连续曲线。RViz 发 /joint_states；真机对齐实测角后发
  /arm_target_q 与 /left/arm_target_q，由 arm_bridge 以同样频率写入 EtherCAT。
  动捕异常（MocapMonitor）：OSC 入站逐骨骼校验，坏样本丢弃、掉线的臂 STALE → /slimevr/mocap_alarm。
  超速报警（SpeedAlarm）：路点需求超过关节速度 / 加速度上限 → WARN + /slimevr/speed_alarm。
  状态：/slimevr/teleop_state 为 transient_local（后启动的订阅者也能拿到当前模式）；
  /slimevr/teleop_status 每 0.5 s 发一次 JSON（模式、两臂对齐、动捕、超速），给上位机看。
  诊断：/slimevr/human_dirs 30 Hz JSON，进入逆解前的人体大臂 u、小臂 f（胸口系换到 base_link）
  和手相对小臂的旋转，上位机拿来和 SlimeVR 骨架对照。
  teleop_cmd 的 reseed：先停，再用下一帧实测角重新对齐曲线（断电恢复后用）。

与 TRAC-IK 版本的区别：没有数值迭代、没有随机重启、没有网格搜索、没有种子。
每一帧的解只由当前目标 + 人体手肘唯一确定（只在两个离散分支之间按
连续性挑选），所以肘不会乱翻。
"""

from __future__ import annotations

import atexit
import json
import os
import select
import sys
import termios
import threading
import time
import tty
import xml.etree.ElementTree as ET
from collections import deque
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Quaternion, TransformStamped
from pythonosc import dispatcher, osc_server
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from scipy.spatial.transform import Rotation as R
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray, String
from tf2_ros import TransformBroadcaster

# ---------------------------------------------------------------------------
# VMC / Unity → base_link (X forward, Y left, Z up)
# 2026-09-08 bag(165904): zyx(180, 270, 90) gives
#   hang → −Z, side raise → ±Y, reach forward → +X, raise → +Z
# Chest-frame Y/Z still come out swapped; ArmIK._rot_to_base applies Rx(−90°).
# Live (2026-09-28): hang stayed down, but a side raise stopped 45° short of
# ±Y and a forward raise crossed 45° toward the midline. That is a yaw about
# Z. Rz was applied before the right-arm Y flip so the mirror falls out of
# the flip: forward → +X, side → left +Y / right −Y.
# Live (2026-10-13): with Rz(+45°) the same 45° residual was still there
# (side raise ~45° short of ±Y, forward raise crossed ~45°). One more +45°
# makes Rz(+90°). Hang is unchanged because the yaw is about Z.
# ---------------------------------------------------------------------------
R_ALIGN = R.from_euler("zyx", [180, 270, 90], degrees=True)

# 本机 URDF。另一台机器用环境变量 VMC_URDF 覆盖即可。
URDF_PATH = Path(
    os.environ.get(
        "VMC_URDF",
        "/home/guoen/ros2_ws_src/src/tianji_robot_description/urdf/new_wheel_urdf.urdf",
    )
)
# arm_bridge 的 /arm_target_q、/left/arm_target_q 顺序，与 SDK 一致。
SDK_JOINT_SUFFIXES = (
    "shoulder_pitch_joint",
    "shoulder_roll_joint",
    "shoulder_yaw_joint",
    "elbow_joint",
    "wrist_yaw_joint",
    "wrist_roll_joint",
    "wrist_pitch_joint",
)
BASE_LINK = "base_link"
# URDF tip names (capital L). left_hand_link / right_hand_link do not exist.
TIP_LINKS = {
    "Left": "left_hand_Link",
    "Right": "right_hand_Link",
}

# 动捕逆解。比 60 Hz 密，是为了少丢 VMC 包；真正跟总线对齐的是下面的 CMD_HZ。
# 单次解析解大约数毫秒，不要把 IK_HZ 抬到 500。
IK_HZ = 120.0
# 天机阻抗模式要持续高频下发（SDK 按 500 Hz / 2 ms 设计）。离散路点先插补再按这个频率采样。
CMD_HZ = 500.0
DEBUG_BONE_HZ = 10.0

# ---- 解析解参数 -------------------------------------------------------------
# 肩部奇异：q2（shoulder_roll）≈ 0 时 J1 与 J3 共线（大臂指向正侧方），
# 只有 q1+q3 可观。|sin q2| 在此值以内时 q1 逐渐冻住，q2/q3 仍精确对准腕心，
# 只让臂角滞后。越大越稳、臂角滞后区越宽。
SHOULDER_SING_EPS = 0.15
# q1、q3 离 ±178° 限位的软余量（rad）。q3 挤进余量时把差额挪给 q1。
SHOULDER_LIMIT_MARGIN = 0.25
# 选解代价权重（见 solve_arm Step 6）：跳变按 1/rad 计；
# 肘偏离人体肘按 COST_ELBOW/rad（大臂方向误差）；侵入限位余量按 COST_MARGIN/rad。
COST_ELBOW = 20.0
COST_MARGIN = 20.0
# 截断到限位后的腕心误差，每米的代价（1 mm = 1）。
COST_WRIST = 1e3
# 换支（q1 或 q3 一帧 > 90°）的固定代价：截断误差超过约 3 cm 才换支。
COST_BRANCH = 30.0
# 连续支（一拍 < 90°）的腕心误差超过此值（m）才考虑换支候选。
# 换支只允许换进首选支（见 MarvinAnalyticIK.q2_pref），不会从首选支换出去。
BRANCH_RESCUE_ERR_M = 0.03
# 肩的两支 (q1, q2, q3) / (q1+π, −q2, q3+π) 只在 q2 ≈ 0（大臂沿 J1 轴，侧平举）
# 处相接。在那里换支，大臂几乎不动，只是 J1、J3 反向同转半圈。离开 q2 = 0 再换，
# 插补会让 q2 穿过 0，整条臂先甩到侧平举再回来。
# 大臂在非首选支、|sin q2| 落在 [LO, HI] 时就地换到首选支。
# LO 是滞回：大臂在侧平举附近抖动时不来回换；HI 以上换支的绕行太大，不做。
SHOULDER_FLIP_SIN_LO = 0.05
SHOULDER_FLIP_SIN_HI = 0.30
# 接缝区：大臂离 J1 轴（侧平举方向）|sin q2| 小于此值。区内只留首选支，
# q1 越过 ±178° 接缝超过 SEAM_HYST（rad）时改从限位内绕回（见 _solve_shoulder）。
SHOULDER_SEAM_SIN = 0.35
SHOULDER_SEAM_HYST = np.radians(8.0)
# 绕回时 q1 每帧最多走多少（rad）。要小于“一拍 > 90° 算换支”的门槛。
SHOULDER_SEAM_STEP = 0.35
# 停在换支窗口里的非首选支解的附加代价。要大于换支本身的跳变（q1、q3 各 π）。
COST_OFF_PREF = 10.0
# 逆解里 q1、q2 每秒最多转多少（rad/s）。经过侧平举时首选支的 q1、q3 要反向各转约半圈，
# 逆解原值 0.2 s 内就转完（峰值约 1000°/s）。真机 hw_speed_ratio = 40 时每个关节最快
# 约 1.0 rad/s、加速度约 3 rad/s²（录包 vmc_20261018_165214 拟合），J1、J3 要 3 s 才转完，
# J2 却早早到位，大臂被 J1 带着从前面甩一大圈才上去。逆解按真机跟得上的速度走，追不上时
# 沿目标走过的路径走（见 MarvinAnalyticIK._lagged）。改 hw_speed_ratio 时按比例改。
# 代价是人动得比真机快时命令也落后：抬手（下垂 → 前平举 → 上举，1.2 s）命令落后约 1 s。
# None：不限速，命令只落后滤波和插补的约 0.1 s，真机按自己的限速追；经过侧平举时又会
# 先甩一圈（2026-10-18 改回默认，遥操里不做侧平举）。要恢复就写 0.9。
SHOULDER_RATE = None
# 追不上时沿目标走过的路径走，路径保留这么久（s）。要盖住 q1 转半圈的时间（π / RATE）。
SHOULDER_PATH_S = 6.0
# 侧平举附近机械臂大臂往前推（见 _side_deflect）：人体正侧平举时前推 DEG，
# 离侧平举 RADIUS_DEG 以外不动。人体侧平举常比冠状面偏后 10–15°（录包 184309：
# 左 2–9°，右 10–15°）。偏后的部分再按 BACK_GAIN 加推：人往后 1°，推力约多 1°，
# 机械臂几乎停在轴前方不跟着往后走。只靠 DEG 时偏后约 11° 就正好压在 J1 轴上，
# 大臂直着上下晃，J1 每次都要转半圈到一圈。
# DEG = 15、RADIUS = 90、BACK_GAIN = 1：偏后 15° 时仍在轴前 11°，偏后约 34° 才压到轴上。
# RADIUS = 80 在录包 184309 右臂下垂 20° 停留时 J3 漂到 −178° 限位，90 没有。
# BACK_GAIN ≤ 1 时映射不翻折（BACK_GAIN = 1、RADIUS 80–90、DEG 0–40 已验证）。
SIDE_DEFLECT_DEG = 15.0
SIDE_DEFLECT_RADIUS_DEG = 90.0
SIDE_DEFLECT_BACK_GAIN = 1.0
# 偏后加推的起点用 softplus 圆滑，宽度 SOFT_DEG，避免过冠状面时速度突变。
SIDE_DEFLECT_BACK_SOFT_DEG = 4.0
# 肘部奇异：手臂完全伸直时臂角 ψ 无定义，且 dq4/d|SW| → ∞。
# 最小保留弯曲角（rad），把 |SW| 上限压在伸直前一点点。
ELBOW_MIN_BEND = 0.05
# 人体肘点到 SW 轴的距离 |n|（m）：低于 LO 臂角完全保持上一帧，高于 HI 完全
# 跟随人，中间 smoothstep 过渡（见 _elbow_dir）。|n| = L1·sin∠(u, SW)，
# 1.5 cm ≈ 屈肘 6°，5 cm ≈ 屈肘 20°。
ELBOW_HOLD_LO_M = 0.015
ELBOW_HOLD_HI_M = 0.05
# 求解结果离目标超过此距离（腕心，m）视为被关节限位截断，计入 miss。
IK_POS_TOL_M = 0.03

# ---- 防穿模 -----------------------------------------------------------------
# 几何全部取自 URDF 的碰撞网格（STL），见 BodyCollision：
#   躯干：base_link 网格按 z 每 BODY_SLAB_M 切一层，每层取截面的 x/y 外包盒；
#         两侧肩座 body_link 各一个外包盒。
#   臂 ↔ 躯干：臂连杆网格表面采样点（间距 ARM_SAMPLE_M）对躯干盒子的有符号距离。
#         2 cm 间距对平面漏掉的侵入不到 1 mm，远小于余量。
#   臂 ↔ 臂、远端 ↔ 本臂肩部：每个连杆沿最长方向每 SPHERE_SLICE_M 切一片，
#         一片一个外接球。
# 只拦真正要碰上的：间距小于 COLLISION_MARGIN_M。已经贴着或嵌进去的部位，
# 只要不往更深处走就放行，所以不会卡死在身体边上。
COLLISION_MARGIN_M = 0.01
BODY_SLAB_M = 0.02
ARM_SAMPLE_M = 0.02
SPHERE_SLICE_M = 0.02
# 参与“臂 ↔ 躯干”的连杆（去掉左右前缀）。肩 pitch / roll 壳体就装在肩座上，不查。
BODY_CHECK_LINKS = (
    "shoulder_yaw_link", "elbow_link", "wrist_yaw_link",
    "wrist_roll_link", "wrist_pitch_link", "hand_Link",
)
# 参与“臂 ↔ 臂”的连杆。
ARM_CHECK_LINKS = (
    "shoulder_pitch_link", "shoulder_roll_link", "shoulder_yaw_link", "elbow_link",
    "wrist_yaw_link", "wrist_roll_link", "wrist_pitch_link", "hand_Link",
)
# 同一条臂：腕、手对肩部壳体。相邻连杆、大臂 ↔ 小臂由关节限位保证，不查。
SELF_CHECK_PAIRS = (
    (("wrist_roll_link", "wrist_pitch_link", "hand_Link"),
     ("shoulder_pitch_link", "shoulder_roll_link")),
)
# 沿关节空间直线逐点检查的步长（rad）。手离肩约 0.6 m，0.02 rad ≈ 1.2 cm。
COLLISION_STEP_RAD = 0.02
# 每拍只往前看这么远（rad，最大关节位移）。曲线检查的三拍内关节最多走约 0.38 rad。
COLLISION_LOOKAHEAD_RAD = 0.5
# 找到第一处碰撞后，在前后两个采样之间再细分这么多份，停点精度 = STEP / N（手上约 3 mm）。
COLLISION_REFINE = 4

# ---- 上真机前的软件保护 ----------------------------------------------------
# URDF 里 velocity="0"（导出时没写），不能当速度上限用。下面是下发命令的软件上限。
# 改速度、加速度只改这两行。顺序：J1 pitch、J2 roll、J3 yaw、J4 elbow、J5 yaw、J6 roll、J7 pitch。
# 左右臂共用这一组。相对最初一档（肩 / 肘 1.5 rad/s、腕 2.0 rad/s）提速 10 倍：
# 肩 / 肘 15 rad/s，腕 20 rad/s。加速度按速度的平方放大，同一段三次曲线的时长才缩到 1/10。
JOINT_VEL_LIMIT = np.array([15.0, 15.0, 15.0, 15.0, 20.0, 20.0, 20.0])  # rad/s
JOINT_ACC_LIMIT = np.array([600.0, 600.0, 600.0, 600.0, 1000.0, 1000.0, 1000.0])  # rad/s²
# 命令停在 URDF 硬限位内侧，避免顶死机械止挡。
JOINT_POS_MARGIN = 0.03  # rad
# 动捕超过这个时间没有新包，就地停住，不再跟最后一帧。
WATCHDOG_S = 0.4

# ---- 动捕异常检测（OSC 入站逐骨骼校验，见 MocapMonitor） ---------------------
# 单个样本不合格：丢掉，保持上一帧。某根骨骼超过 MOCAP_BONE_TIMEOUT_S 没有合格样本：
# 用到它的那条臂切 STALE（胸口坏了两条臂都停），手骨骼坏了只冻结腕三轴。
# 四元数模长偏离 1 超过这个就丢；以内归一化后用。
MOCAP_QUAT_NORM_TOL = 0.1
# 局部位置模长上限（m），超过当作乱码。
MOCAP_POS_MAX_M = 3.0
# 相对上一帧合格样本的跳变上限：允许量 = max(下限, 速率 × 间隔)，间隔最多按
# MOCAP_JUMP_DT_MAX 算，丢包或连续被拒之后不会因为间隔变长而什么都放过。
MOCAP_ROT_RATE_MAX = 25.0  # rad/s
MOCAP_ROT_JUMP_MIN = 0.35  # rad
MOCAP_POS_RATE_MAX = 3.0  # m/s
MOCAP_POS_JUMP_MIN = 0.03  # m
MOCAP_JUMP_DT_MAX = 0.05  # s
# 跳变之后的新值自洽这么久（追踪器重置、重新校准），就认它为新基准。
MOCAP_REANCHOR_S = 0.2
# 单骨骼超过这个时间没有合格样本，算掉线。
MOCAP_BONE_TIMEOUT_S = 0.25
# 掉线回来、或重新认基准之后，再稳这么久才放行，避免刚恢复就带着跳变跟上去。
MOCAP_RECOVER_S = 0.3
# 大臂 / 小臂长度 = LowerArm / Hand 骨骼的局部位置模长。发送端不带位置（模长低于
# PRESENT）时跳过；带位置时要在范围内，且相对第一次读数的偏差不超过 REL。
MOCAP_SEG_LEN_M = (0.15, 0.50)
MOCAP_SEG_LEN_REL = 0.2
MOCAP_SEG_LEN_PRESENT_M = 0.01
# 同一骨骼同一类异常最多每这么久打一次 WARN，中间的次数累计到下一条里。
MOCAP_WARN_S = 1.0

# ---- 超速在线报警（只在 RUN 时检查，HOME 本来就按上限走） --------------------
# 需求比 = 不限速时这一段（时长 1/IK_HZ、原始路点差分速度）的峰值 / 上限，逐关节，
# 速度比 |v|/v_max 与加速度比 sqrt(|a|/a_max) 取大。> 1 说明这一段被拉长、命令慢于动捕。
# 连续超限这么久才报警；单拍超过 HARD 倍立即报警。
SPEED_ALARM_PERSIST_S = 0.1
SPEED_ALARM_HARD = 2.0
# 低于 1 持续这么久才算解除，避免在 1 附近来回报。
SPEED_ALARM_CLEAR_S = 0.2
# 报警持续期间每这么久再打一次 WARN（带这段时间的峰值）。
SPEED_ALARM_REPEAT_S = 1.0
# 按 h / home 限速回去的停靠姿态，也是 RViz 模式的初始保持。
# 顺序与 SDK 相同：肩 pitch、肩 roll、肩 yaw、肘、腕 yaw、腕 roll、腕 pitch。
# q2 两臂都是 -45°，|sin q2|≈0.71，离开肩奇异。腕 yaw 左 -90°、右 +90°。
Q_SAFE_RAD = {
    #"Right": np.deg2rad([0.0, -90.0, 0.0, -45.0, 90.0, 0.0, 0.0]),
    #"Left": np.deg2rad([0.0, -45.0, 0.0, 0.0, -90.0, 0.0, 0.0]),
    "Right": np.deg2rad([0.0, -45.0, 0.0, 0.0, 90.0, 0.0, 0.0]),
    "Left": np.deg2rad([0.0, -45.0, 0.0, 0.0, -90.0, 0.0, 0.0]),
}

BONE_NAMES = [
    "Chest",
    "LeftUpperArm",
    "LeftLowerArm",
    "LeftHand",
    "RightUpperArm",
    "RightLowerArm",
    "RightHand",
]

# One-Euro on the elbow / wrist target points: lower min_cutoff = calmer at
# rest; higher beta = less lag in motion.
ONE_EURO_MIN_CUTOFF = np.array([1.5, 1.5, 1.5])
ONE_EURO_BETA = np.array([0.03, 0.03, 0.03])
ONE_EURO_DCUTOFF = 1.0
# 关节角轻滤波。解析解本身没有网格台阶，这里只压传感器抖动。
JOINT_MIN_CUTOFF = 3.0
JOINT_BETA = 0.4
_RX_M90 = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]])
_RZ_P90 = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
_MIRROR_Y = np.diag([1.0, -1.0, 1.0])
# 腕映射按肘铰链定标（见 ArmIK._wrist_basis）：骨骼 X（沿小臂）对腕 yaw 轴，
# 人肘铰链（骨骼系）对机械臂肘轴（腕零位手系），屈肘方向一致。
# 人肘铰链在骨骼 Y-Z 平面内、离 +Y 绕 X 转过的角（deg，按屈肘为正的转向）。
# 录包 vmc_20261019_140311：左 +19°、右 −9°（20 s 窗口内左 12–27°、右 −6 到 −14°）。
# 重标定：analysis/wrist_140311_sim.py 的 hinge_B。
WRIST_HINGE_TILT_DEG = {"Left": 19.0, "Right": -9.0}
# 人手相对小臂为单位阵（SlimeVR 校准的“手伸直”）时机械臂腕 yaw 的角（deg）。
# B 只对齐转轴，管不到手绕小臂朝哪边，这个角就是人手和机械臂手连杆之间的扭转差。
# 偏置右乘在手这一侧，弯腕在 base 里的方向不变，只把整只手绕小臂转过去。
# Live (2026-11-05): 取 0 时机械臂腕总比人腕绕小臂差 90°。取停靠姿态的腕 yaw
# （Q_SAFE_RAD 左 −90°、右 +90°），从 home 开始跟随时腕也不会先转一下。
# 方向反了（差 180°）就把那条臂取反。
WRIST_TWIST_OFFSET_DEG = {"Left": -90.0, "Right": 90.0}

_bone_lock = threading.Lock()
bone_raw_osc = {}
bone_poses = {}
bone_positions = {}
_bone_rx_t = 0.0

ros_node = None
_debug_bone_last_t = 0.0
_debug_publish_frame = True


def wrap_pi(angle):
    return np.arctan2(np.sin(angle), np.cos(angle))


def _norm_joint(name: str) -> str:
    return name.replace(" ", "")


def _sdk_perm(joint_names) -> list:
    """chain 下标，按 SDK 的 7 关节顺序排列。q_sdk[i] = q_chain[perm[i]]。"""
    keys = [_norm_joint(n) for n in joint_names]
    perm = []
    for suffix in SDK_JOINT_SUFFIXES:
        hits = [i for i, key in enumerate(keys) if key.endswith(suffix)]
        if len(hits) != 1:
            raise ValueError(f"{joint_names}: expected one '*{suffix}', got {hits}")
        perm.append(hits[0])
    if len(set(perm)) != 7:
        raise ValueError(f"SDK joint perm is not a permutation: {perm}")
    return perm


def unit(v: np.ndarray) -> np.ndarray:
    n = float(np.linalg.norm(v))
    return v / n if n > 1e-12 else v


def _yaw_z(v: np.ndarray, yaw: float) -> np.ndarray:
    """绕 base 的 +Z 转 yaw。正角把 +X 转向 +Y。"""
    c, s = float(np.cos(yaw)), float(np.sin(yaw))
    x, y, z = float(v[0]), float(v[1]), float(v[2])
    return np.array([c * x - s * y, s * x + c * y, z])


def _spread_yaw(u: np.ndarray, side: str) -> float:
    """前平举 / 上举时，把朝向中线的偏航转回正前方。

    侧平举（水平分量主要在 ±Y）和下垂不动，所以其它动作保持原样。
    左右用同一个有向角，右臂的“向外”是 −Y。屈肘的 u、f 一起转，
    弯曲角不变，只把整条臂从交叉里拧出来。
    """
    x, y, z = float(u[0]), float(u[1]), float(u[2])
    # 在身体前方，或几乎朝上。朝后的动作不改。
    if x <= 0.02 and not (z > 0.55 and x > -0.05):
        return 0.0
    # 侧平举：横向分量明显大于前后，而且不是朝上。
    if abs(y) > abs(x) + 0.15 and z < 0.45:
        return 0.0
    az = float(np.arctan2(y, x))
    outward = 1.0 if side == "Left" else -1.0
    if az * outward >= -1e-3:
        return 0.0
    return float(-az)


def _side_deflect(u: np.ndarray, side: str):
    """侧平举附近把大臂方向往前推，返回旋转矩阵；离侧平举够远时返回 None。

    J1 轴就是侧平举方向（左 +Y、右 −Y），大臂沿它时 J1、J3 共线（肩奇异），J1 的
    ±178° 接缝在它正后方。画圆时大臂每圈都绕这根轴一周，单支上 q1 要净转 360°，
    只能在侧平举处原地转、在前伸处换支甩臂、或卡住。这里让机械臂始终从轴的前方
    经过，回路不再绕轴，q1 不必倒回。

    以侧平举方向为中心、按偏离角做等距投影得到平面坐标 p（px 前后、py 上下），
        p' = p + (C + K·b(px))·(1 − (|p|/R)²)²·前向      |p| < R
        b(px) = s·(ln(1 + e^(−px/s)) − ln 2)               偏后多少（softplus，b(0) = 0）
    人体正侧平举时前推 C。人在轴后方时 b ≈ −px，推力随之加大，机械臂停在轴前方；
    C = 15°、R = 90° 时人要偏后约 34° 才碰到轴。(1 − r²)² 在轴附近很平，推力不会在小角度就衰减。
    |p| ≥ R（前伸、上举、下垂）不动。K ≤ 1 时 ∂px'/∂px > 0，映射不翻折。
    """
    a = np.array([0.0, 1.0, 0.0]) if side == "Left" else np.array([0.0, -1.0, 0.0])
    fwd = np.array([1.0, 0.0, 0.0])
    lat = _cross3(a, fwd)
    rad = np.radians(SIDE_DEFLECT_RADIUS_DEG)
    push = np.radians(SIDE_DEFLECT_DEG)
    soft = np.radians(SIDE_DEFLECT_BACK_SOFT_DEG)
    ca = float(np.clip(np.dot(u, a), -1.0, 1.0))
    alpha = float(np.arccos(ca))
    if alpha >= rad:
        return None
    v = u - ca * a
    n = float(np.linalg.norm(v))
    px, py = (alpha * float(np.dot(v, fwd)) / n, alpha * float(np.dot(v, lat)) / n) if n > 1e-9 else (0.0, 0.0)
    behind = soft * (float(np.logaddexp(0.0, -px / soft)) - np.log(2.0))
    r = alpha / rad
    px += (push + SIDE_DEFLECT_BACK_GAIN * behind) * (1.0 - r * r) ** 2
    alpha2 = float(np.hypot(px, py))
    d2 = (px * fwd + py * lat) / alpha2 if alpha2 > 1e-9 else fwd
    u2 = np.cos(alpha2) * a + np.sin(alpha2) * d2
    axis = _cross3(u, u2)
    s = float(np.linalg.norm(axis))
    if s < 1e-9:
        return None
    return rot_axis(axis / s, float(np.arctan2(s, float(np.dot(u, u2)))))


def _eval_hermite(q0, v0, q1, v1, T, s):
    """三次 Hermite。s∈[0,1]，返回该参数下的位置、速度、加速度，形状 (N, 7)。"""
    s = np.asarray(s, dtype=float).reshape(-1, 1)
    T = float(max(T, 1e-4))
    s2 = s * s
    s3 = s2 * s
    h00 = 2.0 * s3 - 3.0 * s2 + 1.0
    h10 = s3 - 2.0 * s2 + s
    h01 = -2.0 * s3 + 3.0 * s2
    h11 = s3 - s2
    q = h00 * q0 + h10 * (T * v0) + h01 * q1 + h11 * (T * v1)
    dh00 = 6.0 * s2 - 6.0 * s
    dh10 = 3.0 * s2 - 4.0 * s + 1.0
    dh01 = -6.0 * s2 + 6.0 * s
    dh11 = 3.0 * s2 - 2.0 * s
    qd = (dh00 * q0 + dh10 * (T * v0) + dh01 * q1 + dh11 * (T * v1)) / T
    ddh00 = 12.0 * s - 6.0
    ddh10 = 6.0 * s - 4.0
    ddh01 = -12.0 * s + 6.0
    ddh11 = 6.0 * s - 2.0
    qdd = (ddh00 * q0 + ddh10 * (T * v0) + ddh01 * q1 + ddh11 * (T * v1)) / (T * T)
    return q, qd, qdd


def _segment_duration(q0, v0, q1, v1, t_min):
    """把这一段的时间拉长到峰值速度、加速度都落在 JOINT_*_LIMIT 里。"""
    T = float(max(t_min, 1e-3))
    vmax = np.maximum(JOINT_VEL_LIMIT, 1e-9)
    amax = np.maximum(JOINT_ACC_LIMIT, 1e-9)
    grid = np.linspace(0.0, 1.0, 25)
    for _ in range(8):
        _, qd, qdd = _eval_hermite(q0, v0, q1, v1, T, grid)
        sv = float(np.max(np.max(np.abs(qd), axis=0) / vmax))
        sa = float(np.sqrt(np.max(np.max(np.abs(qdd), axis=0) / amax)))
        scale = max(1.0, sv, sa)
        if scale < 1.02:
            return T
        T *= scale
    return T


def _plan_segment(q0, v0, q_tgt, v_tgt, t_min):
    """从当前 (q0, v0) 接到路点。返回 q0, v0, q1, v1, T。"""
    q0 = np.asarray(q0, dtype=float).copy()
    q1 = np.asarray(q_tgt, dtype=float).copy()
    v0 = np.clip(np.asarray(v0, dtype=float), -JOINT_VEL_LIMIT, JOINT_VEL_LIMIT)
    v1 = np.clip(np.asarray(v_tgt, dtype=float), -JOINT_VEL_LIMIT, JOINT_VEL_LIMIT)
    T = _segment_duration(q0, v0, q1, v1, t_min)
    max_dv = JOINT_ACC_LIMIT * T
    v1 = np.clip(v0 + np.clip(v1 - v0, -max_dv, max_dv), -JOINT_VEL_LIMIT, JOINT_VEL_LIMIT)
    T = _segment_duration(q0, v0, q1, v1, t_min)
    return q0, v0, q1, v1, float(T)


_DEMAND_GRID = np.linspace(0.0, 1.0, 25)


def _demand_ratio(q0, v0, q_tgt, v_tgt, t_min):
    """不限速时这一段的峰值需求 / 上限，逐关节。返回 (速度比, 加速度比)。

    与 _plan_segment 同一段 Hermite，但 v0、v_tgt 不夹、时长固定 t_min。
    加速度比取 sqrt(|a|/a_max)，和 _segment_duration 拉长时长的倍数同量纲。
    任一 > 1，_plan_segment 就会拉长这一段。
    """
    _, qd, qdd = _eval_hermite(
        np.asarray(q0, dtype=float), np.asarray(v0, dtype=float),
        np.asarray(q_tgt, dtype=float), np.asarray(v_tgt, dtype=float),
        t_min, _DEMAND_GRID,
    )
    rv = np.max(np.abs(qd), axis=0) / np.maximum(JOINT_VEL_LIMIT, 1e-9)
    ra = np.sqrt(np.max(np.abs(qdd), axis=0) / np.maximum(JOINT_ACC_LIMIT, 1e-9))
    return rv, ra


class JointCurve:
    """一条臂正在播放的三次 Hermite。

    逆解只负责产出路点。这里把「当前曲线状态 → 新路点」接成一段 C1 曲线，
    速度和加速度上限体现在这段的时长上，而不是另设一个被限速器追赶的目标点。
    sample(now) 的结果才是这一时刻下发给关节的角度。
    """

    def __init__(self, q):
        now = time.monotonic()
        self.q = np.asarray(q, dtype=float).copy()
        self.v = np.zeros(7)
        self._t0 = now
        self._T = 0.0
        self._q0 = self.q.copy()
        self._v0 = np.zeros(7)
        self._q1 = self.q.copy()
        self._v1 = np.zeros(7)

    def reset(self, q, now):
        """停在 q，速度清零。停止、看门狗或回停靠时用，位置不跳。"""
        self.q = np.asarray(q, dtype=float).copy()
        self.v = np.zeros(7)
        self._t0 = float(now)
        self._T = 0.0
        self._q0 = self.q.copy()
        self._v0 = np.zeros(7)
        self._q1 = self.q.copy()
        self._v1 = np.zeros(7)

    def sample(self, now):
        if self._T <= 1e-6:
            return self.q.copy(), self.v.copy()
        s = (float(now) - self._t0) / self._T
        if s >= 1.0:
            self.q = self._q1.copy()
            self.v = self._v1.copy()
            self._T = 0.0
            return self.q.copy(), self.v.copy()
        if s <= 0.0:
            return self._q0.copy(), self._v0.copy()
        q, qd, _ = _eval_hermite(self._q0, self._v0, self._q1, self._v1, self._T, [s])
        self.q = q[0].copy()
        self.v = qd[0].copy()
        return self.q.copy(), self.v.copy()

    def commit(self, q0, v0, q1, v1, T, t0):
        """换成从 t0 时刻的 (q0, v0) 出发的新一段。t0 是采样 q0 的时刻，可以早于现在。"""
        self._t0 = float(t0)
        self._T = float(max(T, 0.0))
        self._q0 = np.asarray(q0, dtype=float).copy()
        self._v0 = np.asarray(v0, dtype=float).copy()
        self._q1 = np.asarray(q1, dtype=float).copy()
        self._v1 = np.asarray(v1, dtype=float).copy()
        self.q = self._q0.copy()
        self.v = self._v0.copy()


def rot_axis(axis: np.ndarray, angle: float) -> np.ndarray:
    """Rodrigues：绕单位轴 axis 转 angle 的旋转矩阵。"""
    x, y, z = axis
    K = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return np.eye(3) + np.sin(angle) * K + (1.0 - np.cos(angle)) * (K @ K)


def _cross3(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """三维叉积。np.cross 对单个 3 维向量要几十微秒，逆解里每帧调用上千次。"""
    return np.array([
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ])


def _rot_batch(axis: np.ndarray, angles: np.ndarray) -> np.ndarray:
    """rot_axis 的批量版本：同一根轴、N 个角，返回 (N, 3, 3)。"""
    x, y, z = axis
    K = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    a = np.asarray(angles, dtype=float)[:, None, None]
    return np.eye(3) + np.sin(a) * K + (1.0 - np.cos(a)) * (K @ K)


def rot_to_quat_msg(rot: R) -> Quaternion:
    q = rot.as_quat()
    return Quaternion(x=float(q[0]), y=float(q[1]), z=float(q[2]), w=float(q[3]))


def pose6_to_T(pose6: np.ndarray) -> np.ndarray:
    """6D = [x, y, z, rvx, rvy, rvz]. Last three are a rotation vector (angle-axis)."""
    T = np.eye(4, dtype=np.float64)
    T[:3, 3] = pose6[:3]
    T[:3, :3] = R.from_rotvec(pose6[3:]).as_matrix()
    return T


def T_to_pose6(pos: np.ndarray, rot: R) -> np.ndarray:
    return np.concatenate([np.asarray(pos, dtype=float).reshape(3), rot.as_rotvec()])


# ---------------------------------------------------------------------------
# One-Euro filter (Casiez et al.) — vectorized, shortest-path on flagged axes
# ---------------------------------------------------------------------------
def _smoothing_factor(cutoff, dt):
    tau = 1.0 / (2.0 * np.pi * np.maximum(cutoff, 1e-6))
    return 1.0 / (1.0 + tau / np.maximum(dt, 1e-9))


class OneEuroFilter:
    """Vectorized One-Euro.

    ``wrap_mask``: those axes use Δ ∈ (−π, π] (Euler / independent angles).
    ``so3``: last 3 components are a rotation vector; Δ is the SO(3) geodesic
    (equivalent to wrap-to-π, but safe at Euler gimbal lock).
    """

    def __init__(self, min_cutoff=1.0, beta=0.007, dcutoff=1.0, wrap_mask=None, so3=False):
        self.min_cutoff = np.asarray(min_cutoff, dtype=float)
        self.beta = np.asarray(beta, dtype=float)
        self.dcutoff = np.asarray(dcutoff, dtype=float)
        self.wrap_mask = None if wrap_mask is None else np.asarray(wrap_mask, dtype=bool)
        self.so3 = bool(so3)
        self._x = None
        self._dx = None
        self._t = None

    def reset(self):
        self._x = None
        self._dx = None
        self._t = None

    def _delta(self, a, b):
        d = np.asarray(a - b, dtype=float)
        if self.so3 and a.size >= 6:
            d = d.copy()
            d[3:] = (R.from_rotvec(a[3:]) * R.from_rotvec(b[3:]).inv()).as_rotvec()
        if self.wrap_mask is not None:
            mask = self.wrap_mask
            if self.so3 and mask.size >= 6:
                mask = mask.copy()
                mask[3:] = False
            d = np.where(mask, wrap_pi(d), d)
        return d

    def _blend(self, prev, target, alpha):
        d = self._delta(target, prev)
        out = prev + alpha * d
        if self.so3 and prev.size >= 6:
            out = out.copy()
            a = alpha[3:] if np.ndim(alpha) else alpha
            # α may be per-axis; use the angular mean so the rotvec stays consistent.
            a_ang = float(np.mean(a)) if np.ndim(a) else float(a)
            out[3:] = (R.from_rotvec(a_ang * d[3:]) * R.from_rotvec(prev[3:])).as_rotvec()
        elif self.wrap_mask is not None:
            out = np.where(self.wrap_mask, wrap_pi(out), out)
        return out

    def apply(self, x, t=None):
        x = np.asarray(x, dtype=float).reshape(-1)
        if t is None:
            t = time.monotonic()
        if self._x is None:
            self._x = x.copy()
            self._dx = np.zeros_like(x)
            self._t = t
            return x.copy()

        dt = max(float(t - self._t), 1e-6)
        self._t = t
        dx = self._delta(x, self._x) / dt
        a_d = _smoothing_factor(self.dcutoff, dt)
        self._dx = a_d * dx + (1.0 - a_d) * self._dx
        cutoff = self.min_cutoff + self.beta * np.abs(self._dx)
        alpha = _smoothing_factor(cutoff, dt)
        self._x = self._blend(self._x, x, alpha)
        return self._x.copy()


# ---------------------------------------------------------------------------
# URDF 串联链正运动学（纯 numpy，替代 KDL / TRAC-IK）
# ---------------------------------------------------------------------------
class UrdfChain:
    """base_link → tip 的串联链。

    URDF 语义：每个关节 T = origin(xyz, rpy) · Rot(axis, q)。
    ``frames`` 返回每个转动关节在 origin 之后、转动之前的坐标系（在 base 下），
    其 z 列即为转轴方向（本 URDF 所有 axis 都是 0 0 1，但代码按通用 axis 处理）。
    """

    def __init__(self, urdf_path: Path, base: str, tip: str):
        root = ET.parse(str(urdf_path)).getroot()
        by_child = {j.find("child").get("link"): j for j in root.findall("joint")}
        chain = []
        link = tip
        while link != base:
            if link not in by_child:
                raise ValueError(f"{tip} is not below {base} in {urdf_path}")
            j = by_child[link]
            chain.append(j)
            link = j.find("parent").get("link")
        chain.reverse()

        self.segments = []  # (T_origin, axis or None)
        self.links = []  # 每段的子连杆名，与 segments 对齐
        self.joint_names = []
        lo, hi = [], []
        for j in chain:
            self.links.append(j.find("child").get("link"))
            o = j.find("origin")
            xyz = [float(v) for v in o.get("xyz", "0 0 0").split()] if o is not None else [0, 0, 0]
            rpy = [float(v) for v in o.get("rpy", "0 0 0").split()] if o is not None else [0, 0, 0]
            T = np.eye(4)
            T[:3, :3] = R.from_euler("xyz", rpy).as_matrix()
            T[:3, 3] = xyz
            if j.get("type") in ("revolute", "continuous"):
                a = j.find("axis")
                axis = unit(np.array([float(v) for v in a.get("xyz").split()]))
                lim = j.find("limit")
                self.joint_names.append(j.get("name"))
                lo.append(float(lim.get("lower")) if lim is not None else -np.pi)
                hi.append(float(lim.get("upper")) if lim is not None else np.pi)
                self.segments.append((T, axis))
            else:
                self.segments.append((T, None))
        self.lower = np.array(lo)
        self.upper = np.array(hi)
        self.n = len(self.joint_names)
        # link_frames 的 Rodrigues 项：每个转动关节的 K、K²
        self._KK = []
        for _, axis in self.segments:
            if axis is not None:
                x, y, z = axis
                K = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
                self._KK.append((K, K @ K))

    def fk(self, q):
        """返回 (T_tip, [每个转动关节转动前的坐标系])。"""
        T = np.eye(4)
        frames = []
        i = 0
        for T_o, axis in self.segments:
            T = T @ T_o
            if axis is not None:
                frames.append(T.copy())
                Rq = np.eye(4)
                Rq[:3, :3] = rot_axis(axis, float(q[i]))
                T = T @ Rq
                i += 1
        return T, frames

    def link_frames(self, Q):
        """N 组关节角下链上每个连杆的位姿（base 下）。Q 形状 (N, n)，返回 {连杆名: (N, 4, 4)}。"""
        Q = np.atleast_2d(np.asarray(Q, dtype=float))
        s, c = np.sin(Q)[:, :, None, None], np.cos(Q)[:, :, None, None]
        T = np.repeat(np.eye(4)[None], Q.shape[0], axis=0)
        out = {}
        i = 0
        for (T_o, axis), link in zip(self.segments, self.links):
            T = T @ T_o
            if axis is not None:
                K, K2 = self._KK[i]
                T[:, :3, :3] = T[:, :3, :3] @ (np.eye(3) + s[:, i] * K + (1.0 - c[:, i]) * K2)
                i += 1
            out[link] = T
        return out


def _closest_point_to_lines(points, dirs):
    """最小二乘求离若干直线最近的点：Σ (I − d dᵀ)(x − p) = 0。"""
    A = np.zeros((3, 3))
    b = np.zeros(3)
    for p, d in zip(points, dirs):
        M = np.eye(3) - np.outer(d, d)
        A += M
        b += M @ p
    x = np.linalg.solve(A, b)
    res = max(float(np.linalg.norm((np.eye(3) - np.outer(d, d)) @ (x - p)))
              for p, d in zip(points, dirs))
    return x, res


def _perp_basis(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """构造正交矩阵 P = [b×a, b, a]，使 Pᵀ·Rot(a,θ)·P = Rz(θ)，Pᵀ·Rot(b,θ)·P = Ry(θ)。

    a ⟂ b 且均为单位向量。这样任意“两轴相互垂直”的关节组都能投影到
    标准 Z/Y/X 轴上，用教科书欧拉角公式求闭式解。
    """
    return np.column_stack([np.cross(b, a), b, a])


# ---------------------------------------------------------------------------
# Marvin M6-CCS 7 自由度解析逆解
# ---------------------------------------------------------------------------
class MarvinAnalyticIK:
    """S-R-S（球肩 - 偏置肘 - 球腕）构型的闭式逆解。

    ======================== 构型（从 URDF 实测，零位）========================
    左臂零位向 +Y 侧平伸（右臂 −Y 镜像）：

        J1 shoulder_pitch  轴 ±Y ┐
        J2 shoulder_roll   轴 ±Z ├ 三轴交于一点 S（肩心），残差 < 0.1 mm
        J3 shoulder_yaw    轴 ±Y ┘ （零位时与 J1 共线）
        J4 elbow           轴 ±Z，与 S-W 连线有 18 mm 垂直偏置（偏置肘）
        J5 wrist_yaw       轴 ±Y ┐
        J6 wrist_roll      轴 ±Z ├ 三轴交于一点 W（腕心），残差 ≈ 0.15 mm
        J7 wrist_pitch     轴  X ┘

    肩三轴、腕三轴各自共点 ⇒ 位置与姿态解耦：
      * 腕心 W 的位置只由 q1..q4 决定；
      * 手的姿态中 q5..q7 只负责“小臂坐标系 → 手”的相对旋转。

    ============================ 偏置肘的处理 ================================
    肘轴不经过 S-W 连线，但 S、W 到肘轴的“轴向坐标”相同（都落在同一个
    垂直于肘轴的平面内，URDF 上验证）。取肘点 E 为该平面与肘轴的交点：

        L1 = |E − S|    （等效大臂，含偏置，左 ≈ 0.2851 m / 右 ≈ 0.2876 m）
        L2 = |W − E|    （等效小臂，含偏置，≈ 0.3145 m）

    S-E 固定在 link3 上，E-W 固定在 link4 上，二者都垂直于肘轴，所以
    q4 只改变三角形 S-E-W 在 E 处的夹角，且是线性关系：

        φ(q4) = φ0 + q4       φ = 从 (S−E) 转到 (W−E) 绕肘轴的有向角
        θ = |wrap(φ)|          θ = 三角形在 E 处的内角

    φ0 = 零位时的有向角（≈ ±(π − 0.12)，0.12 rad 就是 18 mm 偏置造成的
    “零位也微弯”）。偏置肘因此和标准 SRS 一样有闭式解。

    ============================ 离散解与奇异 ================================
    给定 (W, 臂角) 共有 2（肘）× 2（肩 q2 正负）组闭式解：
      * 肘：人肘只朝一边弯，固定取主分支（见 elbow_sign），限位外才用另一支；
      * 肩：(q1, q2, q3) 与 (q1+π, −q2, q3+π) 是同一个物理姿态。两支只在 q2 ≈ 0
        （大臂沿 J1 轴，侧平举）处相接。固定跟踪 q_home 所在的首选支（q2_pref）：
        它的 q1 = ±178° 接缝在身体正后方，前伸、上举、下垂都碰不到；另一支的接缝
        正好在前伸方向。不从首选支换出去；从另一支只在侧平举附近换进来。
    T-pose（手臂向正侧方伸直）正好是本机零位，也是肩奇异：J1 ≈ J3 共线，
    目标在侧方绕一小圈，J1/J2 的壳体就得转一大圈（万向节锁）。此时大臂 link3
    的姿态仍然连续，腕心仍然精确，只是 q1、q3 反向大幅同转；实机上需要关节
    速度限制。大臂从肩轴后方经过侧平举时，首选支的 q1 从前面绕回半圈（见
    _solve_shoulder 的接缝区），不换支。
    """

    def __init__(self, urdf_path: Path, tip: str):
        self.chain = UrdfChain(urdf_path, BASE_LINK, tip)
        if self.chain.n != 7:
            raise ValueError(f"{tip}: expected 7 revolute joints, got {self.chain.n}")
        self.joint_names = list(self.chain.joint_names)
        self.lower = self.chain.lower.copy()
        self.upper = self.chain.upper.copy()

        T0, F = self.chain.fk(np.zeros(7))
        axes = [f[:3, :3] @ ax for f, (_, ax) in zip(F, [s for s in self.chain.segments if s[1] is not None])]
        pts = [f[:3, 3] for f in F]
        self.axes0 = np.array(axes)  # 零位各轴方向（base）
        self._n23 = _cross3(self.axes0[1], self.axes0[2])  # 子问题 2 用

        # ---- 肩心 S、腕心 W：三轴最近点 ----
        self.S, self.res_S = _closest_point_to_lines(pts[0:3], axes[0:3])
        self.W0, self.res_W = _closest_point_to_lines(pts[4:7], axes[4:7])

        # ---- 偏置肘点 E：S 在肘轴上的投影 ----
        p4, z4 = pts[3], axes[3]
        E = p4 + float(np.dot(self.S - p4, z4)) * z4
        self.res_E = abs(float(np.dot(self.S - p4, z4) - np.dot(self.W0 - p4, z4)))
        self.L1 = float(np.linalg.norm(E - self.S))
        self.L2 = float(np.linalg.norm(self.W0 - E))

        # ---- 坐标系 A：肘关节转动前的坐标系，刚性固连在 link3（shoulder_yaw_link）上 ----
        # 肩部指数积（三轴共点 S，平移项抵消）：
        #     R_A(q1,q2,q3) = Rot(a1,q1)·Rot(a2,q2)·Rot(a3,q3)·R_A0
        self.RA0 = F[3][:3, :3].copy()
        self.s_e = self.RA0.T @ (self.S - E)   # E→S，A 系，常量
        self.w_e = self.RA0.T @ (self.W0 - E)  # E→W，A 系，q4=0 时
        self.zA = self.RA0.T @ z4              # 肘轴，A 系
        self.phi0 = float(np.arctan2(np.dot(self.zA, np.cross(self.s_e, self.w_e)),
                                     np.dot(self.s_e, self.w_e)))

        # ---- 肩部欧拉结构：J1、J3 同轴（可能反号），J2 与之垂直 ----
        a1, a2, a3 = axes[0], axes[1], axes[2]
        self.P_sh = _perp_basis(a1, a2)
        self.s3 = float(np.sign(np.dot(a1, a3)))  # a3 = s3·a1

        # ---- 腕部：在“腕零位的手坐标系”里表达 J5 J6 J7 的轴 ----
        # 空间指数积 Rot(a5)Rot(a6)Rot(a7)·R_h0 = R_h0·Rot(c5)Rot(c6)Rot(c7)，c = R_h0ᵀ a
        # ⇒ R_hand(q) = R_hand(q1..q4, 腕=0) · Rot(c5,q5)·Rot(c6,q6)·Rot(c7,q7)
        self.Rh0 = T0[:3, :3].copy()
        c5, c6, c7 = (self.Rh0.T @ axes[k] for k in (4, 5, 6))
        self.P_wr = _perp_basis(c5, c6)
        self.s7 = float(np.sign(np.dot(c7, np.cross(c6, c5))))
        # 手连杆到腕心的偏移（手坐标系下为常量），供 solve_pose 使用
        self.w_hand = self.Rh0.T @ (self.W0 - T0[:3, 3])

        # ---- 肘分支 ----
        # 给定内角 θ，q4 有两个解：wrap(+θ − φ0) 与 wrap(−θ − φ0)。
        # 主分支 = 屈肘 90° 时落在限位内的那一支（人的肘只朝一边弯）。
        self.elbow_sign = 1.0
        for s in (1.0, -1.0):
            if self._in_limit(3, wrap_pi(s * np.pi / 2 - self.phi0)):
                self.elbow_sign = s
                break
        # 主分支可达的内角范围 → |SW| 的上下限
        th = np.linspace(0.0, np.pi, 3601)
        q4 = wrap_pi(self.elbow_sign * th - self.phi0)
        ok = (q4 >= self.lower[3]) & (q4 <= self.upper[3])
        th_ok = th[ok]
        th_lo = float(th_ok.min())
        th_hi = min(float(th_ok.max()), np.pi - ELBOW_MIN_BEND)
        self.D_min = self._tri_side(th_lo) + 1e-4
        self.D_max = self._tri_side(th_hi)

        # ---- 连续性的起点（home 姿态）----
        # 肩有两支等价解，J1 限位 ±178°。前伸、肘朝下时 |q1| 最小的那一支，
        # 在人常用的工作空间（下垂 / 前伸 / 上举 / 侧举）里 q1 离限位最远。
        # 从这里开始按连续性跟踪，避免一上来落在贴限位的那一支。
        fwd = np.array([1.0, 0.0, 0.0])
        self.q_home = np.zeros(7)
        self.branched = False
        self.q2_pref = 0.0
        # 距上一帧的时间（s），q1、q2 限速用。None 表示不限速（q_home、离线一次性求解）。
        self.dt = None
        # 首选支目标的 (q1, q2) 轨迹，追不上时沿它走（_lagged）。_path_n 是累计点数，
        # _path_p 是机械臂在轨迹上的位置（累计序号，可带小数），None 表示跟得上。
        self._path = deque(maxlen=int(SHOULDER_PATH_S * IK_HZ))
        self._path_n = 0
        self._path_p = None
        self.q_home[:4], _ = self.solve_arm(
            self.S + 0.9 * self.D_max * fwd, np.array([0.0, 0.0, -1.0]), np.zeros(7)
        )
        # 首选肩支 = q_home 所在的 q2 符号。这一支的 q1 = ±178° 接缝在身体后方，
        # 前伸、上举、下垂、侧举都不碰它；另一支的接缝正好在前伸方向。
        self.q2_pref = float(np.sign(self.q_home[1]))

    # ---------------------------------------------------------------- helpers
    def _in_limit(self, i, v, tol=1e-9):
        return self.lower[i] - tol <= v <= self.upper[i] + tol

    def _tri_side(self, theta):
        return float(np.sqrt(self.L1**2 + self.L2**2 - 2 * self.L1 * self.L2 * np.cos(theta)))

    def _near(self, i, v, ref):
        """沿短路径接到 ref，再夹进限位。

        限位大约 ±178°，比一整圈窄。短路径落在限位外时停在挡块上。
        不要改走差 2π 的那一侧，否则这个关节会绕自己将近一圈。
        """
        c = float(ref) + wrap_pi(float(v) - float(ref))
        return float(np.clip(c, self.lower[i], self.upper[i]))

    @staticmethod
    def _cont(v, ref):
        """角 v 按 2π 平移到离 ref 最近的表示（不看限位）。"""
        return float(ref + wrap_pi(v - ref))

    def _reps(self, i, v):
        """v 本身，加上 v ± 2π 中落在关节 i 限位内的表示。"""
        out = [v]
        for k in (-1.0, 1.0):
            c = v + 2 * np.pi * k
            if self._in_limit(i, c):
                out.append(c)
        return out

    @staticmethod
    def _angle_about(k: np.ndarray, x: np.ndarray, y: np.ndarray) -> float:
        """绕单位轴 k 把 x 转到 y 的有向角（先把两者投影到 ⟂k 平面）。"""
        # 投影到 ⟂k 不改变 k·(x×y)；点积里减掉沿 k 的分量即可。
        kx = k[0] * x[0] + k[1] * x[1] + k[2] * x[2]
        ky = k[0] * y[0] + k[1] * y[1] + k[2] * y[2]
        xy = x[0] * y[0] + x[1] * y[1] + x[2] * y[2]
        det = (k[0] * (x[1] * y[2] - x[2] * y[1])
               + k[1] * (x[2] * y[0] - x[0] * y[2])
               + k[2] * (x[0] * y[1] - x[1] * y[0]))
        return float(np.arctan2(det, xy - kx * ky))

    def _sp2(self, q1: float, v0: np.ndarray, d: np.ndarray):
        """Paden-Kahan 子问题 2：求 (q2, q3) 使 Rot(a2,q2)·Rot(a3,q3)·v0 = t。

        中间向量 c = Rot(a3,q3)·v0 = Rot(a2,−q2)·t 同时落在两个圆锥上：
            c·a3 = v0·a3 = α,   c·a2 = t·a2 = β,   |c| = |v0|
        a2 ⟂ a3，取 n = a2 × a3：c = α·a3 + β·a2 ± √(|v0|² − α² − β²)·n
        根号内为负（冻住的 q1 让 W 够不着）时取 0，得到最近的近似解。
        """
        a1, a2, a3 = self.axes0[0], self.axes0[1], self.axes0[2]
        # t = Rot(a1, −q1)·d（Rodrigues，标量展开）
        c, s = float(np.cos(q1)), -float(np.sin(q1))
        kd = a1[0] * d[0] + a1[1] * d[1] + a1[2] * d[2]
        kxd = (a1[1] * d[2] - a1[2] * d[1], a1[2] * d[0] - a1[0] * d[2], a1[0] * d[1] - a1[1] * d[0])
        t = tuple(d[i] * c + kxd[i] * s + a1[i] * kd * (1.0 - c) for i in range(3))
        alpha = float(v0[0] * a3[0] + v0[1] * a3[1] + v0[2] * a3[2])
        beta = float(t[0] * a2[0] + t[1] * a2[1] + t[2] * a2[2])
        g2 = float(v0[0] ** 2 + v0[1] ** 2 + v0[2] ** 2) - alpha * alpha - beta * beta
        n = self._n23
        r = float(np.sqrt(max(g2, 0.0)))
        roots = []
        for sgn in (1.0, -1.0):
            cv = tuple(alpha * a3[i] + beta * a2[i] + sgn * r * n[i] for i in range(3))
            roots.append((self._angle_about(a2, cv, t), self._angle_about(a3, v0, cv)))
        return roots

    def fk(self, q):
        T, F = self.chain.fk(q)
        return T, F

    def elbow_point(self, q):
        """当前关节角下的偏置肘点 E（base）。"""
        _, F = self.chain.fk(q)
        return self.S + F[3][:3, :3] @ (-self.s_e)

    def wrist_center(self, q):
        T, _ = self.chain.fk(q)
        return T[:3, 3] + T[:3, :3] @ self.w_hand

    # ----------------------------------------------------------------- 臂角
    @staticmethod
    def arm_angle(d_hat: np.ndarray, elbow_dir: np.ndarray) -> float:
        """臂角（swivel angle）ψ 的数值定义，只用于日志 / 调试。

        参考平面 = 包含 SW 轴与重力方向 −Z 的竖直平面，ψ=0 表示肘在 SW 轴的
        正下方；绕 d̂（S→W）右手旋转为正。SW 竖直（手臂正下垂/正上举）时参考
        平面无定义，返回 nan。求解本身不依赖 ψ 的数值，直接用 elbow_dir 向量，
        所以不存在这个参考奇异。
        """
        g = np.array([0.0, 0.0, -1.0])
        r1 = g - np.dot(g, d_hat) * d_hat
        if np.linalg.norm(r1) < 0.05:
            return float("nan")
        r1 = unit(r1)
        r2 = np.cross(d_hat, r1)
        return float(np.arctan2(np.dot(elbow_dir, r2), np.dot(elbow_dir, r1)))

    # ------------------------------------------------------------- 位置部分
    def solve_arm(self, W_tgt: np.ndarray, elbow_dir: np.ndarray, q_prev: np.ndarray):
        """闭式求 q1..q4。

        W_tgt     : 目标腕心（base）
        elbow_dir : 期望肘方向，单位向量，垂直于 S→W（见 ArmIK._elbow_dir）
        返回 (q[0:4], W_clamped)
        """
        # ============ Step 1：|SW| → 肘关节 q4（余弦定理）============
        #   三角形 S-E-W：D² = L1² + L2² − 2·L1·L2·cos θ
        #   ⇒ θ = arccos((L1² + L2² − D²) / (2·L1·L2))
        #   φ(q4) = φ0 + q4，而 |φ| = θ ⇒ q4 = wrap(±θ − φ0)
        d = W_tgt - self.S
        D = float(np.linalg.norm(d))
        d_hat = d / D if D > 1e-9 else np.array([0.0, 0.0, -1.0])
        D = float(np.clip(D, self.D_min, self.D_max))
        W_used = self.S + D * d_hat
        cos_t = (self.L1**2 + self.L2**2 - D**2) / (2 * self.L1 * self.L2)
        theta = float(np.arccos(np.clip(cos_t, -1.0, 1.0)))
        q4 = None
        for s in (self.elbow_sign, -self.elbow_sign):
            c = wrap_pi(s * theta - self.phi0)
            if self._in_limit(3, c):
                q4 = float(c)
                break
        if q4 is None:
            q4 = float(np.clip(wrap_pi(self.elbow_sign * theta - self.phi0),
                               self.lower[3], self.upper[3]))

        # ============ Step 2：在 A 系（link3）里描述“机械臂自己的三角形” ============
        #   A 系中：S→E = −s_e（常量）；S→W = −s_e + Rot(zA,q4)·w_e
        #   用这两个向量建一个正交标架 {x_l, y_l, z_l}：
        #     x_l = S→W 方向；y_l = S→E 去掉沿 x_l 的分量（肘在 SW 轴周围的方位）
        e_A = -self.s_e
        v_A = e_A + rot_axis(self.zA, q4) @ self.w_e
        x_l = unit(v_A)
        y_l = unit(e_A - np.dot(e_A, x_l) * x_l)
        z_l = np.cross(x_l, y_l)

        # ============ Step 3：同样的标架在 base 中应当长什么样 ============
        #   x_b = 目标 S→W 方向；y_b = 期望肘方向（臂角 ψ 决定，由人体手肘给出）
        #   两个标架描述的是同一个刚体三角形，所以
        #       R_A · [x_l y_l z_l] = [x_b y_b z_b]
        #   ⇒ R_A = [x_b y_b z_b] · [x_l y_l z_l]ᵀ
        #   这一步把 7 自由度的冗余（绕 SW 轴自转）一次性钉死在人体肘的方位上。
        x_b = d_hat
        y_b = unit(elbow_dir - np.dot(elbow_dir, x_b) * x_b)
        z_b = _cross3(x_b, y_b)
        R_A = np.column_stack([x_b, y_b, z_b]) @ np.column_stack([x_l, y_l, z_l]).T
        best = self._solve_shoulder(R_A, (q_prev, D, d_hat, v_A, e_A, R_A @ e_A))
        self.branched = best["branched"]
        q = np.concatenate([best["q"], [q4]])
        if abs(q[3] - q_prev[3]) > np.pi / 2:
            q[3] = q_prev[3]
        q = np.clip(q, self.lower[:4], self.upper[:4])
        return q, W_used

    def _flip_twin(self, q1: float, q2: float, q3: float):
        """同一 link3 姿态在另一肩支上的表示 (q1+Δ, −q2, q3 − s3·Δ)，Δ = ±π。

        q3 取 −s3·Δ 而不是任意 ±π：插补时 q1 + s3·q3 不变，q2 ≈ 0 时肘绕大臂
        不转，小臂不会跟着甩一圈。q1、q3 有一个出限位就返回 None。
        """
        d1 = -np.pi if q1 > 0.0 else np.pi
        t1, t3 = q1 + d1, q3 - self.s3 * d1
        if not (self._in_limit(0, t1) and self._in_limit(2, t3)):
            return None
        return (t1, -q2, t3)

    def _lagged(self, G: np.ndarray, q_prev: np.ndarray, side: float):
        """q1 或 q2 这一帧走不到目标时，沿目标路径按真机速度走；跟得上返回 None。

        经过侧平举时首选支的 q1 要转半圈（逆解原值 0.2 s 转完），之后 q2 再一下走几十度。
        真机每个关节约 1 rad/s，各自追命令时 J2 先到、J1 还在转，大臂被带着从前面甩一大圈；
        J1 转完时 J2 又落后几十度，人接着做下一个动作就又偏。这里让 (q1, q2) 沿目标走过的
        路径（_path，每帧一个点，最后一个是这一帧的目标）前进：_path_p 是机械臂在路径上的
        位置，每帧往前走到 q1 或 q2 要超出 SHOULDER_RATE·dt 为止，不抄近路。“下垂 → 侧平举
        → 上举”时路径上 q1 在侧平举处一下转过半圈、那时 q2 ≈ 0，所以大臂停在 J1 轴附近，
        J1、J3 反向转到位再上去；之后 q2 竖着往上走，q1 不动。走到路径末尾就回到正常跟踪。
        q2 不越到首选支反侧。q3 在这个 q1、q2 下拟合 link3 姿态，对准弯曲平面：手臂伸直时
        q3 不影响腕心，子问题 2 给出的 q3 是任意值。
        """
        r = SHOULDER_RATE * self.dt
        cur = np.array([float(q_prev[0]), float(q_prev[1])])
        pts = np.asarray(self._path)
        n = len(pts)
        base = self._path_n - n
        if self._path_p is None:
            if np.all(np.abs(pts[-1] - cur) <= r):
                return None
            self._path_p = float(self._path_n - 2)
        p = max(self._path_p, float(base))
        i = int(np.floor(p)) - base
        f = p - np.floor(p)
        A = pts[i] if f == 0.0 or i + 1 >= n else pts[i] + f * (pts[i + 1] - pts[i])
        if np.any(np.abs(A - cur) > r):
            new = cur + np.clip(A - cur, -r, r)
        else:
            new = A
            j = i + 1
            while j < n:
                B = pts[j]
                d = B - A
                if np.all(np.abs(B - cur) <= r):
                    A, p, j = B, float(base + j), j + 1
                    new = A
                    continue
                with np.errstate(divide="ignore", invalid="ignore"):
                    lim = np.where(d > 0.0, (cur + r - A) / d, np.where(d < 0.0, (cur - r - A) / d, np.inf))
                s = float(np.clip(np.min(lim), 0.0, 1.0))
                new = A + s * d
                p = p + s * (float(base + j) - p)
                break
            if j >= n:
                p = None
        self._path_p = p
        q1, q2 = float(new[0]), float(new[1])
        if q2 * side < 0.0:
            q2 = 0.0
        _, q3 = self._fit_q23(G, q1, side, q2)
        return q1, q2, q3

    def _fit_q23(self, G: np.ndarray, q1: float, side: float, q2=None):
        """q1 固定时，让 Rz(q1)·Ry(q2)·Rz(γ) 最接近 G'（投影后的肩部旋转），γ = s3·q3。

        H = Rz(−q1)·G'。大臂沿 H 的第 3 列，Ry(q2) 只能把它放进 xz 平面：q2 取这一列在
        xz 平面里的方位。side ≠ 0 时 q2 不越到 side 的反侧（越过就停在 0，即 J1 轴上）。
        给了 q2 就用它。再取 Ry(−q2)·H 里最接近 Rz(γ) 的那个角，对准弯曲平面。
        """
        c, s = float(np.cos(q1)), float(np.sin(q1))
        H = np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]]) @ G
        if q2 is None:
            q2 = float(np.arctan2(H[0, 2], H[2, 2]))
            if side != 0.0 and q2 * side < 0.0:
                q2 = 0.0
        q2 = float(np.clip(q2, self.lower[1], self.upper[1]))
        c2, s2 = float(np.cos(q2)), float(np.sin(q2))
        K = np.array([[c2, 0.0, -s2], [0.0, 1.0, 0.0], [s2, 0.0, c2]]) @ H
        gam = float(np.arctan2(K[1, 0] - K[0, 1], K[0, 0] + K[1, 1]))
        return q2, self.s3 * gam

    def _solve_shoulder(self, R_A: np.ndarray, ctx):
        """给定 link3 目标姿态 R_A，选 q1 q2 q3。返回 dict(q, branched)。"""
        q_prev, D, d_hat, v_A, e_A, E_ideal = ctx

        # ============ Step 4：R_A → 肩三轴（ZYZ 型欧拉分解）============
        #   G = R_A · R_A0ᵀ = Rot(a1,q1)·Rot(a2,q2)·Rot(s3·a1,q3)
        #   坐标投影：P = [a2×a1, a2, a1]，G' = Pᵀ G P = Rz(q1)·Ry(q2)·Rz(s3·q3)
        #   ZYZ：G'[2,2] = cos q2
        #        G'[0,2] = cos q1·sin q2,  G'[1,2] = sin q1·sin q2
        #        G'[2,0] = −sin q2·cos γ,  G'[2,1] = sin q2·sin γ   (γ = s3·q3)
        #   sin q2 取 ± 两支：(q1, q2, γ) 与 (q1+π, −q2, γ+π) 是同一个 R_A，
        #   两支都进入候选，在 Step 6 统一挑选。
        G = self.P_sh.T @ (R_A @ self.RA0.T) @ self.P_sh
        c2 = float(np.clip(G[2, 2], -1.0, 1.0))
        s2_abs = float(np.sqrt(max(0.0, 1.0 - c2 * c2)))

        # ============ Step 5：肩奇异（q2 → 0，J1 与 J3 共线）============
        #   此时 G' → Rz(q1 + γ)，q1 单独不可观，atan2 对噪声极敏感，q1/q3 会甩。
        #   处理：权重 w = min(1, (|sin q2|/ε)²)
        #       q1 = q1_prev + w·(q1_exact − q1_prev)          （贴近奇异时冻住 q1）
        #   再在这个 q1 下用 Paden-Kahan 子问题 2 精确求 q2、q3，使腕心仍然精确到位：
        #       Rot(a2,q2)·Rot(a3,q3)·v0 = t
        #       v0 = R_A0·v_A（零位肩下的 S→W），t = Rot(a1,−q1)·d
        #   只牺牲臂角（肘绕 SW 的方位略滞后），不牺牲手的位置。
        #   远离奇异 w = 1：子问题的一个根与 Step 4 的精确解重合，全程连续。
        #
        #   J3 限位 ±178°：奇异附近 q1 + s3·q3 ≈ 常数，q1、q3 反向同转几乎不动肘
        #   （肘位移 ≈ L1·|sin q2|·Δ）。q3 挤进限位余量时，额外生成“把余量挪给 q1”
        #   的候选 q1 + s3·excess，让代价函数在“肘偏一点”和“贴限位 / 换支”之间取舍。
        w = min(1.0, (s2_abs / SHOULDER_SING_EPS) ** 2)
        v0 = self.RA0 @ v_A
        a1, a2, a3 = self.axes0[0], self.axes0[1], self.axes0[2]
        m = SHOULDER_LIMIT_MARGIN
        cands = []
        #   q1、q3 的限位 ±178° 接近 ±π：角度先取“离上一帧最近”的连续表示（可能越限，
        #   交给 Step 6 按截断误差计价），再把 ±2π 后落在限位内的表示作为“绕远路”
        #   候选加入（它是一次换支，由 COST_BRANCH 计价）。
        #
        #   首选支：上一帧已在首选支时，q1 只朝首选支的精确解走。大臂穿过侧平举（J1 轴）
        #   时，首选支的 q1 要转半圈；这里让它按 w 和 q1 限速逐帧转过去。两组 sg 都放进来
        #   的话，静止目标下 q1 会在两个目标之间来回跳，离开奇异区时还常落到另一支上，
        #   到前伸方向再撞 ±178° 接缝；q1 被限速、大臂停在 J1 轴上等它时也一样来回跳。
        #   q2 在 0 附近（|sin q2| < LO）时符号没有意义，也当作在首选支上。
        pref = self.q2_pref
        q2p = float(q_prev[1])
        prev_on_pref = (pref == 0.0 or q2p * pref >= 0.0
                        or abs(np.sin(q2p)) < SHOULDER_FLIP_SIN_LO)
        seam_zone = pref != 0.0 and prev_on_pref and s2_abs < SHOULDER_SEAM_SIN
        sgs = (pref,) if (pref != 0.0 and prev_on_pref) else (1.0, -1.0)
        W_rel = d_hat * D
        roots_of = {}

        def sp2(q1v):
            if q1v not in roots_of:
                roots_of[q1v] = self._sp2(q1v, v0, W_rel)
            return roots_of[q1v]

        #   接缝：q1 = ±178° 在首选支上对应大臂朝正后方。大臂从肩轴后方经过侧平举
        #   （下垂 → 后侧 → 上举）时，离 q_prev 最近的那个表示越过了接缝。接缝区里
        #   （|sin q2| < SEAM_SIN，只留首选支）改朝限位内的那个表示走：q1 从前面绕
        #   回去，q3 反向补偿。这时大臂离 J1 轴不到 20°，绕前面走的偏差也就这么大；
        #   硬顶接缝会一直卡到大臂离开侧平举；换支则每圈要换两次，第二次离轴很远，
        #   就是整条臂甩到侧平举再回来。顶在接缝上的那个候选不再生成，否则局部代价
        #   永远不会让它开始绕。越过接缝不足 SEAM_HYST 时仍顶在限位上，避免噪声让
        #   目标在两侧来回跳。
        #
        #   q1、q2 每帧最多走 SHOULDER_RATE·dt（_lagged）。在首选支上追不上时大臂沿目标
        #   刚走过的路径走，不抄近路；不在首选支上（启动时）只限 q1，q2、q3 按姿态拟合。
        q1_prev = float(q_prev[0])
        limited = self.dt is not None and SHOULDER_RATE is not None
        rate = SHOULDER_RATE * self.dt if limited else np.inf
        side_pref = pref if prev_on_pref else 0.0
        for sg in sgs:
            if s2_abs > 1e-9:
                q1e = float(np.arctan2(sg * G[1, 2], sg * G[0, 2]))
            else:
                q1e = q1_prev
            q1e = self._cont(q1e, q1_prev)
            dq = w * (q1e - q1_prev)
            if seam_zone and sg == pref:
                over = q1e - float(np.clip(q1e, self.lower[0], self.upper[0]))
                if abs(over) > SHOULDER_SEAM_HYST:
                    q1e_in = float(np.clip(q1e - np.sign(over) * 2.0 * np.pi,
                                           self.lower[0], self.upper[0]))
                    dq = float(np.clip(w * (q1e_in - q1_prev),
                                       -SHOULDER_SEAM_STEP, SHOULDER_SEAM_STEP))
            if sg == side_pref and limited:
                self._path.append((q1_prev + dq, pref * float(np.arctan2(s2_abs, c2))))
                self._path_n += 1
                lag = self._lagged(G, q_prev, pref)
                if lag is not None:
                    q1, q2, q3 = lag
                    for q3r in self._reps(2, self._cont(q3, q_prev[2])):
                        cands.append((q1, q2, q3r, False))
                    continue
            elif abs(dq) > rate:
                q1 = q1_prev + float(np.copysign(rate, dq))
                q2f, q3f = self._fit_q23(G, q1, 0.0)
                for q3r in self._reps(2, self._cont(q3f, q_prev[2])):
                    cands.append((q1, q2f, q3r, False))
                continue
            q1 = q1_prev + dq
            q1_list = [q1]
            for _, q3 in sp2(q1):
                q3n = self._cont(q3, q_prev[2])
                excess = q3n - float(np.clip(q3n, self.lower[2] + m, self.upper[2] - m))
                if excess != 0.0:
                    q1_list.append(q1_prev + float(np.clip(q1 + self.s3 * excess - q1_prev, -rate, rate)))
            for q1c in q1_list:
                for q1r in self._reps(0, q1c):
                    for q2, q3 in sp2(q1r):
                        for q3r in self._reps(2, self._cont(q3, q_prev[2])):
                            cands.append((q1r, q2, q3r, False))
        #   换支孪生解：非首选支、大臂靠近 J1 轴（|sin q2| ∈ [LO, HI]）、且本身
        #   相对上一帧连续的候选，再加一个同姿态的首选支表示。它按普通连续候选
        #   计价（跳变 ≈ 2π），原候选另加 COST_OFF_PREF，所以就在侧平举附近换过去。
        #   母候选必须连续：否则孪生解等于绕过了“一拍 > 90°”的检查。
        #   上一帧已在首选支时不生成：那等于 q1、q3 一拍各转半圈，绕过 q1 限速。
        if pref != 0.0 and not prev_on_pref:
            lim_lo, lim_hi = self.lower[:3], self.upper[:3]
            for q1, q2, q3, _ in list(cands):
                if q2 * pref >= 0.0 or not (
                        SHOULDER_FLIP_SIN_LO <= abs(np.sin(q2)) <= SHOULDER_FLIP_SIN_HI):
                    continue
                src = np.clip(np.array([q1, q2, q3]), lim_lo, lim_hi)
                if float(np.max(np.abs(src - q_prev[:3]))) > np.pi / 2:
                    continue
                twin = self._flip_twin(*(float(v) for v in src))
                if twin is not None:
                    cands.append((*twin, True))

        # ============ Step 6：选解 ============
        #   每个候选先截断到限位，再按截断后的真实效果计代价：
        #   w_err  截断后腕心误差（m），COST_WRIST/m。越限的代价按“手偏了多少”算，
        #          而不是按越限的弧度：同样 2° 的越限，贴着 SW 轴转的 q3 只让手偏
        #          2 mm，q2 却能偏 2 cm。
        #   jump   相对上一帧的关节跳变（rad）—— 连续性
        #   branch 肩三轴一拍 > 90° = 换支（q1+π, −q2, q3+π）或绕远路，固定代价
        #          COST_BRANCH（≈ 3 cm 腕心误差）。正常跟踪只在连续支里选；
        #          连续支腕心误差 > BRANCH_RESCUE_ERR_M 时才打开大跳候选：从非首选支
        #          换进首选支；或接缝区外、首选支内 q1/q3 不超过半圈的大跳（启动时目标
        #          离当前姿态很远）。从首选支换出去、绕远路超过半圈一律不选。
        #   e_dev  肘点偏离人体肘点 |E(q) − E*| / L1（≈ 大臂方向误差，rad），
        #          代价 e + 10e²：小偏差（奇异区挪 q1）几乎免费，大偏差（子问题另一根
        #          = 翻肘）远贵于在工作空间边界截断几毫米。
        #   margin q1、q3 侵入限位余量的量（rad），软罚，促使奇异区提前把余量挪给 q1
        #   off_pref 非首选支且 |sin q2| 在换支窗口里，COST_OFF_PREF，促使换到孪生解
        C = np.array([c[:3] for c in cands], dtype=float)
        twin = np.array([c[3] for c in cands], dtype=bool)
        qs = np.clip(C, self.lower[:3], self.upper[:3])
        step = np.abs(qs - q_prev[:3])
        is_branch = ~twin & (step.max(axis=1) > np.pi / 2)
        s2 = np.abs(np.sin(qs[:, 1]))
        if pref == 0.0:
            keep = np.ones(len(qs), dtype=bool)
        else:
            # 大跳落点要明确在首选支上：|sin q2| < LO 时大臂贴着 J1 轴，符号没有意义，
            # 下一帧就可能连续滑到另一支，再到前伸处换支甩臂。
            on_pref = (qs[:, 1] * pref > 0.0) & (s2 >= SHOULDER_FLIP_SIN_LO)
            half_turn = np.maximum(step[:, 0], step[:, 2]) <= np.pi
            # 非首选支 → 首选支：允许（就是那次一次性的换支）。
            # 首选支内的大跳：只在接缝区外、q1/q3 都不超过半圈时允许，用于启动时
            # 目标离当前姿态很远这类情况；接缝区里由“从前面绕回”处理。
            keep = ~is_branch | (on_pref & (
                (not prev_on_pref) | (prev_on_pref & (not seam_zone) & half_turn)))
            # 首选支上不连续地滑进另一支：q2 越过 0 之后，下一帧起就按另一支跟踪，
            # 到前伸 / 下垂再撞它的接缝。q1 被限速时这一根常常腕心误差最小。
            if prev_on_pref:
                keep &= ~((qs[:, 1] * pref < 0.0) & (s2 >= SHOULDER_FLIP_SIN_LO))
        R_c = (_rot_batch(a1, qs[:, 0]) @ _rot_batch(a2, qs[:, 1])
               @ _rot_batch(a3, qs[:, 2]) @ self.RA0)
        w_err = np.linalg.norm(R_c @ v_A - d_hat * D, axis=1)
        jump = step.sum(axis=1)
        e_dev = np.linalg.norm(R_c @ e_A - E_ideal, axis=1) / self.L1
        lo_m, hi_m = self.lower[[0, 2]] + m, self.upper[[0, 2]] - m
        q13 = qs[:, [0, 2]]
        margin = np.abs(q13 - np.clip(q13, lo_m, hi_m)).sum(axis=1)
        off_pref = ((pref != 0.0) & (qs[:, 1] * pref < 0.0)
                    & (s2 >= SHOULDER_FLIP_SIN_LO) & (s2 <= SHOULDER_FLIP_SIN_HI))
        cost = (COST_WRIST * w_err + jump + COST_BRANCH * is_branch
                + COST_ELBOW * (e_dev + 10.0 * e_dev * e_dev) + COST_MARGIN * margin
                + COST_OFF_PREF * off_pref)
        cost = np.where(keep, cost, np.inf)
        cont_cost = np.where(is_branch, np.inf, cost)
        br_cost = np.where(is_branch, cost, np.inf)
        ic, ib = int(np.argmin(cont_cost)), int(np.argmin(br_cost))
        has_cont, has_br = np.isfinite(cont_cost[ic]), np.isfinite(br_cost[ib])
        if has_cont and w_err[ic] <= BRANCH_RESCUE_ERR_M:
            i, rescued = ic, False
        elif has_br and (not has_cont or br_cost[ib] < cont_cost[ic]):
            i, rescued = ib, True
        elif has_cont:
            i, rescued = ic, False
        else:
            return dict(q=np.asarray(q_prev[:3], dtype=float), branched=False)
        return dict(q=qs[i].copy(), branched=bool(rescued or twin[i]))

    # ------------------------------------------------------------- 姿态部分
    def solve_wrist(self, Rd: np.ndarray, q_prev: np.ndarray) -> np.ndarray:
        """闭式求 q5..q7：Rot(c5,q5)·Rot(c6,q6)·Rot(c7,q7) = Rd。

        Rd 是“手相对腕零位手坐标系”的旋转（与肩肘无关，腕三轴共点）。
        投影：P = [c6×c5, c6, c5]，Rd' = Pᵀ Rd P = Rz(q5)·Ry(q6)·Rx(s7·q7)
        ZYX：Rd'[2,0] = −sin q6
             Rd'[1,0] = sin q5·cos q6,  Rd'[0,0] = cos q5·cos q6
             Rd'[2,1] = cos q6·sin γ,   Rd'[2,2] = cos q6·cos γ   (γ = s7·q7)
        另一支 q6' = π − q6 超出 ±60° 限位，所以腕在限位内解唯一；
        q6 = ±90° 的腕奇异也在限位外。
        """
        M = self.P_wr.T @ Rd @ self.P_wr
        q6 = float(np.arcsin(np.clip(-M[2, 0], -1.0, 1.0)))
        q5 = float(np.arctan2(M[1, 0], M[0, 0]))
        q7 = self.s7 * float(np.arctan2(M[2, 1], M[2, 2]))
        q5 = self._near(4, q5, q_prev[4])
        q7 = self._near(6, q7, q_prev[6])
        q = np.array([q5, q6, q7])
        return np.clip(q, self.lower[4:], self.upper[4:])

    def hand_rot_wrist_zero(self, q_arm: np.ndarray) -> np.ndarray:
        """腕三轴为 0 时手连杆的姿态（base），纯闭式：
        R = R_A(q1..q3) · Rot(zA, q4) · R_A0ᵀ · R_h0"""
        q = np.concatenate([q_arm[:4], np.zeros(3)])
        _, F = self.chain.fk(q)
        R_A = F[3][:3, :3]
        return R_A @ rot_axis(self.zA, q_arm[3]) @ self.RA0.T @ self.Rh0

    def solve_pose(self, T_hand: np.ndarray, elbow_dir: np.ndarray, q_prev: np.ndarray):
        """完整 6D 位姿 + 肘方向 → 7 关节（通用接口，遥操作主环用 solve_arm + solve_wrist）。"""
        Rt = T_hand[:3, :3]
        W = T_hand[:3, 3] + Rt @ self.w_hand
        q_arm, _ = self.solve_arm(W, elbow_dir, q_prev)
        Rd = self.hand_rot_wrist_zero(q_arm).T @ Rt
        return np.concatenate([q_arm, self.solve_wrist(Rd, q_prev)])


# ---------------------------------------------------------------------------
# 每条臂：人体骨骼 → 目标（腕心 + 肘方向 + 腕旋转）→ 解析解
# ---------------------------------------------------------------------------
class ArmIK:
    def __init__(self, side: str, urdf_path: Path):
        self.side = side
        self.tip_link = TIP_LINKS[side]
        self.ik = MarvinAnalyticIK(urdf_path, self.tip_link)
        self.joint_names = self.ik.joint_names
        self.sdk_perm = _sdk_perm(self.joint_names)
        # q_home 是求解器的连续跟踪起点（前伸那一支），不是这个停靠姿态。
        # 停靠角在文件顶部 Q_SAFE_RAD。全 0 的 T-pose 不能当 home：q2 = 0 是肩奇异。
        q_safe = np.array(Q_SAFE_RAD[side], dtype=float)
        lo = self.ik.lower + JOINT_POS_MARGIN
        hi = self.ik.upper - JOINT_POS_MARGIN
        if q_safe.shape != (7,) or np.any(q_safe < lo) or np.any(q_safe > hi):
            raise ValueError(f"{side} Q_SAFE_RAD outside inner joint limits: {q_safe}")
        self.q_safe = q_safe
        self.q = self.q_safe.copy()
        self.wrist_filter = OneEuroFilter(
            min_cutoff=ONE_EURO_MIN_CUTOFF, beta=ONE_EURO_BETA, dcutoff=ONE_EURO_DCUTOFF
        )
        self.elbow_filter = OneEuroFilter(
            min_cutoff=ONE_EURO_MIN_CUTOFF, beta=ONE_EURO_BETA, dcutoff=ONE_EURO_DCUTOFF
        )
        # 不做 ±π 回绕：J1/J3/J5 限位 ±178°，走“短路”穿过 180° 在实机上不可行。
        # 解析解给出的已经是限位内、逐帧连续的表示，换支时按真实路径过渡。
        self.joint_filter = OneEuroFilter(
            min_cutoff=JOINT_MIN_CUTOFF,
            beta=JOINT_BETA,
            dcutoff=ONE_EURO_DCUTOFF,
        )
        # 上一帧的肘方向。初值取停靠姿态的肘，避免第一帧从“肘朝后下”混过去。
        self._elbow_prev = unit(self.ik.elbow_point(self.q_safe) - self.ik.S)
        self.psi = float("nan")
        self.err = 0.0
        self.ok = 0
        self.miss = 0
        self.spread = 0
        self.side_push = 0
        self.branch = 0
        self._wrist_B = self._wrist_basis()
        self._wrist_R0 = rot_axis(self.ik.P_wr[:, 2], np.radians(WRIST_TWIST_OFFSET_DEG[side]))
        self._t_prev = None
        # 最近一帧进入逆解前的人体方向（/slimevr/human_dirs 用）。
        self.u_raw = None
        self.f_raw = None
        self.hand_delta = None

    # ---------------- 骨骼旋转 → 胸口系 → base（与 TRAC-IK 版本完全一致） -------
    @staticmethod
    def _xz_flip(rot: R) -> R:
        x, y, z, w = rot.as_quat()
        return R.from_quat([-x, y, -z, w])

    def _upper_chest(self, chest_rot: R, upper_rot: R) -> R:
        upper = self._xz_flip(upper_rot) if self.side == "Right" else upper_rot
        return chest_rot.inv() * upper

    def _fore_chest(self, chest_rot: R, upper_rot: R, lower_rot: R) -> R:
        # Right upper is mirrored about Y (quat x,z flip). The forearm local
        # rotation has to take the same mirror, or its hinge stays in the
        # unmirrored frame: inward flexion comes out outward.
        lower_local = R_ALIGN.inv() * lower_rot
        if self.side == "Right":
            lower_local = self._xz_flip(lower_local)
        return self._upper_chest(chest_rot, upper_rot) * lower_local

    def _hand_chest(self, chest_rot: R, upper_rot: R, lower_rot: R, hand_rot: R) -> R:
        hand_local = R_ALIGN.inv() * hand_rot
        if self.side == "Right":
            hand_local = self._xz_flip(hand_local)
        return self._fore_chest(chest_rot, upper_rot, lower_rot) * hand_local

    def _rot_to_base(self, rot_chest: R) -> R:
        """Same map as the arm-direction pipeline, applied to the whole frame.

        Rx(−90°) then Rz(+90°). Right arm negates the distal column first
        and mirrors Y afterwards; the two reflections cancel, so the result
        stays a rotation. Column 0 is the distal direction.
        """
        M = np.array(rot_chest.as_matrix(), dtype=float, copy=True)
        if self.side == "Right":
            M[:, 0] *= -1.0
        M = _RZ_P90 @ _RX_M90 @ M
        if self.side == "Right":
            M = _MIRROR_Y @ M
        U, _, Vt = np.linalg.svd(M)
        M = U @ Vt
        if np.linalg.det(M) < 0.0:
            U[:, -1] *= -1.0
            M = U @ Vt
        return R.from_matrix(M)

    def _dirs(self, chest_rot: R, upper_rot: R, lower_rot: R):
        """Unit upper-arm and forearm directions in base_link.

        VMC bone quaternions are local. With the elbow straight the forearm
        quaternion stays at its bind value, so the forearm direction is the
        upper-arm frame times that local rotation.
        """
        u = self._rot_to_base(self._upper_chest(chest_rot, upper_rot)).as_matrix()[:, 0]
        f = self._rot_to_base(self._fore_chest(chest_rot, upper_rot, lower_rot)).as_matrix()[:, 0]
        return unit(u), unit(f)

    # ---------------- 人体 → 机械臂目标点 ----------------------------------------
    def _targets(self, u: np.ndarray, f: np.ndarray):
        """把人体手臂“形状”原样搬到机械臂的等效连杆上。

        人体：肩 → 肘方向 u，肘 → 腕方向 f（base 系单位向量，已完成坐标对齐）。
        机械臂等效连杆 L1 = |SE|、L2 = |EW|（含 18 mm 偏置，见 MarvinAnalyticIK）。

            E* = S + L1·u              目标肘点
            W* = S + L1·u + L2·f       目标腕心

        这样机械臂三角形 S-E-W 与人体三角形“肩-肘-腕”相似：大臂方向相同、
        肘弯曲角相同、弯曲平面相同。人和机器臂长比例不同也没关系，
        因为只取人的方向，不取人的长度。
        """
        S = self.ik.S
        E = S + self.ik.L1 * u
        W = E + self.ik.L2 * f
        return E, W

    def _elbow_dir(self, E: np.ndarray, W: np.ndarray) -> np.ndarray:
        """人体手肘坐标 → 臂角方向向量（核心推导）。

        冗余自由度的几何含义：固定 S 和 W 后，肘点 E 只能落在一个圆上 ——
        以 SW 为轴、垂直于 SW 的平面内、圆心 C 在 SW 线上：

                       E (人体肘，已映射到机械臂尺度)
                      /|\\
                  L1 / | \\ L2
                    /  |n \\
                   S---C---W        d̂ = (W − S)/|W − S|
                                    C = S + ((E − S)·d̂)·d̂

        投影：n = (E − S) − ((E − S)·d̂)·d̂
          * n 是肘点在“垂直于 SW 的平面”上的投影 —— 正是臂角 ψ 所描述的量；
          * ψ = atan2(n·r2, n·r1)，{r1, r2} 为该平面内的参考正交基
            （见 MarvinAnalyticIK.arm_angle，r1 取重力方向 −Z 的投影）；
          * 解析解只需要 n 的方向 n̂ = n/|n|，直接作为 solve_arm 的 y_b，
            因此求解本身不受任何参考平面奇异的影响。

        伸直奇异：手臂越直 |n| 越小（|n| = L1·sin∠(u, d̂)），n̂ 被传感器噪声主导，
        若直接跟随，臂角会随噪声随机游走，最终把 q3 推过 ±178° 限位。
        处理：在臂角上做混合，而不是在向量上做加法。
          p̂  = 上一帧肘方向投影到当前 ⟂SW 平面（平行移动，SW 轴转动时臂角不丢）
          Δψ = 从 p̂ 转到 n̂ 绕 d̂ 的有向角 = ψ_human − ψ_prev
          g  = smoothstep((|n| − LO) / (HI − LO)) ∈ [0, 1]
          ŷ  = Rot(d̂, g·Δψ) · p̂        即  ψ_new = ψ_prev + g·(ψ_human − ψ_prev)
        明显弯肘（|n| ≥ HI）时完全跟随人；接近伸直（|n| ≤ LO）时完全保持；
        中间连续过渡，不会跳。
        """
        d_hat = unit(W - self.ik.S)
        v = E - self.ik.S
        n = v - np.dot(v, d_hat) * d_hat
        p = self._elbow_prev - np.dot(self._elbow_prev, d_hat) * d_hat
        if np.linalg.norm(p) < 1e-6:
            # 上一帧肘方向恰好与新 SW 共线：挑一个与 d̂ 垂直的任意方向
            p = np.cross(d_hat, [0.0, 0.0, 1.0])
            if np.linalg.norm(p) < 1e-6:
                p = np.cross(d_hat, [1.0, 0.0, 0.0])
        p = unit(p)
        n_len = float(np.linalg.norm(n))
        s = float(np.clip((n_len - ELBOW_HOLD_LO_M) / (ELBOW_HOLD_HI_M - ELBOW_HOLD_LO_M), 0.0, 1.0))
        g = s * s * (3.0 - 2.0 * s)
        if g > 0.0:
            dpsi = float(np.arctan2(np.dot(d_hat, np.cross(p, n)), np.dot(p, n)))
            y = rot_axis(d_hat, g * dpsi) @ p
        else:
            y = p
        self._elbow_prev = y
        self.psi = self.ik.arm_angle(d_hat, y)
        return y

    # ---------------- 腕 --------------------------------------------------------
    def _wrist_basis(self) -> np.ndarray:
        """B：三列依次是骨骼 X、Y、Z 在腕零位手连杆坐标里的方向。

        骨骼 X → 腕 yaw 轴 c5；人肘铰链 k_h → 机械臂屈肘轴 k_r（腕零位手系）；
        第三列由叉乘补齐，B 是正交阵、det = +1，所以 B·delta·Bᵀ 是刚体换系，
        三个转向一起对，不能单独翻某一轴。
        """
        ik = self.ik
        c5 = ik.P_wr[:, 2]
        k_r = ik.Rh0.T @ (-ik.elbow_sign * ik.axes0[3])
        k_r = unit(k_r - np.dot(k_r, c5) * c5)
        tau = np.radians(WRIST_HINGE_TILT_DEG[self.side])
        k_h = np.array([0.0, np.cos(tau), np.sin(tau)])
        e_x = np.array([1.0, 0.0, 0.0])
        robot = np.column_stack([c5, k_r, np.cross(c5, k_r)])
        bone = np.column_stack([e_x, k_h, np.cross(e_x, k_h)])
        return robot @ bone.T

    def _wrist_delta(self, chest_rot, upper_rot, lower_rot, hand_rot) -> R:
        """手骨骼相对小臂骨骼。SlimeVR 校准后手伸直时为单位阵（VMC 的手、小臂
        局部旋转都是相对重置姿态），所以直接当腕零位，不取启动第一帧。"""
        fore = self._rot_to_base(self._fore_chest(chest_rot, upper_rot, lower_rot))
        hand = self._rot_to_base(
            self._hand_chest(chest_rot, upper_rot, lower_rot, hand_rot)
        )
        return fore.inv() * hand

    def _solve_wrist(self, chest_rot, upper_rot, lower_rot, hand_rot):
        """手骨骼相对小臂骨骼的旋转 → 腕零位手坐标系里的 Rd → 闭式腕解。

        Rd = B · delta · Bᵀ · Rot(c5, θ0)（B 见 _wrist_basis，θ0 = WRIST_TWIST_OFFSET_DEG）。
        手连杆目标姿态 = R_hand(q1..q4, 腕=0) · Rd，而腕三轴共点，
        所以 Rd 正好就是 Rot(c5,q5)·Rot(c6,q6)·Rot(c7,q7)，不必知道肩肘。
        """
        if hand_rot is None:
            return self.q[4:].copy()
        delta = self._wrist_delta(chest_rot, upper_rot, lower_rot, hand_rot)
        self.hand_delta = delta
        B = self._wrist_B
        Rd = B @ delta.as_matrix() @ B.T @ self._wrist_R0
        q_wr = self.ik.solve_wrist(Rd, self.q)
        return np.clip(q_wr, self.ik.lower[4:], self.ik.upper[4:])

    # ---------------- 主入口 ----------------------------------------------------
    def _ik_dt(self, now: float):
        """把距上一帧的时间交给求解器（q1、q2 限速）。最多按 50 ms 算，停顿之后不会一步追完。
        SHOULDER_RATE 为 None 时不限速。"""
        dt = 1.0 / IK_HZ if self._t_prev is None else float(now) - self._t_prev
        self._t_prev = float(now)
        self.ik.dt = None if SHOULDER_RATE is None else float(np.clip(dt, 0.0, 0.05))

    def step(self, chest_rot, upper_rot, lower_rot, now: float, hand_rot=None):
        self._ik_dt(now)
        u, f = self._dirs(chest_rot, upper_rot, lower_rot)
        self.u_raw, self.f_raw = u.copy(), f.copy()
        if hand_rot is None:
            self.hand_delta = None
        # 前平举 / 上举的方向如果朝中线偏，左右会叠在一起。侧平举和下垂的
        # 偏航为 0，这里不动。u、f 转同一个角，屈肘角度保留。
        yaw = _spread_yaw(u, self.side)
        if abs(yaw) > 1e-4:
            u = unit(_yaw_z(u, yaw))
            f = unit(_yaw_z(f, yaw))
            self.spread += 1
        # 侧平举附近往前推，让机械臂从 J1 轴前方经过。u、f 转同一个角，屈肘不变。
        Rs = _side_deflect(u, self.side)
        if Rs is not None:
            u = unit(Rs @ u)
            f = unit(Rs @ f)
            self.side_push += 1
        E_raw, W_raw = self._targets(u, f)
        W = self.wrist_filter.apply(W_raw, t=now)
        E = self.elbow_filter.apply(E_raw, t=now)
        y = self._elbow_dir(E, W)

        q_arm, W_used = self.ik.solve_arm(W, y, self.q)
        if self.ik.branched:
            self.branch += 1
        q_wr = self._solve_wrist(chest_rot, upper_rot, lower_rot, hand_rot)
        q = np.concatenate([q_arm, q_wr])

        # 截断到限位后回代正解检查腕心（解析解本身精确，误差只来自限位 / 可达域裁剪）
        self.err = float(np.linalg.norm(self.ik.wrist_center(q) - W))
        if self.err <= IK_POS_TOL_M:
            self.ok += 1
        else:
            self.miss += 1
        self.q = q
        q_pub = np.clip(self.joint_filter.apply(q, t=now), self.ik.lower, self.ik.upper)
        return q_pub, q.copy(), T_to_pose6(W_used, R.identity()), E


# ---------------------------------------------------------------------------
# 防穿模
# ---------------------------------------------------------------------------
_STL_RECORD = np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")])


def _load_stl(path: Path) -> np.ndarray:
    """二进制 STL → 三角形顶点 (N, 3, 3)。"""
    raw = path.read_bytes()
    n = int(np.frombuffer(raw, dtype="<u4", count=1, offset=80)[0]) if len(raw) >= 84 else -1
    if n < 0 or len(raw) < 84 + 50 * n:
        raise ValueError(f"{path}: 不是二进制 STL")
    rec = np.frombuffer(raw, dtype=_STL_RECORD, count=n, offset=84)
    return rec["v"].reshape(-1, 3, 3).astype(float)


def _mesh_file(urdf_path: Path, uri: str) -> Path:
    """package://<包>/meshes/x.STL 按 URDF 所在的包目录解析（包名和目录名可以不同）。"""
    if uri.startswith("file://"):
        return Path(uri[len("file://"):])
    if uri.startswith("package://"):
        return urdf_path.parent.parent / uri[len("package://"):].split("/", 1)[1]
    return urdf_path.parent / uri


def _surface_points(tris: np.ndarray, h: float, dedupe: bool) -> np.ndarray:
    """三角面上间距不大于 h 的采样点：顶点，加上大三角形内部的重心网格。dedupe 时按 h 体素去重。"""
    pts = [tris.reshape(-1, 3)]
    edge = np.linalg.norm(tris - np.roll(tris, 1, axis=1), axis=2).max(axis=1)
    k_all = np.minimum(np.ceil(edge / h).astype(int), 64)
    for k in np.unique(k_all[k_all > 1]):
        t = tris[k_all == k]
        i, j = np.meshgrid(np.arange(k + 1), np.arange(k + 1), indexing="ij")
        m = (i + j) <= k
        a = (i[m] / k)[None, :, None]
        b = (j[m] / k)[None, :, None]
        p = t[:, None, 0] + a * (t[:, None, 1] - t[:, None, 0]) + b * (t[:, None, 2] - t[:, None, 0])
        pts.append(p.reshape(-1, 3))
    p = np.concatenate(pts)
    if dedupe:
        _, idx = np.unique(np.floor(p / h).astype(np.int64), axis=0, return_index=True)
        p = p[np.sort(idx)]
    return p


def _slabs(p: np.ndarray, dz: float):
    """按 z 每 dz 一层，取每层点的 x/y 外包。返回 z0、中心 (K, 2)、半宽 (K, 2)。空层半宽为负。"""
    z0 = float(np.floor(p[:, 2].min() / dz) * dz)
    k = np.floor((p[:, 2] - z0) / dz).astype(int)
    K = int(k.max()) + 1
    lo = np.full((K, 2), np.inf)
    hi = np.full((K, 2), -np.inf)
    np.minimum.at(lo, k, p[:, :2])
    np.maximum.at(hi, k, p[:, :2])
    empty = ~np.all(lo <= hi, axis=1)
    c = np.where(empty[:, None], 0.0, 0.5 * (lo + hi))
    e = np.where(empty[:, None], -1e3, 0.5 * (hi - lo))
    return z0, c, e


def _slice_spheres(p: np.ndarray, h: float):
    """沿外包盒最长方向每 h 切一片，每片一个包住片内所有点的球。返回球心 (S, 3)、半径 (S,)。"""
    lo, hi = p.min(axis=0), p.max(axis=0)
    ax = int(np.argmax(hi - lo))
    k = np.floor((p[:, ax] - lo[ax]) / h).astype(int)
    cs, rs = [], []
    for i in np.unique(k):
        s = p[k == i]
        c = 0.5 * (s.min(axis=0) + s.max(axis=0))
        cs.append(c)
        rs.append(float(np.linalg.norm(s - c, axis=1).max()))
    return np.array(cs), np.array(rs)


def _box_sd(P: np.ndarray, c: np.ndarray, e: np.ndarray) -> np.ndarray:
    """点 P (..., 3) 到若干轴对齐盒子（中心 c、半宽 e，(B, 3)）的有符号距离，取并集（最小值）。"""
    q = np.abs(P[..., None, :] - c) - e
    sd = np.linalg.norm(np.maximum(q, 0.0), axis=-1) + np.minimum(q.max(axis=-1), 0.0)
    return sd.min(axis=-1)


def _sphere_gap(ca, ra, cb, rb) -> np.ndarray:
    """两组球 (N, A, 3)/(A,) 与 (N, B, 3)/(B,) 两两表面间距，返回 (N, A·B)。"""
    d = np.linalg.norm(ca[:, :, None, :] - cb[:, None, :, :], axis=-1) - ra[:, None] - rb[None, :]
    return d.reshape(d.shape[0], -1)


class BodyCollision:
    """防穿模：臂 ↔ 躯干、左臂 ↔ 右臂、腕手 ↔ 本臂肩部。几何取自 URDF 碰撞网格。

    *_violation 返回侵入量 COLLISION_MARGIN_M − 间距，每列一个采样点、一对球或一对连杆，
    > 0 即太近。判定只和同一批里的起点（第 0 行）比：起点不碰的列走过去不得 > 0；
    起点已经 > 0 的列不得再增大。这样贴着身体时，离开或沿表面移动都放行，只有往里走才拦。
    """

    def __init__(self, arms: dict, urdf_path: Path):
        root = ET.parse(str(urdf_path)).getroot()
        meshes = {}
        for link in root.findall("link"):
            col = link.find("collision")
            mesh = col.find("geometry/mesh") if col is not None else None
            if mesh is None:
                continue
            o = col.find("origin")
            T = np.eye(4)
            if o is not None:
                T[:3, :3] = R.from_euler("xyz", [float(v) for v in o.get("rpy", "0 0 0").split()]).as_matrix()
                T[:3, 3] = [float(v) for v in o.get("xyz", "0 0 0").split()]
            meshes[link.get("name")] = (_mesh_file(urdf_path, mesh.get("filename")), T)

        def tris(name, T_world=None):
            path, T_c = meshes[name]
            T = T_c if T_world is None else T_world @ T_c
            return _load_stl(path) @ T[:3, :3].T + T[:3, 3]

        self.chains = {side: arm.ik.chain for side, arm in arms.items()}
        self.pre = {side: side.lower() + "_" for side in arms}

        body = _surface_points(tris(BASE_LINK), 0.5 * BODY_SLAB_M, dedupe=False)
        self.z0, self.slab_c, self.slab_e = _slabs(body, BODY_SLAB_M)
        # 每层连同上下 W 层的外包盒：到它的距离是到这些层距离的下界，用来先筛掉远处的点。
        K = len(self.slab_c)
        W = self._slab_window(COLLISION_MARGIN_M)
        full = self.slab_e[:, 0] >= 0.0
        lo = np.where(full[:, None], self.slab_c - self.slab_e, np.inf)
        hi = np.where(full[:, None], self.slab_c + self.slab_e, -np.inf)
        wlo, whi = lo.copy(), hi.copy()
        for off in range(-W, W + 1):
            src = np.clip(np.arange(K) + off, 0, K - 1)
            wlo = np.minimum(wlo, lo[src])
            whi = np.maximum(whi, hi[src])
        zlo = self.z0 + (np.arange(K) - W) * BODY_SLAB_M
        zhi = self.z0 + (np.arange(K) + W + 1) * BODY_SLAB_M
        empty = ~np.all(wlo <= whi, axis=1)
        self.win_c = np.column_stack([np.where(empty[:, None], 0.0, 0.5 * (wlo + whi)), 0.5 * (zlo + zhi)])
        self.win_e = np.column_stack([np.where(empty[:, None], -1e3, 0.5 * (whi - wlo)), 0.5 * (zhi - zlo)])
        mounts = []
        for side, chain in self.chains.items():
            name = self.pre[side] + "body_link"
            T = chain.link_frames(np.zeros((1, chain.n)))[name][0]
            p = tris(name, T).reshape(-1, 3)
            mounts.append((p.min(axis=0), p.max(axis=0)))
        self.mount_c = np.array([0.5 * (lo + hi) for lo, hi in mounts])
        self.mount_e = np.array([0.5 * (hi - lo) for lo, hi in mounts])

        self.pts = {}
        self.sph = {}
        sphere_links = set(ARM_CHECK_LINKS) | {n for a, b in SELF_CHECK_PAIRS for n in a + b}
        for side in self.chains:
            pre = self.pre[side]
            self.pts[side] = [
                (pre + n, _surface_points(tris(pre + n), ARM_SAMPLE_M, dedupe=True))
                for n in BODY_CHECK_LINKS
            ]
            self.sph[side] = {
                pre + n: _slice_spheres(_surface_points(tris(pre + n), 0.005, dedupe=True), SPHERE_SLICE_M)
                for n in sphere_links
            }
        # 所有球拼成一张表，每次一起变换到 base。BODY_CHECK_LINKS 排在最前，
        # body_starts 是其中每个连杆的起始列。每个连杆另有一个外接球，臂 ↔ 臂先用它筛。
        order = list(BODY_CHECK_LINKS) + sorted(sphere_links - set(BODY_CHECK_LINKS))
        self._pair_j = np.array([order.index(n) for n in ARM_CHECK_LINKS])
        self._links, self._sph_c, self._sph_r, self._sph_l, self._sph_i = {}, {}, {}, {}, {}
        self._bound, self._n_body, self._body_starts, self._self_idx = {}, {}, {}, {}
        for side in self.chains:
            links = [self.pre[side] + n for n in order]
            cs, rs, ls, idx, bc, br = [], [], [], {}, [], []
            k = 0
            for j, n in enumerate(links):
                c, r = self.sph[side][n]
                idx[n] = np.arange(k, k + len(r))
                k += len(r)
                cs.append(c)
                rs.append(r)
                ls.append(np.full(len(r), j))
                m = 0.5 * ((c - r[:, None]).min(axis=0) + (c + r[:, None]).max(axis=0))
                bc.append(m)
                br.append(float(np.max(np.linalg.norm(c - m, axis=1) + r)))
            self._links[side] = links
            self._sph_c[side] = np.concatenate(cs)
            self._sph_r[side] = np.concatenate(rs)
            self._sph_l[side] = np.concatenate(ls)
            self._sph_i[side] = idx
            self._bound[side] = (np.array(bc), np.array(br))
            nb = np.array([len(idx[l]) for l in links[:len(BODY_CHECK_LINKS)]])
            self._n_body[side] = int(nb.sum())
            self._body_starts[side] = np.concatenate([[0], np.cumsum(nb)[:-1]])
            pre = self.pre[side]
            self._self_idx[side] = [
                (np.concatenate([idx[pre + n] for n in distal]), np.concatenate([idx[pre + n] for n in proximal]))
                for distal, proximal in SELF_CHECK_PAIRS
            ]
        self._sph_reach = max(float(r.max()) for r in self._sph_r.values()) + COLLISION_MARGIN_M + 0.005

    def summary(self) -> str:
        n_slab = int(np.sum(self.slab_e[:, 0] >= 0.0))
        n_pts = sum(len(p) for _, p in self.pts["Left"])
        n_sph = sum(len(r) for _, r in self.sph["Left"].values())
        return f"躯干 {n_slab} 层 + 肩座 2 盒，每臂 {n_pts} 个表面点、{n_sph} 个球，余量 {COLLISION_MARGIN_M*1e3:.0f} mm"

    # ---------------- 距离 ----------------------------------------------------
    @staticmethod
    def _slab_window(reach: float) -> int:
        """离点所在层超过这么多层的层，竖直方向就已隔开 reach 以上。"""
        return int(np.ceil(reach / BODY_SLAB_M)) + 1

    def _body_sd(self, P: np.ndarray, reach: float = COLLISION_MARGIN_M) -> np.ndarray:
        """点 P (..., 3) 到躯干的有符号距离。真实距离小于 reach 时精确，否则只保证返回值不小于 reach。

        reach 取余量时，先用外包盒的下界筛掉远处的点。其余点只算所在层上下 W 层。
        点在层内时深度取这一层的水平深度（不比真实深度浅）。
        """
        K = len(self.slab_c)
        k0 = np.floor((P[..., 2] - self.z0) / BODY_SLAB_M).astype(int)
        if reach <= COLLISION_MARGIN_M:
            kc = np.clip(k0, 0, K - 1)
            q = np.abs(P - self.win_c[kc]) - self.win_e[kc]
            best = np.linalg.norm(np.maximum(q, 0.0), axis=-1) + np.minimum(q.max(axis=-1), 0.0)
            near = best < reach
        else:
            best = np.full(P.shape[:-1], np.inf)
            near = np.ones(P.shape[:-1], dtype=bool)
        W = self._slab_window(reach)
        if near.any():
            Pn = P[near]
            k = k0[near][:, None] + np.arange(-W, W + 1)
            kc = np.clip(k, 0, K - 1)
            qxy = np.abs(Pn[:, None, :2] - self.slab_c[kc]) - self.slab_e[kc]
            qz = np.abs(Pn[:, None, 2] - (self.z0 + (kc + 0.5) * BODY_SLAB_M)) - 0.5 * BODY_SLAB_M
            out = np.sqrt(np.sum(np.maximum(qxy, 0.0) ** 2, axis=-1) + np.maximum(qz, 0.0) ** 2)
            inside = np.where(qz <= 0.0, np.minimum(qxy.max(axis=-1), 0.0), 0.0)
            best[near] = np.where((k >= 0) & (k < K), out + inside, np.inf).min(axis=1)
        lo = (self.mount_c - self.mount_e).min(axis=0) - reach
        hi = (self.mount_c + self.mount_e).max(axis=0) + reach
        near = np.all((P > lo) & (P < hi), axis=-1)
        if near.any():
            best[near] = np.minimum(best[near], _box_sd(P[near], self.mount_c, self.mount_e))
        return best

    @staticmethod
    def _xform(F, n, p):
        """连杆 n 坐标系下的点 p (S, 3) → base 下 (N, S, 3)。"""
        return np.einsum("nij,sj->nsi", F[n][:, :3, :3], p) + F[n][:, None, :3, 3]

    def _pose(self, side: str, Q):
        """N 组关节角下的连杆位姿 F、球表里各连杆的旋转 / 平移、所有球心（base）。"""
        F = self.chains[side].link_frames(Q)
        links = self._links[side]
        Rs = np.stack([F[n][:, :3, :3] for n in links], axis=1)
        ts = np.stack([F[n][:, :3, 3] for n in links], axis=1)
        li = self._sph_l[side]
        C = np.einsum("nsij,sj->nsi", Rs[:, li], self._sph_c[side]) + ts[:, li]
        return F, Rs, ts, C

    def _arm_v(self, side: str, pose) -> np.ndarray:
        """单臂侵入量：臂 ↔ 躯干（每个表面点一列）、腕手 ↔ 本臂肩部（每对球一列）。"""
        F, _, _, C = pose
        r = self._sph_r[side]
        nb = self._n_body[side]
        # 表面点都在本连杆的球里（球用更密的采样建，差不到 5 mm）。球离躯干超过余量时
        # 这些点也一定超过，填下界即可，不必逐点算。
        g = self._body_sd(C[:, :nb], self._sph_reach) - r[:nb]
        lb_all = np.minimum.reduceat(g, self._body_starts[side], axis=1) - 0.005
        cols = []
        for j, (n, p) in enumerate(self.pts[side]):
            lb = lb_all[:, j]
            v = np.repeat((COLLISION_MARGIN_M - lb)[:, None], len(p), axis=1)
            rows = np.flatnonzero(lb < COLLISION_MARGIN_M)
            if rows.size:
                v[rows] = COLLISION_MARGIN_M - self._body_sd(self._xform({n: F[n][rows]}, n, p))
            cols.append(v)
        for ia, ib in self._self_idx[side]:
            cols.append(COLLISION_MARGIN_M - _sphere_gap(C[:, ia], r[ia], C[:, ib], r[ib]))
        return np.concatenate(cols, axis=1)

    def _pair_v(self, pose_l, pose_r) -> np.ndarray:
        """左右臂侵入量。远的连杆对一对一列（外接球），近的连杆对每对球一列。
        哪些连杆对算“近”取决于这一批里的所有行，所以列只在同一次调用内可比。"""
        _, RL, tL, CL = pose_l
        _, RR, tR, CR = pose_r
        j = self._pair_j
        bl, rl = self._bound["Left"]
        br, rr = self._bound["Right"]
        cl = np.einsum("nlij,lj->nli", RL[:, j], bl[j]) + tL[:, j]
        cr = np.einsum("nlij,lj->nli", RR[:, j], br[j]) + tR[:, j]
        G = np.linalg.norm(cl[:, :, None] - cr[:, None], axis=-1) - rl[j][:, None] - rr[j][None, :]
        near = (G < COLLISION_MARGIN_M).any(axis=0)
        cols = [COLLISION_MARGIN_M - G[:, ~near]]
        nl, nr = self._links["Left"], self._links["Right"]
        sl, sr = self._sph_r["Left"], self._sph_r["Right"]
        for a, b in np.argwhere(near):
            ia = self._sph_i["Left"][nl[j[a]]]
            ib = self._sph_i["Right"][nr[j[b]]]
            cols.append(COLLISION_MARGIN_M - _sphere_gap(CL[:, ia], sl[ia], CR[:, ib], sr[ib]))
        return np.concatenate(cols, axis=1)

    def arm_violation(self, side: str, Q) -> np.ndarray:
        """单臂 N 组关节角的侵入量 (N, K)，> 0 即太近。"""
        return self._arm_v(side, self._pose(side, Q))

    def pair_violation(self, QL, QR) -> np.ndarray:
        """左右臂 N 组关节角的侵入量 (N, K)，> 0 即太近。"""
        return self._pair_v(self._pose("Left", QL), self._pose("Right", QR))

    # ---------------- 路径 ----------------------------------------------------
    def check(self, Q: dict, keys=None) -> dict:
        """Q = {side: (N, 7)}，各臂行数相同，第 0 行是起点。

        返回每一行是否比起点更深：{side: (N,)}，两臂都在时另有 "pair"。keys 限定只算其中几项。
        每条臂的正解只算一次，躯干、本臂、两臂互碰共用。
        """
        want = set(Q) | ({"pair"} if len(Q) == 2 else set()) if keys is None else set(keys)
        pose = {s: self._pose(s, Q[s]) for s in Q if s in want or "pair" in want}
        out = {}
        for s in Q:
            if s in want:
                out[s] = self._deeper(self._arm_v(s, pose[s]))
        if "pair" in want and "Left" in pose and "Right" in pose:
            out["pair"] = self._deeper(self._pair_v(pose["Left"], pose["Right"]))
        return out

    @staticmethod
    def _deeper(V: np.ndarray) -> np.ndarray:
        """每一行是否比第 0 行更深（见类说明）。"""
        return np.any(V > np.maximum(V[0], 0.0) + 1e-6, axis=1)

    def limit(self, q0: dict, q1: dict, chunk: int = 4) -> dict:
        """两臂从 q0 沿关节空间直线按同一比例 t 走向 q1，走到将要穿模之前为止。

        只看前 COLLISION_LOOKAHEAD_RAD：前瞻内没碰上就原样返回 q1（更远处等走近了再查，
        0.5 rad 足够刹住）。各臂对躯干 / 本臂各自截断；两臂互碰时两臂都截到互碰之前。
        chunk 是第一块查几个采样（之后逐块加倍）：贴着身体时取小，第一块就碰上；
        预计畅通时取大，一次查完。返回 {side: (q, hit, short)}：hit = 碰上了，short = 落点不是 q1。
        """
        a = {s: np.asarray(v, dtype=float) for s, v in q0.items()}
        d = {s: np.asarray(q1[s], dtype=float) - a[s] for s in a}
        span = max(float(np.max(np.abs(v))) for v in d.values())
        if span < 1e-9:
            return {s: (a[s].copy(), False, False) for s in a}
        t_max = min(1.0, COLLISION_LOOKAHEAD_RAD / span)
        n = max(1, int(np.ceil(span * t_max / COLLISION_STEP_RAD)))
        ts = np.linspace(0.0, t_max, n + 1)

        def rows(tt):
            return {s: a[s] + tt[:, None] * d[s] for s in a}

        def first_bad(key_set, tt):
            """tt 上逐行查（前面补上起点），返回 {key: 第一个更深的下标}。"""
            bad = self.check(rows(np.concatenate([[0.0], tt])), keys=key_set)
            return {k: int(np.argmax(v[1:])) for k, v in bad.items() if v[1:].any()}

        pending = set(a) | ({"pair"} if len(a) == 2 else set())
        stop = {}
        k0, size = 1, max(1, int(chunk))
        while pending and k0 <= n:
            k1 = min(n, k0 + size - 1)
            hits = first_bad(pending, ts[k0:k1 + 1])
            if hits:
                # 各项在自己那一格里细分，拼成一批算。
                lows = {key: float(ts[k0 + i - 1]) for key, i in hits.items()}
                fine = {key: np.linspace(lows[key], float(ts[k0 + i]), COLLISION_REFINE + 1)[1:]
                        for key, i in hits.items()}
                keys = list(hits)
                tt = np.concatenate([fine[key] for key in keys])
                bad = self.check(rows(np.concatenate([[0.0], tt])), keys=keys)
                for m, key in enumerate(keys):
                    seg = bad[key][1 + m * COLLISION_REFINE:1 + (m + 1) * COLLISION_REFINE]
                    j = int(np.argmax(seg)) if seg.any() else COLLISION_REFINE - 1
                    stop[key] = (lows[key] if j == 0 else float(fine[key][j - 1]), True)
                    pending.discard(key)
            k0, size = k1 + 1, 2 * size
        for key in pending:
            stop[key] = (1.0, False)
        out = {}
        for s in a:
            t, hit = stop[s]
            if "pair" in stop:
                t, hit = min(t, stop["pair"][0]), hit or stop["pair"][1]
            out[s] = (a[s] + t * d[s], hit, t < 1.0)
        return out

    def clear(self, q0: dict, q1: dict, plans: dict, horizon: float) -> bool:
        """快速判定：直线前 COLLISION_LOOKAHEAD_RAD 和 Hermite 接下来 horizon 秒都不会更深。一次批量算完。

        直线的采样和 limit 相同，为 True 时 limit 不会截、segment_ok 也全通过，可以直接提交；
        否则走 limit → 重接 → segment_ok。
        """
        a = {s: np.asarray(v, dtype=float) for s, v in q0.items()}
        d = {s: np.asarray(q1[s], dtype=float) - a[s] for s in a}
        span = max(float(np.max(np.abs(v))) for v in d.values())
        t_max = min(1.0, COLLISION_LOOKAHEAD_RAD / span) if span > 1e-9 else 1.0
        n = max(1, int(np.ceil(span * t_max / COLLISION_STEP_RAD)))
        ts = np.linspace(0.0, t_max, n + 1)
        rows = {}
        for s, (p0, v0, p1, v1, T) in plans.items():
            s_max = min(1.0, horizon / max(float(T), 1e-3))
            herm, _, _ = _eval_hermite(p0, v0, p1, v1, T, s_max * np.linspace(0.0, 1.0, 4)[1:])
            rows[s] = np.vstack([a[s] + ts[:, None] * d[s], herm])
        return not any(bool(v.any()) for v in self.check(rows).values())

    def segment_ok(self, plans: dict, horizon: float) -> dict:
        """检查每段 Hermite 接下来 horizon 秒会不会比起点更深。两臂互碰时两边都不行。"""
        rows = {}
        for side, (q0, v0, q1, v1, T) in plans.items():
            s_max = min(1.0, horizon / max(float(T), 1e-3))
            rows[side], _, _ = _eval_hermite(q0, v0, q1, v1, T, s_max * np.linspace(0.0, 1.0, 4))
        bad = self.check(rows)
        ok = {side: not bool(bad[side].any()) for side in rows}
        if "pair" in bad and bad["pair"].any():
            ok = {side: False for side in ok}
        return ok


# ---------------------------------------------------------------------------
# 动捕异常检测 / 超速在线报警
# ---------------------------------------------------------------------------
# VMC 的局部位置：LowerArm 相对 UpperArm 的偏移 = 大臂长，Hand 相对 LowerArm = 小臂长。
_SEG_OF_BONE = {
    "LeftLowerArm": "左大臂",
    "LeftHand": "左小臂",
    "RightLowerArm": "右大臂",
    "RightHand": "右小臂",
}
_MOCAP_KIND = {
    "format": "格式错误",
    "nan": "NaN/Inf",
    "quat": "四元数非单位",
    "pos": "位置越界",
    "len": "骨长不合理",
    "jump": "跳变",
}


def _jump_desc(q_a, p_a, t_a, q_b, p_b, t_b):
    """b 相对 a 的姿态 / 位置跳变超过允许量时返回说明，否则 None。"""
    dt = min(max(float(t_b - t_a), 0.0), MOCAP_JUMP_DT_MAX)
    ang = 2.0 * float(np.arccos(min(1.0, abs(float(np.dot(q_a, q_b))))))
    lim = max(MOCAP_ROT_JUMP_MIN, MOCAP_ROT_RATE_MAX * dt)
    if ang > lim:
        return f"转角 {np.degrees(ang):.0f}° > {np.degrees(lim):.0f}°"
    dp = float(np.linalg.norm(p_b - p_a))
    lim = max(MOCAP_POS_JUMP_MIN, MOCAP_POS_RATE_MAX * dt)
    if dp > lim:
        return f"位移 {dp * 1e3:.0f} mm > {lim * 1e3:.0f} mm"
    return None


class _BoneGuard:
    __slots__ = (
        "q", "p", "t", "t_rx", "hold_until", "seg_ref", "last_kind", "rejects",
        "cand_q", "cand_p", "cand_t0", "cand_t",
    )

    def __init__(self):
        # 上一帧合格样本：单位四元数 (x, y, z, w)、局部位置、时刻。
        self.q = None
        self.p = None
        self.t = None
        self.t_rx = None
        self.hold_until = 0.0
        self.seg_ref = None
        self.last_kind = None
        self.rejects = 0
        # 跳变之后的候选新基准。
        self.cand_q = None
        self.cand_p = None
        self.cand_t0 = 0.0
        self.cand_t = 0.0


class MocapMonitor:
    """OSC 入站逐骨骼校验。ingest 在 OSC 线程里调，其余在逆解线程里调。

    丢弃：字段数不对、NaN/Inf、四元数模长偏离 1、位置越界、骨长超范围、相对上一帧
    合格样本的转角 / 位移跳变。被丢的样本不进 bone_raw_osc，逆解继续用上一帧。
    跳变之后的新值如果自洽 MOCAP_REANCHOR_S（追踪器重置、重新校准），认它为新基准。
    bad_reason 给出某根骨骼此刻能不能用：超时没有合格样本、或刚恢复还在观察期都不能用。
    从没收到过的骨骼不算异常，由 bone_poses 里有没有它决定。
    """

    def __init__(self):
        self._lock = threading.Lock()
        self._bones = {name: _BoneGuard() for name in BONE_NAMES}
        # (骨骼, 类型) → [未报次数, 最近一次说明, 上次 WARN 时刻]
        self._events = {}

    def _note(self, name, kind, detail):
        e = self._events.setdefault((name, kind), [0, "", -1e9])
        e[0] += 1
        e[1] = detail

    def _reject(self, g, name, kind, detail):
        g.rejects += 1
        g.last_kind = kind
        self._note(name, kind, detail)
        return None

    def _seg_bad(self, g, length):
        if length < MOCAP_SEG_LEN_PRESENT_M:
            return None
        lo, hi = MOCAP_SEG_LEN_M
        if not lo <= length <= hi:
            return f"长 {length * 1e3:.0f} mm 不在 {lo * 1e3:.0f}–{hi * 1e3:.0f} mm"
        return None

    def _seg_changed(self, g, length):
        if length < MOCAP_SEG_LEN_PRESENT_M or g.seg_ref is None:
            return None
        if abs(length / g.seg_ref - 1.0) > MOCAP_SEG_LEN_REL:
            return f"长 {length * 1e3:.0f} mm，首次读数 {g.seg_ref * 1e3:.0f} mm"
        return None

    def _accept(self, g, name, q, p, now):
        g.q, g.p, g.t = q, p, now
        g.cand_q = None
        if name in _SEG_OF_BONE:
            length = float(np.linalg.norm(p))
            if length >= MOCAP_SEG_LEN_PRESENT_M and g.seg_ref is None:
                g.seg_ref = length
        return (*p.tolist(), *q.tolist())

    def ingest(self, name, args, now):
        """校验一帧 /VMC/Ext/Bone/Pos。合格返回 (x, y, z, qx, qy, qz, qw)，四元数已归一化；否则 None。"""
        with self._lock:
            g = self._bones[name]
            g.t_rx = now
            try:
                v = np.array([float(a) for a in args[:7]], dtype=float)
            except (TypeError, ValueError):
                v = None
            if v is None or v.shape != (7,):
                return self._reject(g, name, "format", f"{len(args)} 个字段")
            if not np.all(np.isfinite(v)):
                return self._reject(g, name, "nan", "数据含 NaN / Inf")
            p, q = v[:3], v[3:]
            n = float(np.linalg.norm(q))
            if abs(n - 1.0) > MOCAP_QUAT_NORM_TOL:
                return self._reject(g, name, "quat", f"模长 {n:.3f}")
            q = q / n
            pn = float(np.linalg.norm(p))
            if pn > MOCAP_POS_MAX_M:
                return self._reject(g, name, "pos", f"位置模长 {pn:.2f} m")
            if name in _SEG_OF_BONE:
                bad = self._seg_bad(g, pn)
                if bad:
                    return self._reject(g, name, "len", f"{_SEG_OF_BONE[name]}{bad}")
            if g.q is None:
                return self._accept(g, name, q, p, now)
            why = _jump_desc(g.q, g.p, g.t, q, p, now)
            if why is None and name in _SEG_OF_BONE:
                why = self._seg_changed(g, pn)
                why = None if why is None else f"{_SEG_OF_BONE[name]}{why}"
            if why is not None:
                consistent = g.cand_q is not None and _jump_desc(g.cand_q, g.cand_p, g.cand_t, q, p, now) is None
                if not consistent:
                    g.cand_t0 = now
                g.cand_q, g.cand_p, g.cand_t = q, p, now
                if now - g.cand_t0 < MOCAP_REANCHOR_S:
                    return self._reject(g, name, "jump", why)
                if name in _SEG_OF_BONE and pn >= MOCAP_SEG_LEN_PRESENT_M:
                    g.seg_ref = pn
                g.hold_until = now + MOCAP_RECOVER_S
                self._note(name, "reanchor", f"跳变后新值稳定 {MOCAP_REANCHOR_S:.1f} s（{why}），改认为新基准")
                return self._accept(g, name, q, p, now)
            if now - g.t > MOCAP_BONE_TIMEOUT_S:
                g.hold_until = now + MOCAP_RECOVER_S
                self._note(name, "back", f"中断 {now - g.t:.2f} s 后恢复")
            return self._accept(g, name, q, p, now)

    def bad_reason(self, name, now):
        """这根骨骼此刻不能用的原因；能用或从没收到过返回 None。"""
        with self._lock:
            g = self._bones[name]
            if g.t_rx is None:
                return None
            if g.t is None:
                return f"一直不合格（{_MOCAP_KIND.get(g.last_kind, g.last_kind)}）"
            age = now - g.t
            if age > MOCAP_BONE_TIMEOUT_S:
                if now - g.t_rx <= MOCAP_BONE_TIMEOUT_S:
                    return f"连续 {age:.2f} s 不合格（{_MOCAP_KIND.get(g.last_kind, g.last_kind)}）"
                return f"掉线 {age:.2f} s"
            if now < g.hold_until:
                return "刚恢复，观察中"
            return None

    def drain(self, now):
        """取出该打的日志：每 (骨骼, 类型) 最多每 MOCAP_WARN_S 一条，返回 [(骨骼, 类型, 次数, 说明)]。"""
        out = []
        with self._lock:
            for (name, kind), e in self._events.items():
                if e[0] and now - e[2] >= MOCAP_WARN_S:
                    out.append((name, kind, e[0], e[1]))
                    e[0] = 0
                    e[2] = now
        return out

    def take_rejects(self, names) -> int:
        """这几根骨骼本统计窗被丢的样本数，取完清零。"""
        with self._lock:
            n = 0
            for name in names:
                g = self._bones[name]
                n += g.rejects
                g.rejects = 0
        return n


MOCAP = MocapMonitor()


class SpeedAlarm:
    """单臂超速在线报警。RUN 时每拍喂一次需求比（_demand_ratio），返回要打的日志。

    需求比 > 1 连续 SPEED_ALARM_PERSIST_S，或单拍 ≥ SPEED_ALARM_HARD，进入报警；
    持续期间每 SPEED_ALARM_REPEAT_S 再报一次峰值；≤ 1 持续 SPEED_ALARM_CLEAR_S 解除。
    """

    def __init__(self, side: str, joint_names):
        self.side = side
        self.names = list(joint_names)
        self.active = False
        self._over_since = None
        self._under_since = None
        self._t_on = 0.0
        self._t_warn = 0.0
        self._peak = (0.0, 0, "速度")
        self.win_over = 0
        self.win_peak = (0.0, 0)

    def _desc(self, s, j, kind):
        return f"{self.names[j]} {s:.2f}×上限（{kind}）"

    def _clear(self, now, why):
        self.active = False
        self._under_since = None
        s, j, kind = self._peak
        dur = now - self._t_on
        self._peak = (0.0, 0, "速度")
        return [("info", f"{self.side} 超速解除（{why}）：持续 {dur:.2f} s，峰值 {self._desc(s, j, kind)}",
                 f"{self.side} OK peak {self.names[j]} {s:.2f}")]

    def update(self, now, rv, ra):
        """返回 [(级别, 日志, 报警话题内容 或 None)]。rv/ra 为 None 表示这拍没有新路点。"""
        if rv is None:
            r = np.zeros(len(self.names))
            kinds = None
        else:
            r = np.maximum(rv, ra)
            kinds = rv >= ra
        j = int(np.argmax(r))
        s = float(r[j])
        out = []
        if s <= 1.0:
            self._over_since = None
            if self.active:
                if self._under_since is None:
                    self._under_since = now
                if now - self._under_since >= SPEED_ALARM_CLEAR_S:
                    out += self._clear(now, "回到上限以内")
            return out

        kind = "速度" if kinds[j] else "加速度"
        self.win_over += 1
        if s > self.win_peak[0]:
            self.win_peak = (s, j)
        self._under_since = None
        if self._over_since is None:
            self._over_since = now
            if not self.active:
                self._peak = (0.0, 0, "速度")
        if s > self._peak[0]:
            self._peak = (s, j, kind)
        if not self.active and (now - self._over_since >= SPEED_ALARM_PERSIST_S or s >= SPEED_ALARM_HARD):
            self.active = True
            self._t_on = self._over_since
            self._t_warn = now
            if kind == "速度":
                need = f"|v| {rv[j] * JOINT_VEL_LIMIT[j]:.1f} > {JOINT_VEL_LIMIT[j]:.1f} rad/s"
            else:
                need = f"|a| {ra[j] ** 2 * JOINT_ACC_LIMIT[j]:.0f} > {JOINT_ACC_LIMIT[j]:.0f} rad/s²"
            out.append((
                "warn",
                f"{self.side} 超速：{self._desc(s, j, kind)}，{need}。命令已按限速拉长，慢于动捕",
                f"{self.side} OVER {self.names[j]} {'vel' if kinds[j] else 'acc'} {s:.2f}",
            ))
        elif self.active and now - self._t_warn >= SPEED_ALARM_REPEAT_S:
            self._t_warn = now
            ps, pj, pk = self._peak
            out.append((
                "warn",
                f"{self.side} 仍超速 {now - self._t_on:.1f} s，峰值 {self._desc(ps, pj, pk)}",
                f"{self.side} OVER {self.names[pj]} {'vel' if pk == '速度' else 'acc'} {ps:.2f}",
            ))
        return out

    def stop(self, now, why):
        """离开 RUN（停止、回停靠、整包超时）时收尾。"""
        self._over_since = None
        return self._clear(now, why) if self.active else []

    def take_window(self):
        n, peak = self.win_over, self.win_peak
        self.win_over = 0
        self.win_peak = (0.0, 0)
        return n, peak


class SlimeVRToJointStateNode(Node):
    def __init__(self):
        super().__init__("slimevr_joint_publisher")
        if not URDF_PATH.is_file():
            raise FileNotFoundError(f"URDF not found: {URDF_PATH}")

        self._drive_real = bool(self.declare_parameter("drive_real", False).value)
        self._seeded = {"Left": False, "Right": False}
        self.right_cmd_pub = None
        self.left_cmd_pub = None
        self._left_state_relay = None
        if self._drive_real:
            # 真机的 /joint_states 由 arm_bridge 发布（实测角）。这里只发命令话题。
            self.publisher_ = None
            self.right_cmd_pub = self.create_publisher(Float64MultiArray, "/arm_target_q", 10)
            self.left_cmd_pub = self.create_publisher(Float64MultiArray, "/left/arm_target_q", 10)
            self._left_state_relay = self.create_publisher(JointState, "/joint_states", 10)
            self.create_subscription(
                JointState, "/joint_states", lambda msg: self._on_measured("Right", msg), 10
            )
            self.create_subscription(
                JointState, "/left/joint_states", lambda msg: self._on_measured("Left", msg), 10
            )
        else:
            self.publisher_ = self.create_publisher(JointState, "joint_states", 10)
        self.raw_joint_pub_ = self.create_publisher(JointState, "slimevr/joint_states_raw", 10)
        # transient_local：上位机、Foxglove 等后启动的订阅者也能拿到当前模式。volatile 订阅者照常能收。
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub_ = self.create_publisher(String, "slimevr/teleop_state", latched)
        self.status_pub_ = self.create_publisher(String, "slimevr/teleop_status", 10)
        self.human_dirs_pub_ = self.create_publisher(String, "slimevr/human_dirs", 10)
        self._human_dirs_t = 0.0
        # 每臂最近一次对齐实测的时刻（time.time()）。上位机发 reseed 后看它确认对齐完成。
        self._seed_t = {"Left": None, "Right": None}
        # 只在状态变化时发：动捕 "<side> STALE <原因>" / "<side> OK"，超速 "<side> OVER ..." / "<side> OK ..."。
        self.mocap_alarm_pub_ = self.create_publisher(String, "slimevr/mocap_alarm", 10)
        self.speed_alarm_pub_ = self.create_publisher(String, "slimevr/speed_alarm", 10)
        self.create_subscription(Bool, "slimevr/teleop_enable", self._on_enable, 10)
        self.create_subscription(String, "slimevr/teleop_cmd", self._on_cmd, 10)
        self.bone_pubs_ = {
            name: self.create_publisher(PoseStamped, f"slimevr/bone/{name}", 10)
            for name in BONE_NAMES
        }
        self.target_pubs_ = {
            side: self.create_publisher(PoseStamped, f"slimevr/ik_target/{side}", 10)
            for side in ("Left", "Right")
        }
        self.tf_broadcaster_ = TransformBroadcaster(self)

        self.arms = {
            "Left": ArmIK("Left", URDF_PATH),
            "Right": ArmIK("Right", URDF_PATH),
        }
        self._lock = threading.Lock()
        # _q 是曲线上正在下发的点，不是逆解原值。RViz 启动时停在 Q_SAFE_RAD。
        # 逆解路点在 _wp_q；JointCurve 把它接成连续曲线，不再另追一个限速目标。
        self._q = {side: arm.q_safe.copy() for side, arm in self.arms.items()}
        self._curve = {side: JointCurve(arm.q_safe) for side, arm in self.arms.items()}
        self._wp_q = {side: arm.q_safe.copy() for side, arm in self.arms.items()}
        self._wp_t = {side: 0.0 for side in self.arms}
        self._q_raw = {side: arm.q_safe.copy() for side, arm in self.arms.items()}
        self._have = {side: True for side in self.arms}
        # 动捕异常：臂（胸 / 大臂 / 小臂）坏了这条臂 STALE；手坏了只冻结腕。
        self._mocap_arm_bad = {side: False for side in self.arms}
        self._mocap_hand_bad = {side: False for side in self.arms}
        self._speed = {side: SpeedAlarm(side, arm.joint_names) for side, arm in self.arms.items()}
        self._mode = "stop"  # stop：原地保持；run：跟随；home：沿曲线回到 Q_SAFE_RAD
        self._last_status = time.monotonic()
        self._tick_ms = []
        self._skips = 0
        self._cmd_count = 0
        self._step = "ok"
        self._stop_threads = threading.Event()
        # 防穿模：touch = 目标被截在碰之前的拍数，hold = 曲线本身会碰、原地停住的拍数。
        self._collider = None
        self._touch = {side: 0 for side in self.arms}
        self._held = {side: 0 for side in self.arms}
        self._in_contact = False
        if bool(self.declare_parameter("collision_check", True).value):
            t0 = time.perf_counter()
            self._collider = BodyCollision(self.arms, URDF_PATH)
            self.get_logger().info(
                f"防穿模：{self._collider.summary()}，建模 {time.perf_counter() - t0:.1f} s"
            )
            qs = {side: arm.q_safe[None] for side, arm in self.arms.items()}
            bad = [s for s in qs if self._collider.arm_violation(s, qs[s]).max() > 0.0]
            if self._collider.pair_violation(qs["Left"], qs["Right"]).max() > 0.0:
                bad.append("Left↔Right")
            if bad:
                self.get_logger().warn(f"停靠姿态 Q_SAFE_RAD 已经碰到防穿模模型：{bad}")
        else:
            self.get_logger().warn("防穿模已关闭（collision_check:=false）")

        for side, arm in self.arms.items():
            k = arm.ik
            self.get_logger().info(
                f"{side}: S={np.round(k.S, 4).tolist()} L1={k.L1:.4f} L2={k.L2:.4f} "
                f"|SW|∈[{k.D_min:.3f}, {k.D_max:.3f}] φ0={np.degrees(k.phi0):.1f}° "
                f"residual S/W/E={k.res_S*1e3:.2f}/{k.res_W*1e3:.2f}/{k.res_E*1e3:.2f} mm "
                f"joints={arm.joint_names}"
            )
            self.get_logger().info(
                f"{side} home deg: "
                + " ".join(f"{float(v):.1f}" for v in np.degrees(arm.q_safe))
            )
        self._ik_thread = threading.Thread(target=self._ik_loop, name="vmc_ik", daemon=True)
        self._cmd_thread = threading.Thread(target=self._cmd_loop, name="vmc_cmd", daemon=True)
        self._ik_thread.start()
        self._cmd_thread.start()
        self.get_logger().info(
            "VMC→analytic IK (SRS + elbow offset)  "
            f"IK {IK_HZ:.0f} Hz  cmd {CMD_HZ:.0f} Hz  cubic Hermite  "
            f"tips={TIP_LINKS['Left']}/{TIP_LINKS['Right']}  "
            "arm angle from human elbow  wrist from hand  "
            "filter=OneEuro  vel/acc on the curve  "
            "teleop STOPPED until start"
        )
        if self._drive_real:
            self.get_logger().info(
                "真机模式：命令发到 /arm_target_q（右）和 /left/arm_target_q（左），"
                "单位弧度，顺序肩 pitch/roll/yaw、肘、腕 yaw/roll/pitch。"
                "对齐到 arm_bridge 的实测关节角之前不下发，避免从停靠姿态猛跳。"
                "不要让真机订阅 /slimevr/joint_states_raw。"
            )
        else:
            self.get_logger().info(
                "RViz 模式：插补后的命令发到 /joint_states。"
                "不要让真机跟 /slimevr/joint_states_raw。"
            )
        self.get_logger().info(
            "启停：终端按 s 开始跟随，空格或 x 原地停止，h 沿曲线回到停靠姿态。"
            "或 ros2 topic pub --once /slimevr/teleop_cmd std_msgs/msg/String \"{data: start}\" "
            "（stop 停止，home 回停靠）。"
            "也可 /slimevr/teleop_enable std_msgs/msg/Bool。"
        )
        self.get_logger().info(
            "动捕异常：OSC 逐骨骼校验，坏样本丢弃保持上一帧，单骨骼掉线则该臂 STALE，"
            "状态变化发 /slimevr/mocap_alarm。超速：RUN 时需求超过速度 / 加速度上限即报警，"
            "发 /slimevr/speed_alarm。"
        )
        st = String()
        st.data = self._mode
        self.state_pub_.publish(st)
        self.create_timer(0.5, self._publish_status)

    def _publish_status(self):
        """/slimevr/teleop_status：每 0.5 s 一条 JSON，给上位机判断互锁和显示状态。"""
        now = time.monotonic()
        with self._lock:
            mode = self._mode
            step = self._step
            seeded = dict(self._seeded)
            seed_t = dict(self._seed_t)
        waiting = self._drive_real and not all(seeded.values())
        mocap = {}
        for side in self.arms:
            if self._mocap_arm_bad[side]:
                mocap[side] = "STALE"
            elif self._mocap_hand_bad[side]:
                mocap[side] = "wrist-hold"
            else:
                mocap[side] = "ok"
        status = {
            "t": time.time(),
            "mode": mode,
            "drive_real": self._drive_real,
            "waiting": waiting,
            "stale": mode == "run" and (now - _bone_rx_t) > WATCHDOG_S,
            "bone_age_s": round(now - _bone_rx_t, 3) if _bone_rx_t else None,
            "seeded": seeded,
            "seed_t": seed_t,
            "mocap": mocap,
            "speed_alarm": {side: bool(alarm.active) for side, alarm in self._speed.items()},
            "step": step,
        }
        msg = String()
        msg.data = json.dumps(status)
        self.status_pub_.publish(msg)

    def _publish_human_dirs(self, now: float):
        """/slimevr/human_dirs：进入逆解前的人体方向，30 Hz。"""
        if now - self._human_dirs_t < 1.0 / 30.0:
            return
        self._human_dirs_t = now
        sides = {}
        for side, arm in self.arms.items():
            if arm.u_raw is None:
                continue
            d = {
                "u": [round(float(v), 4) for v in arm.u_raw],
                "f": [round(float(v), 4) for v in arm.f_raw],
                "elbow_deg": round(float(np.degrees(np.arccos(np.clip(np.dot(arm.u_raw, arm.f_raw), -1.0, 1.0)))), 1),
                "hand_q": None if arm.hand_delta is None else [round(float(v), 5) for v in arm.hand_delta.as_quat()],
                "stale": bool(self._mocap_arm_bad[side]),
            }
            sides[side] = d
        if not sides:
            return
        msg = String()
        msg.data = json.dumps({"t": time.time(), "frame": "chest→base_link", "sides": sides})
        self.human_dirs_pub_.publish(msg)

    def publish_bone_pose(self, bone_name: str, rot_aligned: R, pos_aligned: np.ndarray):
        global _debug_bone_last_t, _debug_publish_frame
        now = time.monotonic()
        if bone_name == "Chest":
            _debug_publish_frame = (now - _debug_bone_last_t) >= (1.0 / DEBUG_BONE_HZ)
            if _debug_publish_frame:
                _debug_bone_last_t = now
        if not _debug_publish_frame:
            return

        stamp = self.get_clock().now().to_msg()
        msg = PoseStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = BASE_LINK
        msg.pose.orientation = rot_to_quat_msg(rot_aligned)
        msg.pose.position.x = float(pos_aligned[0])
        msg.pose.position.y = float(pos_aligned[1])
        msg.pose.position.z = float(pos_aligned[2])
        pub = self.bone_pubs_.get(bone_name)
        if pub is not None:
            pub.publish(msg)

        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = BASE_LINK
        tf.child_frame_id = f"slimevr/{bone_name}"
        tf.transform.translation.x = msg.pose.position.x
        tf.transform.translation.y = msg.pose.position.y
        tf.transform.translation.z = msg.pose.position.z
        tf.transform.rotation = msg.pose.orientation
        self.tf_broadcaster_.sendTransform(tf)

    def _send_point_tf(self, child: str, p: np.ndarray, rot: R, stamp):
        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = BASE_LINK
        tf.child_frame_id = child
        tf.transform.translation.x = float(p[0])
        tf.transform.translation.y = float(p[1])
        tf.transform.translation.z = float(p[2])
        tf.transform.rotation = rot_to_quat_msg(rot)
        self.tf_broadcaster_.sendTransform(tf)

    def _publish_target(self, side: str, pose6: np.ndarray, elbow: np.ndarray):
        T = pose6_to_T(pose6)
        rot = R.from_matrix(T[:3, :3])
        stamp = self.get_clock().now().to_msg()
        msg = PoseStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = BASE_LINK
        msg.pose.position.x = float(T[0, 3])
        msg.pose.position.y = float(T[1, 3])
        msg.pose.position.z = float(T[2, 3])
        msg.pose.orientation = rot_to_quat_msg(rot)
        self.target_pubs_[side].publish(msg)
        # ik_target = 目标腕心；elbow_target = 目标肘点（RViz 里对照机械臂肘看臂角）
        self._send_point_tf(f"slimevr/ik_target_{side}", T[:3, 3], rot, stamp)
        self._send_point_tf(f"slimevr/elbow_target_{side}", elbow, R.identity(), stamp)

    def _chain_to_sdk(self, side: str, q: np.ndarray) -> np.ndarray:
        perm = self.arms[side].sdk_perm
        q = np.asarray(q, dtype=float)
        return np.array([q[i] for i in perm], dtype=float)

    def _q_from_names(self, side: str, msg: JointState):
        by_name = {_norm_joint(n): float(p) for n, p in zip(msg.name, msg.position)}
        q = np.zeros(7)
        for i, name in enumerate(self.arms[side].joint_names):
            key = _norm_joint(name)
            if key not in by_name:
                return None
            q[i] = by_name[key]
        return q

    def _on_measured(self, side: str, msg: JointState):
        """用 arm_bridge 的实测角做一次对齐，之后不再用反馈覆盖命令。"""
        if side == "Left" and self._left_state_relay is not None:
            # robot_state_publisher 只听 /joint_states。把左臂实测并进去，RViz 双臂才都动。
            self._left_state_relay.publish(msg)
        if self._seeded[side]:
            return
        q = self._q_from_names(side, msg)
        if q is None:
            return
        with self._lock:
            if self._seeded[side]:
                return
            now = time.monotonic()
            self._curve[side].reset(q, now)
            self._q[side] = q.copy()
            self._wp_q[side] = q.copy()
            self._wp_t[side] = 0.0
            self._q_raw[side] = q.copy()
            self._seeded[side] = True
            self._seed_t[side] = time.time()
        arm = self.arms[side]
        arm.q = q.copy()
        arm.joint_filter.reset()
        deg = np.degrees(self._chain_to_sdk(side, q))
        self.get_logger().info(
            f"{side} 已对齐真机关节角（度）: " + " ".join(f"{v:.1f}" for v in deg)
        )
        if all(self._seeded.values()):
            self.get_logger().info("双臂都已对齐当前姿态。按 s 或发 start 后才开始跟随。")

    def request_mode(self, mode: str):
        if mode not in ("stop", "run", "home"):
            return
        if self._drive_real and mode in ("run", "home") and not all(self._seeded.values()):
            missing = [s for s, ok in self._seeded.items() if not ok]
            self.get_logger().warn(
                f"还没有 {'/'.join(missing)} 的关节反馈，拒绝{mode}。"
                "先确认 arm_bridge 已连上真机。"
            )
            return
        now = time.monotonic()
        with self._lock:
            if mode == self._mode and mode != "home":
                return
            self._mode = mode
            # 停止和回停靠都从当前曲线位置、零速度重新接。位置不跳。
            if mode in ("stop", "home"):
                for side, curve in self._curve.items():
                    q, _ = curve.sample(now)
                    curve.reset(q, now)
            if mode == "run":
                for side in self._wp_t:
                    self._wp_t[side] = 0.0
        label = {"stop": "STOP 原地保持", "run": "RUN 跟随动捕", "home": "HOME 沿曲线回到停靠姿态"}[mode]
        self.get_logger().info(label)
        st = String()
        st.data = mode
        self.state_pub_.publish(st)

    def _on_enable(self, msg: Bool):
        self.request_mode("run" if msg.data else "stop")

    def _on_cmd(self, msg: String):
        cmd = msg.data.strip().lower()
        if cmd in ("start", "run", "s", "1"):
            self.request_mode("run")
        elif cmd in ("stop", "hold", "x", "0"):
            self.request_mode("stop")
        elif cmd in ("home", "h"):
            self.request_mode("home")
        elif cmd == "reseed":
            self.reseed()

    def reseed(self):
        """断电 / 失联恢复后重新对齐：先停，清掉对齐标记，下一帧实测到来时按实测重接曲线。

        清掉标记期间 _cmd_once 不下发，arm_bridge 保持上一条目标。只在真机模式有意义。
        """
        if not self._drive_real:
            self.get_logger().warn("reseed 只在真机模式（drive_real）有效，忽略")
            return
        self.request_mode("stop")
        with self._lock:
            for side in self._seeded:
                self._seeded[side] = False
        self.get_logger().warn("reseed：已停止，等待两臂实测角重新对齐")

    def _clip_margin(self, side: str, q: np.ndarray) -> np.ndarray:
        arm = self.arms[side]
        lo = arm.ik.lower + JOINT_POS_MARGIN
        hi = arm.ik.upper - JOINT_POS_MARGIN
        return np.clip(np.asarray(q, dtype=float), lo, hi)

    def shutdown_threads(self):
        self._stop_threads.set()
        self._ik_thread.join(timeout=1.0)
        self._cmd_thread.join(timeout=1.0)

    def _waypoint_velocity(self, side: str, q: np.ndarray, now: float, raw: bool = False) -> np.ndarray:
        """路点速度用相邻逆解的差分，并夹在关节速度上限里。间隔过大就当这一拍从静止接。
        raw=True 时不夹，给超速报警看原值。"""
        with self._lock:
            dt = now - self._wp_t[side]
            prev = self._wp_q[side].copy()
            self._wp_q[side] = np.asarray(q, dtype=float).copy()
            self._wp_t[side] = now
        if not (1e-3 < dt < 0.2):
            return np.zeros(7)
        v = (q - prev) / dt
        return v if raw else np.clip(v, -JOINT_VEL_LIMIT, JOINT_VEL_LIMIT)

    def _hold_now(self):
        with self._lock:
            now = time.monotonic()
            for curve in self._curve.values():
                q, _ = curve.sample(now)
                curve.reset(q, now)

    def _home_settled(self) -> bool:
        with self._lock:
            for side, curve in self._curve.items():
                if float(np.max(np.abs(curve.q - self.arms[side].q_safe))) >= 0.02:
                    return False
                if float(np.max(np.abs(curve.v))) >= 0.05:
                    return False
        return True

    def _retarget(self, specs: dict, mode: str, raw_v: dict | None = None) -> dict:
        """把两臂的下一段曲线接上。raw_v 给出未夹的路点速度时，返回这些臂的
        _demand_ratio（从同一个 t_plan 状态算），供超速报警用；没提交就返回空。

        新一段从 t_plan（此刻）曲线上的点和速度出发，也按 t_plan 计时。规划放在锁外，
        这期间下发线程照常沿旧曲线走；提交后下发线程直接取新曲线上 now − t_plan 处的点。
        两段在 t_plan 处位置、速度相同，切换时只差加速度不同带来的二阶小量，规划和逆解的
        耗时不会从曲线上扣掉。
        防穿模：目标沿关节空间直线截到将要碰上之前，截过的目标末速度为 0；
        接好的曲线在 horizon 内仍会碰的那条臂（两臂互碰则两条）停在旧曲线此刻的位置。
        horizon 要盖住旧曲线从它的 t_plan 一直走到这次提交（一拍加一次规划）。
        提交前再看一次模式，避免这一段算完时用户已经按了停止。
        """
        t_min = 1.0 / IK_HZ
        horizon = 3.0 / IK_HZ
        snapped = {}
        with self._lock:
            t_plan = time.monotonic()
            for side, (q_tgt, v_tgt) in specs.items():
                q0, v0 = self._curve[side].sample(t_plan)
                snapped[side] = (q0, v0, np.asarray(q_tgt, dtype=float), np.asarray(v_tgt, dtype=float))
        touched = set()
        held = set()
        plans = {}
        demand = {}
        for side, (q0, v0, q_tgt, v_tgt) in snapped.items():
            plans[side] = _plan_segment(q0, v0, q_tgt, v_tgt, t_min)
            if raw_v and side in raw_v:
                demand[side] = _demand_ratio(q0, v0, q_tgt, raw_v[side], t_min)
        col = self._collider
        q0s = {side: s[0] for side, s in snapped.items()}
        q1s = {side: s[2] for side, s in snapped.items()}
        # 上一拍还贴着就直接走完整检查，快速判定多半也过不了。
        if col is not None and (self._in_contact or not col.clear(q0s, q1s, plans, horizon)):
            chunk = 4 if self._in_contact else 64
            for side, (q_lim, hit, short) in col.limit(q0s, q1s, chunk).items():
                if short:
                    q0, v0, _, _ = snapped[side]
                    plans[side] = _plan_segment(q0, v0, q_lim, np.zeros(7), t_min)
                if hit:
                    touched.add(side)
            ok = col.segment_ok(plans, horizon)
            if not all(ok.values()):
                # 末速度不为 0 时曲线会偏离查过的直线。改成末速度 0 再查一次，还不行才停住。
                for side, good in ok.items():
                    q0, v0, q1, _, _ = plans[side]
                    if not good:
                        plans[side] = _plan_segment(q0, v0, q1, np.zeros(7), t_min)
                ok = col.segment_ok(plans, horizon)
            held = {side for side, good in ok.items() if not good}
        with self._lock:
            if self._mode != mode:
                return {}
            now = time.monotonic()
            self._step = "hold" if held else ("touch" if touched else "ok")
            self._in_contact = bool(held or touched)
            for side in touched:
                self._touch[side] += 1
            for side, (q0, v0, q1, v1, T) in plans.items():
                curve = self._curve[side]
                if side in held:
                    self._held[side] += 1
                    q_now, _ = curve.sample(now)
                    curve.reset(q_now, now)
                else:
                    curve.commit(q0, v0, q1, v1, T, t_plan)
        return demand

    def _publish_raw(self):
        names = []
        raw_positions = []
        with self._lock:
            for side in ("Left", "Right"):
                if not self._have[side]:
                    continue
                names.extend(self.arms[side].joint_names)
                raw_positions.extend(self._q_raw[side].tolist())
        if not names:
            return
        raw = JointState()
        raw.header.stamp = self.get_clock().now().to_msg()
        raw.name = names
        raw.position = raw_positions
        self.raw_joint_pub_.publish(raw)

    def _publish_cmd(self, q_cmd: dict, v_cmd: dict):
        if self._drive_real:
            if not all(self._seeded.values()):
                return
            pubs = {"Right": self.right_cmd_pub, "Left": self.left_cmd_pub}
            for side, pub in pubs.items():
                cmd = Float64MultiArray()
                cmd.data = [float(v) for v in self._chain_to_sdk(side, q_cmd[side])]
                pub.publish(cmd)
            return
        names = []
        positions = []
        velocities = []
        for side in ("Left", "Right"):
            if not self._have[side]:
                continue
            names.extend(self.arms[side].joint_names)
            positions.extend(q_cmd[side].tolist())
            velocities.extend(v_cmd[side].tolist())
        if not names:
            return
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = names
        msg.position = positions
        msg.velocity = velocities
        self.publisher_.publish(msg)

    def _ik_loop(self):
        period = 1.0 / IK_HZ
        next_t = time.perf_counter()
        while not self._stop_threads.is_set():
            t0 = time.perf_counter()
            try:
                self._ik_once()
            except Exception as exc:
                self.get_logger().error(f"逆解周期失败: {exc}")
            self._tick_ms.append((time.perf_counter() - t0) * 1e3)
            next_t += period
            delay = next_t - time.perf_counter()
            if delay > 0.0:
                self._stop_threads.wait(delay)
            else:
                self._skips += 1
                next_t = time.perf_counter()

    def _cmd_loop(self):
        period = 1.0 / CMD_HZ
        next_t = time.perf_counter()
        while not self._stop_threads.is_set():
            try:
                self._cmd_once()
            except Exception as exc:
                self.get_logger().error(f"下发周期失败: {exc}")
            next_t += period
            delay = next_t - time.perf_counter()
            if delay > 0.0:
                self._stop_threads.wait(delay)
            else:
                next_t = time.perf_counter()

    def _cmd_once(self):
        now = time.monotonic()
        with self._lock:
            if self._drive_real and not all(self._seeded.values()):
                return
            q_cmd = {}
            v_cmd = {}
            for side, curve in self._curve.items():
                q, v = curve.sample(now)
                q = self._clip_margin(side, q)
                curve.q = q
                self._q[side] = q
                q_cmd[side] = q
                v_cmd[side] = v
        self._publish_cmd(q_cmd, v_cmd)
        self._cmd_count += 1

    def _alarm(self, pub, level: str, text: str, data: str | None):
        # rclpy 不允许同一行代码先后用不同级别打日志，warn / info 必须分两行。
        if level == "warn":
            self.get_logger().warn(text)
        else:
            self.get_logger().info(text)
        if data is not None:
            msg = String()
            msg.data = data
            pub.publish(msg)

    def _mocap_check(self, now: float):
        """逐臂判定动捕能不能用，状态变化时报警。返回 (臂坏了的 side 集合, 手坏了的 side 集合)。"""
        for name, kind, count, detail in MOCAP.drain(now):
            if kind == "back":
                self.get_logger().info(f"动捕 {name} {detail}")
            elif kind == "reanchor":
                self.get_logger().warn(f"动捕 {name} {detail}")
            else:
                self.get_logger().warn(
                    f"动捕异常 {name} {_MOCAP_KIND.get(kind, kind)} ×{count}：{detail}。已丢弃，保持上一帧"
                )
        chest = MOCAP.bad_reason("Chest", now)
        arm_bad = set()
        hand_bad = set()
        for side in self.arms:
            why = [f"Chest {chest}"] if chest else []
            for name in (f"{side}UpperArm", f"{side}LowerArm"):
                r = MOCAP.bad_reason(name, now)
                if r:
                    why.append(f"{name} {r}")
            hand = MOCAP.bad_reason(f"{side}Hand", now)
            if why:
                arm_bad.add(side)
            if hand:
                hand_bad.add(side)
            if bool(why) != self._mocap_arm_bad[side]:
                self._mocap_arm_bad[side] = bool(why)
                if why:
                    self._alarm(self.mocap_alarm_pub_, "warn",
                                f"{side} 动捕异常，这条臂 STALE 原地保持：{'；'.join(why)}",
                                f"{side} STALE {'; '.join(why)}")
                else:
                    self._alarm(self.mocap_alarm_pub_, "info", f"{side} 动捕恢复，继续跟随", f"{side} OK")
            if bool(hand) != self._mocap_hand_bad[side]:
                self._mocap_hand_bad[side] = bool(hand)
                if hand:
                    self._alarm(self.mocap_alarm_pub_, "warn",
                                f"{side}Hand 动捕异常，腕三轴保持：{hand}",
                                f"{side}Hand STALE {hand}")
                else:
                    self._alarm(self.mocap_alarm_pub_, "info", f"{side}Hand 动捕恢复", f"{side}Hand OK")
        return arm_bad, hand_bad

    def _ik_once(self):
        _ingest_raw_bones()
        now = time.monotonic()
        arm_bad, hand_bad = self._mocap_check(now)
        with _bone_lock:
            chest_ready = "Chest" in bone_poses
            if chest_ready:
                chest_rot = bone_poses["Chest"]
                hands = {}
                for side in ("Left", "Right"):
                    if side in arm_bad:
                        continue
                    upper_name = f"{side}UpperArm"
                    lower_name = f"{side}LowerArm"
                    if upper_name in bone_poses and lower_name in bone_poses:
                        hands[side] = (
                            bone_poses[upper_name],
                            bone_poses[lower_name],
                            None if side in hand_bad else bone_poses.get(f"{side}Hand"),
                        )
            else:
                chest_rot = None
                hands = {}

        solved = {}
        for side, (upper_rot, lower_rot, hand_rot) in hands.items():
            q_pub, q_raw, pose6, elbow = self.arms[side].step(
                chest_rot, upper_rot, lower_rot, now, hand_rot
            )
            self._publish_target(side, pose6, elbow)
            solved[side] = (self._clip_margin(side, q_pub), q_raw)
        self._publish_human_dirs(now)
        if solved:
            with self._lock:
                for side, (_, q_raw) in solved.items():
                    self._q_raw[side] = q_raw
                    self._have[side] = True
            self._publish_raw()

        with self._lock:
            mode = self._mode
        waiting = self._drive_real and not all(self._seeded.values())
        stale = mode == "run" and (now - _bone_rx_t) > WATCHDOG_S
        if waiting:
            self._step = "wait"
        elif mode == "home":
            if self._home_settled():
                self.request_mode("stop")
                mode = "stop"
                self._step = "ok"
            else:
                specs = {
                    side: (self._clip_margin(side, arm.q_safe), np.zeros(7))
                    for side, arm in self.arms.items()
                }
                self._retarget(specs, "home")
        elif mode == "run" and not stale:
            specs = {}
            raw_v = {}
            for side in self.arms:
                if side in solved:
                    q = solved[side][0]
                    raw_v[side] = self._waypoint_velocity(side, q, now, raw=True)
                    specs[side] = (q, np.clip(raw_v[side], -JOINT_VEL_LIMIT, JOINT_VEL_LIMIT))
                else:
                    specs[side] = (self._wp_q[side].copy(), np.zeros(7))
            demand = self._retarget(specs, "run", raw_v)
            for side, alarm in self._speed.items():
                rv, ra = demand.get(side, (None, None))
                for level, text, data in alarm.update(now, rv, ra):
                    self._alarm(self.speed_alarm_pub_, level, text, data)
        else:
            self._hold_now()
            self._step = "stale" if stale else "ok"

        if mode != "run" or stale or waiting:
            why = "整包超时" if stale else ("等待对齐" if waiting else f"切到 {mode.upper()}")
            for alarm in self._speed.values():
                for level, text, data in alarm.stop(now, why):
                    self._alarm(self.speed_alarm_pub_, level, text, data)

        self._log_status(now, waiting, stale, mode)

    def _log_status(self, now: float, waiting: bool, stale: bool, mode: str):
        if now - self._last_status < 2.0:
            return
        window = now - self._last_status
        self._last_status = now
        if waiting:
            shown = "wait"
        elif stale:
            shown = "stale"
        else:
            shown = mode
        bits = [shown.upper()]
        chest_rej = MOCAP.take_rejects(("Chest",))
        for side, arm in self.arms.items():
            total = arm.ok + arm.miss
            rate = (100.0 * arm.ok / total) if total else 0.0
            rej = chest_rej + MOCAP.take_rejects((f"{side}UpperArm", f"{side}LowerArm", f"{side}Hand"))
            mocap = "STALE" if self._mocap_arm_bad[side] else ("wrist-hold" if self._mocap_hand_bad[side] else "ok")
            n_over, (peak, pj) = self._speed[side].take_window()
            over = f"over {n_over}" + (f" x{peak:.2f} J{pj + 1}" if n_over else "")
            if self._speed[side].active:
                over += " ALARM"
            bits.append(
                f"{side} IK {rate:.0f}% ψ {np.degrees(arm.psi):.0f}° "
                f"q4 {np.degrees(arm.q[3]):.0f}° err {arm.err*1e3:.0f} mm "
                f"spread {arm.spread} side {arm.side_push} branch {arm.branch} "
                f"touch {self._touch[side]} hold {self._held[side]} "
                f"mocap {mocap} rej {rej} {over}"
            )
            arm.ok = arm.miss = arm.spread = arm.side_push = arm.branch = 0
            self._touch[side] = self._held[side] = 0
        if self._tick_ms:
            ms = np.asarray(self._tick_ms, dtype=float)
            p95 = float(np.percentile(ms, 95))
            cmd_hz = self._cmd_count / window if window > 0.0 else 0.0
            bits.append(
                f"ik {ms.mean():.1f}/{p95:.1f}/{ms.max():.1f} ms  skip {self._skips}  "
                f"cmd {cmd_hz:.0f} Hz"
            )
            self._tick_ms.clear()
            self._skips = 0
            self._cmd_count = 0
        self.get_logger().info("  ".join(bits))


def _ingest_raw_bones():
    with _bone_lock:
        items = list(bone_raw_osc.items())
    for bone_name, raw in items:
        x, y, z, qx, qy, qz, qw = raw
        r_raw = R.from_quat([qx, qy, qz, qw])
        rot_aligned = R_ALIGN * r_raw
        pos_aligned = R_ALIGN.apply(np.array([x, y, z], dtype=float))
        with _bone_lock:
            bone_poses[bone_name] = rot_aligned
            bone_positions[bone_name] = pos_aligned
        if ros_node is not None:
            ros_node.publish_bone_pose(bone_name, rot_aligned, pos_aligned)


def bone_handler(_address, *args):
    global _bone_rx_t
    if not args:
        return
    bone_name = args[0]
    if bone_name not in BONE_NAMES:
        return
    now = time.monotonic()
    _bone_rx_t = now
    sample = MOCAP.ingest(bone_name, args[1:], now)
    if sample is None:
        return
    with _bone_lock:
        bone_raw_osc[bone_name] = sample


def start_osc_server():
    disp = dispatcher.Dispatcher()
    disp.map("/VMC/Ext/Bone/Pos", bone_handler)
    server = osc_server.BlockingOSCUDPServer(("127.0.0.1", 39539), disp)
    server.serve_forever()


_key_stop = threading.Event()
_term_old = None
_term_fd = None


def _restore_terminal():
    if _term_old is not None and _term_fd is not None:
        termios.tcsetattr(_term_fd, termios.TCSADRAIN, _term_old)


def _key_loop():
    """终端单键：s 跟随，空格 / x 停止，h 回停靠姿态。不是 tty 时只用 ROS 话题。"""
    global _term_old, _term_fd
    if not sys.stdin.isatty():
        return
    fd = sys.stdin.fileno()
    _term_fd = fd
    _term_old = termios.tcgetattr(fd)
    tty.setcbreak(fd)
    atexit.register(_restore_terminal)
    try:
        while not _key_stop.is_set():
            ready, _, _ = select.select([fd], [], [], 0.2)
            if not ready or ros_node is None:
                continue
            ch = sys.stdin.read(1).lower()
            if ch == "s":
                ros_node.request_mode("run")
            elif ch in ("x", " "):
                ros_node.request_mode("stop")
            elif ch == "h":
                ros_node.request_mode("home")
    finally:
        _restore_terminal()


def main():
    global ros_node
    rclpy.init()
    ros_node = SlimeVRToJointStateNode()
    threading.Thread(target=start_osc_server, daemon=True).start()
    threading.Thread(target=_key_loop, daemon=True).start()
    try:
        rclpy.spin(ros_node)
    except KeyboardInterrupt:
        pass
    finally:
        _key_stop.set()
        _restore_terminal()
        ros_node.shutdown_threads()
        ros_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
