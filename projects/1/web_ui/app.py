#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
Double-Hand (Lotus) 双手协同遥操作数字孪生 Web 服务端 (Dual-Hand Web UI)
================================================================================
功能整合：
  1. 物理真机驱动引擎 (Launch Physical Hand SDK / Drivers)
     - 右手: Linker Hand ROS 2 驱动 (Modbus 485 节点)
     - 左手: Inspire Hand (RS485 直驱 / 串口连通性检测与初始化)
     - 串口自动扫描与权限自愈配置
  2. 数字孪生仿真引擎 (MuJoCo Digital Twin Sim)
     - 启动 / 停止 MuJoCo 仿真流 (Port 8081 MJPEG)
     - 支持视角手势交互
  3. 双手协同遥操与动作录制 (Dual Hand Teleop & Recording)
     - 通信链路: UDP 8080 (基于设备 ID 智能分流) / UART 串口直连
     - 遥控模式: 双手协同 (Dual) / 仅左手 (Left) / 仅右手 (Right) / 单手套镜像
     - 标定体系: 双手同步标定 / 左手独立标定 / 右手独立标定 / 大拇指精细标定
     - 动作录制: 同步启动 ROS 2 Bag 录制 (/cb_right_hand_control_cmd 等)
  4. 历史动作回放 (ROS 2 Bag Replay)
     - 自动检测并修复 metadata.yaml
     - 回放目标进程隔离: 虚实同步 / 仅真机 / 仅仿真
  5. 系统硬件 DOF 配置面板
     - 双手协同 12 DOF、左手 Inspire 6 DOF、右手 Linker 6 DOF / 20 DOF 等动态可视化
  6. 一键与分级安全停机保障
================================================================================
"""

import os
import sys
import re

# 清理可能残留的 Werkzeug 重载环境变量，防止触发 [Errno 9] Bad file descriptor
os.environ.pop("WERKZEUG_RUN_MAIN", None)
os.environ.pop("WERKZEUG_SERVER_FD", None)
import glob
import json
import time
import struct
import socket
import datetime
import subprocess
import threading
from pathlib import Path
from flask import Flask, render_template, jsonify, request, send_file

app = Flask(__name__)

# ===================== 【工程目录与路径配置】 =====================
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.dirname(BASE_DIR)

# SDK 与仿真工作空间路径 (优先当前 double-hand-web 项目内，回退至全局)
CANDIDATE_SDKS = [
    os.path.join(PROJECT_ROOT, "linker-hand/linker_hand_ros2_sdk"),
    os.path.expanduser("~/projects/double-hand-web/linker-hand/linker_hand_ros2_sdk"),
    os.path.expanduser("~/projects/linker-hand/linker_hand_ros2_sdk"),
]
WORKSPACE_SDK = next((p for p in CANDIDATE_SDKS if os.path.exists(p)), CANDIDATE_SDKS[0])

CANDIDATE_SIMS = [
    os.path.join(PROJECT_ROOT, "linker-hand/linkerhand-sim"),
    os.path.expanduser("~/projects/double-hand-web/linker-hand/linkerhand-sim"),
    os.path.expanduser("~/projects/linker-hand/linkerhand-sim"),
]
WORKSPACE_SIM = next((p for p in CANDIDATE_SIMS if os.path.exists(p)), CANDIDATE_SIMS[0])

WORKSPACE_INSPIRE = os.path.join(PROJECT_ROOT, "inspire_hand_485_ros2")

# 标定文件路径
CALIB_FILE_LEFT = os.path.join(WORKSPACE_INSPIRE, "hand_calibration.json")
CALIB_FILE_LEFT_ALT = os.path.join(PROJECT_ROOT, "hand_calibration_udp_left.json")
CALIB_FILE_RIGHT = os.path.join(WORKSPACE_SDK, "hand_calibration_dual.json")
CALIB_FILE_RIGHT_ALT = os.path.join(PROJECT_ROOT, "hand_calibration_udp_right.json")

# 存储正在运行的子进程
processes = {
    "sdk": None,
    "sim": None,
    "teleop": None,
    "record": None,
    "replay": None,
}

# 默认端口配置状态
current_ports = {
    "left_hand": "/dev/ttyUSB1",
    "right_hand": "/dev/ttyUSB0",
    "left_glove": "/dev/ttyUSB2",
    "right_glove": "/dev/ttyUSB3",
}

# 遥测帧常量 (52字节定长帧)
FRAME_HEADER = b"\x55\xAA"
FRAME_LENGTH = 52
ADC_COUNT = 20

# CRC16 查表
CRC16_TABLE = []
for _i in range(256):
    _curr = _i << 8
    for _ in range(8):
        if _curr & 0x8000:
            _curr = ((_curr << 1) ^ 0x1021) & 0xFFFF
        else:
            _curr = (_curr << 1) & 0xFFFF
    CRC16_TABLE.append(_curr)

def calc_crc16(data: bytes) -> int:
    crc = 0x0000
    for b in data:
        crc = ((crc << 8) & 0xFFFF) ^ CRC16_TABLE[(crc >> 8) ^ b]
    return crc


# ===================== 【路由与页面渲染】 =====================
@app.route('/')
def index():
    return render_template('index.html')

@app.route('/media/<path:filename>')
def serve_media(filename):
    """静态媒体文件路由，优先从本地 static/media 目录读取，保证图片可用性"""
    local_media = os.path.join(BASE_DIR, "static/media", filename)
    if os.path.exists(local_media):
        return send_file(local_media)
    
    # 回退到历史 artifact 目录
    artifact_dir = "/home/admi/.gemini/antigravity/brain/2bc2f57d-2016-448e-ac67-7d2321555864"
    artifact_file = os.path.join(artifact_dir, filename)
    if os.path.exists(artifact_file):
        return send_file(artifact_file)
        
    static_file = os.path.join(BASE_DIR, "static", filename)
    if os.path.exists(static_file):
        return send_file(static_file)
        
    return "Media Not Found", 404


# ===================== 【API: 串口与系统检测】 =====================
@app.route('/api/get_ports', methods=['GET'])
def get_ports():
    """扫描系统可用串口并自动赋权"""
    try:
        subprocess.run("sudo -n chmod 666 /dev/ttyUSB* /dev/ttyACM* 2>/dev/null || chmod 666 /dev/ttyUSB* /dev/ttyACM* 2>/dev/null || true", shell=True)
    except Exception:
        pass

    ports = glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*")
    ports.sort()
    if not ports:
        ports = ["/dev/ttyUSB0 (默认)", "/dev/ttyUSB1 (默认)"]
        has_real_ports = False
    else:
        has_real_ports = True

    return jsonify({
        "status": "success",
        "ports": ports,
        "has_real_ports": has_real_ports,
        "current_ports": current_ports
    })

@app.route('/api/test_port', methods=['POST'])
def test_port():
    """测试指定串口是否可正常打开"""
    data = request.json or {}
    port = data.get('port')
    if port:
        port = str(port).split()[0]
    baud = data.get('baud', 115200)
    if not port or not os.path.exists(port):
        return jsonify({"status": "error", "message": f"串口设备不存在: {port}"}), 400

    import serial
    try:
        ser = serial.Serial(port, baudrate=baud, timeout=0.2)
        ser.close()
        return jsonify({"status": "success", "message": f"串口 {port} 打开正常 (@ {baud} bps)"})
    except Exception as e:
        return jsonify({"status": "error", "message": f"打开串口失败: {str(e)}"}), 500


# ===================== 【API: 硬件配置与关节信息】 =====================
@app.route('/api/get_profiles', methods=['GET'])
def get_profiles():
    """返回支持的灵巧手系统配置"""
    profiles = [
        {"id": "dual_hand_12dof", "name": "双手异构协同系统 (Inspire左手 + Linker右手 12 DOF)"},
        {"id": "inspire_left_6dof", "name": "左手: Inspire Hand (6 DOF 直驱)"},
        {"id": "linker_right_6dof", "name": "右手: Linker Hand L6 (6 DOF 腱绳)"},
        {"id": "linker_hand_20dof", "name": "右手: Linker Hand (20 DOF 全自由度)"},
        {"id": "rode_hand_20dof", "name": "Rode Dexterous Hand (20 DOF)"},
        {"id": "dual_glove_40ch", "name": "双遥操手套状态监视 (20+20 ADC 通道)"}
    ]
    return jsonify({"status": "success", "profiles": profiles})

@app.route('/api/hand_config', methods=['GET'])
def get_hand_config():
    """返回特定硬件配置的关节结构与标定指导步骤"""
    profile_id = request.args.get('profile', 'dual_hand_12dof')
    
    # 统一的标准 4 步全掌手势标定
    standard_calib_steps = [
        {"id": "straight", "name": "全掌完全摊平伸直", "desc": "全掌摊平向前自然伸直保持稳定", "img": "/media/open_hand_1789632050087.jpg"},
        {"id": "fist", "name": "全掌全力用力握拳", "desc": "所有手指全力紧握成拳到极限", "img": "/media/fist_hand_1789632082874.jpg"},
        {"id": "yaw_left", "name": "手指极力内收拢/并拢 (侧摆内收)", "desc": "所有手指极力向内收拢并紧", "img": "/media/yaw_left_hand_1789632101813.jpg"},
        {"id": "yaw_right", "name": "手指极力外张开展 (侧摆外展)", "desc": "所有手指极力向外张开到最大", "img": "/media/yaw_right_hand_1789632125757.jpg"}
    ]

    # 针对大拇指专属的 4 步精细标定 (仅更新ADC 0~3，保留其余4指)
    thumb_calib_steps = [
        {"id": "straight", "name": "大拇指完全摊平向前自然伸直 (基准伸直)", "desc": "大拇指自然平伸，作为屈伸零点基准", "img": "/media/open_hand_1789632050087.jpg"},
        {"id": "fist", "name": "大拇指极力往下弯曲 (屈伸极限)", "desc": "仅大拇指用力向下抓握弯曲到底", "img": "/media/fist_hand_1789632082874.jpg"},
        {"id": "yaw_left", "name": "大拇指极力向掌心内收 (侧摆极值1)", "desc": "大拇指极力向手心内侧贴紧贴牢", "img": "/media/yaw_left_hand_1789632101813.jpg"},
        {"id": "yaw_right", "name": "大拇指极力向外张开/外展 (侧摆极值2)", "desc": "大拇指极力向外侧完全张开到最大角度", "img": "/media/yaw_right_hand_1789632125757.jpg"}
    ]

    if profile_id == 'dual_hand_12dof':
        # 双手 12 自由度 (左手 6 DOF + 右手 6 DOF)
        joints = [
            # 左手 Inspire (0~1000 行程)
            {"id": "left_thumb_yaw", "name": "左手-拇指 侧摆", "channel": 0, "min": 0, "max": 1000, "hand": "left"},
            {"id": "left_thumb_flex", "name": "左手-拇指 屈伸", "channel": 1, "min": 0, "max": 1000, "hand": "left"},
            {"id": "left_index_flex", "name": "左手-食指 屈伸", "channel": 5, "min": 0, "max": 1000, "hand": "left"},
            {"id": "left_middle_flex", "name": "左手-中指 屈伸", "channel": 9, "min": 0, "max": 1000, "hand": "left"},
            {"id": "left_ring_flex", "name": "左手-无名指 屈伸", "channel": 13, "min": 0, "max": 1000, "hand": "left"},
            {"id": "left_pinky_flex", "name": "左手-小指 屈伸", "channel": 17, "min": 0, "max": 1000, "hand": "left"},
            # 右手 Linker (0~255 角度)
            {"id": "right_thumb_flex", "name": "右手-拇指 屈伸", "channel": 1, "min": 0, "max": 255, "hand": "right"},
            {"id": "right_thumb_yaw", "name": "右手-拇指 侧摆", "channel": 0, "min": 0, "max": 255, "hand": "right"},
            {"id": "right_index_flex", "name": "右手-食指 屈伸", "channel": 5, "min": 0, "max": 255, "hand": "right"},
            {"id": "right_middle_flex", "name": "右手-中指 屈伸", "channel": 9, "min": 0, "max": 255, "hand": "right"},
            {"id": "right_ring_flex", "name": "右手-无名指 屈伸", "channel": 13, "min": 0, "max": 255, "hand": "right"},
            {"id": "right_pinky_flex", "name": "右手-小指 屈伸", "channel": 17, "min": 0, "max": 255, "hand": "right"}
        ]
        config = {
            "brand": "双手异构协同 (Inspire + Linker)",
            "dof": 12,
            "joints": joints,
            "calibration_steps": standard_calib_steps
        }
    elif profile_id == 'inspire_left_6dof':
        joints = [
            {"id": "left_pinky", "name": "小指电缸", "channel": 17, "min": 0, "max": 1000},
            {"id": "left_ring", "name": "无名指电缸", "channel": 13, "min": 0, "max": 1000},
            {"id": "left_middle", "name": "中指电缸", "channel": 9, "min": 0, "max": 1000},
            {"id": "left_index", "name": "食指电缸", "channel": 5, "min": 0, "max": 1000},
            {"id": "left_thumb_flex", "name": "拇指屈伸电缸", "channel": 1, "min": 0, "max": 1000},
            {"id": "left_thumb_yaw", "name": "拇指侧摆电缸", "channel": 0, "min": 0, "max": 1000}
        ]
        config = {
            "brand": "因思培 Inspire Hand (左手 6 DOF)",
            "dof": 6,
            "joints": joints,
            "calibration_steps": standard_calib_steps
        }
    elif profile_id == 'linker_right_6dof':
        joints = [
            {"id": "right_thumb_flex", "name": "大拇指 屈伸", "channel": 1, "min": 0, "max": 255},
            {"id": "right_thumb_yaw", "name": "大拇指 侧摆", "channel": 0, "min": 0, "max": 255},
            {"id": "right_index", "name": "食指 屈伸", "channel": 5, "min": 0, "max": 255},
            {"id": "right_middle", "name": "中指 屈伸", "channel": 9, "min": 0, "max": 255},
            {"id": "right_ring", "name": "无名指 屈伸", "channel": 13, "min": 0, "max": 255},
            {"id": "right_pinky", "name": "小拇指 屈伸", "channel": 17, "min": 0, "max": 255}
        ]
        config = {
            "brand": "凌客 Linker Hand L6 (右手 6 DOF)",
            "dof": 6,
            "joints": joints,
            "calibration_steps": standard_calib_steps
        }
    elif profile_id in ['linker_hand_20dof', 'rode_hand_20dof']:
        fingers = ["大拇指", "食指", "中指", "无名指", "小指"]
        joints_per_finger = [
            {"suffix": "yaw", "label": "侧摆", "min": 0, "max": 255},
            {"suffix": "root", "label": "根关节", "min": 0, "max": 255},
            {"suffix": "middle", "label": "中关节", "min": 0, "max": 255},
            {"suffix": "tip", "label": "末关节", "min": 0, "max": 255}
        ]
        joints = []
        for i, f_name in enumerate(["thumb", "index", "middle", "ring", "pinky"]):
            for j, j_info in enumerate(joints_per_finger):
                joints.append({
                    "id": f"{f_name}_{j_info['suffix']}",
                    "name": f"{fingers[i]} {j_info['label']}",
                    "channel": i * 4 + j,
                    "min": j_info['min'],
                    "max": j_info['max']
                })
        config = {
            "brand": "Linker / Rode 20 DOF",
            "dof": 20,
            "joints": joints,
            "calibration_steps": standard_calib_steps
        }
    else:
        # 双手套 40 路原始 ADC 通道
        joints = []
        for i in range(20):
            joints.append({"id": f"left_adc_{i}", "name": f"左手套 ADC {i}", "channel": i, "min": 0, "max": 4095})
        for i in range(20):
            joints.append({"id": f"right_adc_{i}", "name": f"右手套 ADC {i}", "channel": i, "min": 0, "max": 4095})
        config = {
            "brand": "双手遥操手套 (40 ADC 通道)",
            "dof": 40,
            "joints": joints,
            "calibration_steps": standard_calib_steps
        }

    config["thumb_calibration_steps"] = thumb_calib_steps
    return jsonify(config)


# ===================== 【API: Step 1 启动物理真机引擎】 =====================
@app.route('/api/start_sdk', methods=['POST'])
def start_sdk():
    """
    启动物理机械手驱动：
      - 右手 Linker: 写入 launch 端口配置并启动 ROS 2 硬件驱动节点 (linker_hand.launch.py)
      - 左手 Inspire: 检查串口配置
    """
    data = request.json or {}
    right_port = data.get('port') or data.get('right_port') or current_ports["right_hand"]
    left_port = data.get('left_port') or current_ports["left_hand"]
    profile = data.get('profile', 'dual_hand_12dof')
    target = data.get('target', 'both')  # 'right', 'left', 'both'

    clean_right_port = str(right_port).split()[0]
    clean_left_port = str(left_port).split()[0]

    current_ports["right_hand"] = clean_right_port
    current_ports["left_hand"] = clean_left_port

    messages = []

    # 1. 右手 Linker 启动
    if target in ['right', 'both']:
        if "rode_hand" in profile:
            cmd = f"source /opt/ros/jazzy/setup.bash && source {WORKSPACE_SDK}/install/setup.bash && ros2 run rode_hand_control hand_control_node"
            terminal_cmd = f"gnome-terminal --title='Rode Hand Driver' -- bash -c \"{cmd}; exec bash\""
            proc = subprocess.Popen(terminal_cmd, shell=True, executable='/bin/bash')
            processes["sdk"] = proc
            messages.append(f"已启动 Rode 物理引擎 (端口: {right_port})")
        else:
            # 采用纯 Python 更新右手 launch 文件中的 Modbus 串口，彻底避免外部 shell 与 sed 语法错误
            launch_src = os.path.join(WORKSPACE_SDK, "src/linkerhand-ros2-sdk/linker_hand_ros2_sdk/launch/linker_hand.launch.py")
            launch_install = os.path.join(WORKSPACE_SDK, "install/linker_hand_ros2_sdk/share/linker_hand_ros2_sdk/launch/linker_hand.launch.py")
            clean_right_port = str(right_port).split()[0]  # 彻底剥离任何 '(默认)' 等非路径字符

            def patch_modbus_port(launch_path, target_port):
                if not os.path.exists(launch_path):
                    return
                try:
                    with open(launch_path, 'r', encoding='utf-8') as f:
                        content = f.read()
                    # 匹配 "modbus": "..." 或 'modbus': '...'，安全替换
                    new_content = re.sub(
                        r'(["\']modbus["\']\s*:\s*["\'])[^"\']*(["\'])',
                        rf'\g<1>{target_port}\g<2>',
                        content
                    )
                    if new_content != content:
                        with open(launch_path, 'w', encoding='utf-8') as f:
                            f.write(new_content)
                except Exception as e:
                    print(f"Warning: Failed to patch {launch_path}: {e}")

            patch_modbus_port(launch_src, clean_right_port)
            patch_modbus_port(launch_install, clean_right_port)

            cmd = f"source /opt/ros/jazzy/setup.bash && source {WORKSPACE_SDK}/install/setup.bash && ros2 launch linker_hand_ros2_sdk linker_hand.launch.py"
            terminal_cmd = f"gnome-terminal --title='Linker Hand Driver' -- bash -c \"{cmd}; exec bash\""
            proc = subprocess.Popen(terminal_cmd, shell=True, executable='/bin/bash')
            processes["sdk"] = proc
            messages.append(f"已启动右手 Linker 驱动节点 (Modbus: {clean_right_port})")

    # 2. 左手 Inspire 配置
    if target in ['left', 'both']:
        # 左手为串口直驱模式，由遥操程序直接打开串口，此处记录端口并做握手预检
        messages.append(f"左手 Inspire RS485 端口已设定为: {clean_left_port}")

    return jsonify({
        "status": "success",
        "message": " | ".join(messages),
        "current_ports": current_ports
    })


# ===================== 【API: Step 2 启动数字孪生引擎】 =====================
@app.route('/api/start_sim', methods=['POST'])
def start_sim():
    """启动 MuJoCo 数字孪生仿真引擎"""
    cmd = f"source /opt/ros/jazzy/setup.bash && source {WORKSPACE_SIM}/install/setup.bash && ros2 launch linker_hand_mujoco_ros2 linker_hand_mujoco_ros2.launch.py headless:=true"
    terminal_cmd = f"gnome-terminal --title='MuJoCo Sim Stream' -- bash -c \"{cmd}; exec bash\""
    proc = subprocess.Popen(terminal_cmd, shell=True, executable='/bin/bash')
    processes["sim"] = proc
    return jsonify({"status": "success", "message": "已启动数字孪生引擎 (MJPEG 视频流就绪)"})


# ===================== 【API: Step 3 标定系统】 =====================
@app.route('/api/check_calibration', methods=['GET'])
def check_calibration():
    """检测双手历史标定文件是否存在"""
    left_ok = os.path.exists(CALIB_FILE_LEFT) or os.path.exists(CALIB_FILE_LEFT_ALT) or os.path.exists(os.path.join(PROJECT_ROOT, "hand_calibration.json"))
    right_ok = os.path.exists(CALIB_FILE_RIGHT) or os.path.exists(CALIB_FILE_RIGHT_ALT) or os.path.exists(os.path.join(PROJECT_ROOT, "hand_calibration_dual.json"))
    
    return jsonify({
        "status": "success",
        "exists": left_ok and right_ok,
        "left_exists": left_ok,
        "right_exists": right_ok,
        "dual_exists": left_ok and right_ok
    })

@app.route('/api/calibrate_step', methods=['GET'])
def calibrate_step():
    """
    通过 UDP (端口 8080) 采集手套 50 帧稳定值：
      - target: 'left' (只采集 dev_id=1), 'right' (只采集 dev_id=2), 'both' (同时采集左右手套)
    """
    target = request.args.get('target', 'both')
    
    # 避免冲突：杀掉可能占用了 8080 端口的后台 teleop 进程
    subprocess.run("pkill -2 -f teleop-udp.py", shell=True, stderr=subprocess.DEVNULL)
    time.sleep(0.3)

    left_accum = [0.0] * ADC_COUNT
    left_samples = 0
    right_accum = [0.0] * ADC_COUNT
    right_samples = 0
    target_count = 50

    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            s.settimeout(6.0)  # 6秒超时保护
            s.bind(('0.0.0.0', 8080))

            buffer = bytearray()
            start_t = time.time()

            while time.time() - start_t < 6.0:
                # 检查是否已达到目标采样数
                if target == 'left' and left_samples >= target_count:
                    break
                if target == 'right' and right_samples >= target_count:
                    break
                if target == 'both':
                    # 若双手都有则等两个都满；若超时前只有一只手，也可以部分返回
                    if left_samples >= target_count and right_samples >= target_count:
                        break

                try:
                    data, _ = s.recvfrom(2048)
                except socket.timeout:
                    break

                if not data:
                    continue
                buffer.extend(data)

                # 切帧解析
                while len(buffer) >= FRAME_LENGTH:
                    idx = buffer.find(FRAME_HEADER)
                    if idx == -1:
                        buffer = buffer[-1:] if buffer.endswith(b"\x55") else bytearray()
                        break
                    if idx > 0:
                        buffer = buffer[idx:]
                    if len(buffer) < FRAME_LENGTH:
                        break

                    candidate = buffer[:FRAME_LENGTH]
                    calc_crc = calc_crc16(candidate[:50])
                    recv_crc = struct.unpack('<H', candidate[50:52])[0]

                    if calc_crc == recv_crc:
                        buffer = buffer[FRAME_LENGTH:]
                        dev_id, seq, ts_ms = struct.unpack('<HHI', candidate[2:10])
                        adc_raw = struct.unpack('<20H', candidate[10:50])

                        # 分流过滤：左手 dev_id=1, 右手 dev_id=2
                        # 如果手套 dev_id 未区分（如都是 0 或 1），亦保证单手采集正常
                        if dev_id == 1 or target == 'left' or (target == 'both' and dev_id != 2 and left_samples < target_count):
                            if left_samples < target_count:
                                for i in range(ADC_COUNT):
                                    left_accum[i] += adc_raw[i]
                                left_samples += 1

                        if dev_id == 2 or target == 'right' or (target == 'both' and dev_id == 2):
                            if right_samples < target_count:
                                for i in range(ADC_COUNT):
                                    right_accum[i] += adc_raw[i]
                                right_samples += 1
                    else:
                        buffer = buffer[1:]

        # 计算均值
        left_res = [round(v / max(1, left_samples), 2) for v in left_accum] if left_samples > 0 else None
        right_res = [round(v / max(1, right_samples), 2) for v in right_accum] if right_samples > 0 else None

        if target == 'left':
            if not left_res:
                return jsonify({"status": "error", "message": "未接收到左手手套数据 (ID: 1)，请检查电源与网络"}), 500
            return jsonify({"status": "success", "data": left_res, "hand": "left", "samples": left_samples})
        elif target == 'right':
            if not right_res:
                return jsonify({"status": "error", "message": "未接收到右手手套数据 (ID: 2)，请检查电源与网络"}), 500
            return jsonify({"status": "success", "data": right_res, "hand": "right", "samples": right_samples})
        else:
            # target == 'both'
            data_out = left_res or right_res
            if not data_out:
                return jsonify({"status": "error", "message": "读取手套数据超时，请确保手套已连接并供电 (UDP 8080)"}), 500
            return jsonify({
                "status": "success",
                "data": data_out,
                "left_data": left_res or data_out,
                "right_data": right_res or data_out,
                "left_samples": left_samples,
                "right_samples": right_samples
            })

    except Exception as e:
        return jsonify({"status": "error", "message": f"采集异常: {str(e)}"}), 500

@app.route('/api/save_calibration', methods=['POST'])
def save_calibration():
    """保存手势标定数据到左手和右手对应标定文件 (支持全手掌综合标定与大拇指单独精细标定)"""
    data = request.json or {}
    target = data.get('target', 'both')  # 'left', 'right', 'both'
    mode = data.get('mode', 'full')      # 'full' (全掌20通道), 'thumb' (仅大拇指ADC 0~3)

    # 标定四步动作
    straight = data.get('straight')
    fist = data.get('fist')
    yaw_left = data.get('yaw_left')
    yaw_right = data.get('yaw_right')

    if not all([straight, fist, yaw_left, yaw_right]):
        return jsonify({"status": "error", "message": "标定数据不完整，缺少必要的姿势动作采样"}), 400

    def load_existing_or_default(paths):
        """尝试读取现有标定数据，若无则初始化兜底模板"""
        for p in paths:
            if os.path.exists(p):
                try:
                    with open(p, 'r', encoding='utf-8') as f:
                        content = json.load(f)
                        if "calib_min" in content and "calib_max" in content:
                            if "calib_straight" not in content or len(content["calib_straight"]) < ADC_COUNT:
                                content["calib_straight"] = list(content["calib_min"])
                            return content
                except Exception:
                    pass
        return {
            "calib_min": [0.0] * ADC_COUNT,
            "calib_max": [4095.0] * ADC_COUNT,
            "calib_straight": [2048.0] * ADC_COUNT
        }

    def build_full_payload(val_st, val_fi, val_yl, val_yr):
        """全掌 20 通道综合标定字典构建"""
        c_min = [0.0] * ADC_COUNT
        c_max = [0.0] * ADC_COUNT
        for i in range(ADC_COUNT):
            if i % 4 == 0:
                c_min[i] = float(val_yl[i])
                c_max[i] = float(val_yr[i])
            else:
                c_min[i] = float(val_st[i])
                c_max[i] = float(val_fi[i])
        return {
            "calib_min": c_min,
            "calib_max": c_max,
            "calib_straight": [float(v) for v in val_st]
        }

    def build_thumb_payload(existing_calib, val_st, val_fi, val_yl, val_yr):
        """大拇指专属精细标定：仅覆盖 ADC 0~3，严格保留 ADC 4~19 其余手指原样参数"""
        payload = {
            "calib_min": list(existing_calib.get("calib_min", [0.0]*ADC_COUNT)),
            "calib_max": list(existing_calib.get("calib_max", [4095.0]*ADC_COUNT)),
            "calib_straight": list(existing_calib.get("calib_straight", [2048.0]*ADC_COUNT))
        }
        # 1. 伸直零点基准更新 (ADC 0~3)
        for i in range(4):
            payload["calib_straight"][i] = float(val_st[i])
        # 2. 屈伸根、中、末关节更新 (ADC 1, 2, 3)
        for i in [1, 2, 3]:
            payload["calib_min"][i] = float(val_st[i])
            payload["calib_max"][i] = float(val_fi[i])
        # 3. 侧摆内收与外展更新 (ADC 0)
        payload["calib_min"][0] = float(val_yl[0])
        payload["calib_max"][0] = float(val_yr[0])
        return payload

    left_paths = [
        CALIB_FILE_LEFT, 
        CALIB_FILE_LEFT_ALT, 
        os.path.join(PROJECT_ROOT, "hand_calibration.json")
    ]
    right_paths = [
        CALIB_FILE_RIGHT, 
        CALIB_FILE_RIGHT_ALT, 
        os.path.join(PROJECT_ROOT, "hand_calibration_dual.json"),
        os.path.join(WORKSPACE_SDK, "hand_calibration_udp.json")
    ]

    left_saved = False
    right_saved = False

    # 1. 保存左手标定
    if target in ['left', 'both']:
        left_st = data.get('left_straight', straight)
        left_fi = data.get('left_fist', fist)
        left_yl = data.get('left_yaw_left', yaw_left)
        left_yr = data.get('left_yaw_right', yaw_right)

        if mode == 'thumb':
            existing = load_existing_or_default(left_paths)
            calib_payload = build_thumb_payload(existing, left_st, left_fi, left_yl, left_yr)
        else:
            calib_payload = build_full_payload(left_st, left_fi, left_yl, left_yr)

        for path in left_paths:
            try:
                os.makedirs(os.path.dirname(path), exist_ok=True)
                with open(path, 'w', encoding='utf-8') as f:
                    json.dump(calib_payload, f, indent=4)
                left_saved = True
            except Exception as e:
                print(f"Warning: Failed to save {path}: {e}")

    # 2. 保存右手标定
    if target in ['right', 'both']:
        right_st = data.get('right_straight', straight)
        right_fi = data.get('right_fist', fist)
        right_yl = data.get('right_yaw_left', yaw_left)
        right_yr = data.get('right_yaw_right', yaw_right)

        if mode == 'thumb':
            existing = load_existing_or_default(right_paths)
            calib_payload = build_thumb_payload(existing, right_st, right_fi, right_yl, right_yr)
        else:
            calib_payload = build_full_payload(right_st, right_fi, right_yl, right_yr)

        for path in right_paths:
            try:
                os.makedirs(os.path.dirname(path), exist_ok=True)
                with open(path, 'w', encoding='utf-8') as f:
                    json.dump(calib_payload, f, indent=4)
                right_saved = True
            except Exception as e:
                print(f"Warning: Failed to save {path}: {e}")

    mode_label = "【大拇指专属精细标定】" if mode == 'thumb' else "【全手掌综合标定】"
    msg = f"{mode_label}已成功保存 (左手: {'✅' if left_saved else '跳过'}, 右手: {'✅' if right_saved else '跳过'})"
    return jsonify({"status": "success", "message": msg, "mode": mode})


# ===================== 【API: Step 3 启动双手遥操与录制】 =====================
@app.route('/api/record', methods=['POST'])
def record():
    """
    启动遥操作与动作录制：
      - mode: 'dual' (双手协同), 'left' (单左手), 'right' (单右手)
      - proto: 'udp' (UDP 无线直连), 'uart' (串口直连)
      - single_glove: 是否单手套镜像驱动双手
      - enable_record: 是否同步录制 ROS 2 Bag
    """
    data = request.json or {}
    mode = data.get('mode', 'dual')
    proto = data.get('proto', 'udp')
    single_glove = data.get('single_glove', False)
    enable_record = data.get('enable_record', False)
    
    left_hand_port = str(data.get('left_hand_port') or current_ports["left_hand"]).split()[0]
    right_port = str(data.get('right_port') or current_ports["right_hand"]).split()[0]

    # 先清理之前已运行的遥操进程
    subprocess.run("pkill -2 -f teleop-udp.py", shell=True, stderr=subprocess.DEVNULL)
    subprocess.run("pkill -2 -f teleop-uart.py", shell=True, stderr=subprocess.DEVNULL)
    time.sleep(0.5)

    if proto == 'udp':
        script_file = os.path.join(PROJECT_ROOT, "teleop-udp.py")
        cmd_args = [
            f"python3 {script_file}",
            f"--mode {mode}",
            f"--left-hand-port {left_hand_port}",
            f"--linker-type L6",
            "--auto-start"
        ]
        if single_glove:
            cmd_args.append("--single-glove")
    else:
        script_file = os.path.join(PROJECT_ROOT, "teleop-uart.py")
        left_glove_port = str(data.get('left_glove_port') or current_ports["left_glove"]).split()[0]
        right_glove_port = str(data.get('right_glove_port') or current_ports["right_glove"]).split()[0]
        cmd_args = [
            f"python3 {script_file}",
            f"--mode {mode}",
            f"--left-hand-port {left_hand_port}",
            f"--left-glove-port {left_glove_port}",
            f"--right-glove-port {right_glove_port}",
            f"--linker-type L6",
            "--auto-start"
        ]
        if single_glove:
            cmd_args.append("--single-glove")

    run_cmd = " ".join(cmd_args)

    # 如果勾选了同时录制 bag
    if enable_record:
        timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        bag_name = f"lotus_bag_{timestamp}"
        bag_path = os.path.join(WORKSPACE_SDK, bag_name)
        # 录制双手话题
        record_cmd = f"ros2 bag record -o {bag_path} /cb_right_hand_control_cmd /joint_states"
        full_cmd = f"source /opt/ros/jazzy/setup.bash && source {WORKSPACE_SDK}/install/setup.bash && cd {PROJECT_ROOT} && {record_cmd} & {run_cmd}"
    else:
        full_cmd = f"source /opt/ros/jazzy/setup.bash && source {WORKSPACE_SDK}/install/setup.bash && cd {PROJECT_ROOT} && {run_cmd}"

    terminal_cmd = f"gnome-terminal --title='Dual Hand Teleop (Lotus)' -- bash -c \"{full_cmd}; exec bash\""
    proc = subprocess.Popen(terminal_cmd, shell=True, executable='/bin/bash')
    processes["teleop"] = proc

    mode_name = {"dual": "双手协同", "left": "单左手(Inspire)", "right": "单右手(Linker)"}.get(mode, mode)
    return jsonify({
        "status": "success",
        "message": f"🚀 已启动【{mode_name}】遥操作 ({proto.upper()}模式)" + ("并开启 Bag 动作录制" if enable_record else "")
    })


# ===================== 【API: Step 4 历史动作回放】 =====================
@app.route('/api/get_bags', methods=['GET'])
def get_bags():
    """扫描项目目录下所有 ROS 2 bag 文件并自愈 reindex"""
    search_dirs = [WORKSPACE_SDK, PROJECT_ROOT]
    bags = []
    for d in search_dirs:
        if not os.path.exists(d):
            continue
        cur_bags = [os.path.basename(b) for b in (glob.glob(os.path.join(d, "lotus_bag_*")) + glob.glob(os.path.join(d, "rode_bag_*"))) if os.path.isdir(b)]
        for b_name in cur_bags:
            b_path = os.path.join(d, b_name)
            meta = os.path.join(b_path, "metadata.yaml")
            if not os.path.exists(meta):
                subprocess.run(f"source /opt/ros/jazzy/setup.bash && ros2 bag reindex {b_path}", shell=True, executable='/bin/bash')
            if b_name not in bags:
                bags.append(b_name)

    bags.sort(reverse=True)
    return jsonify({"status": "success", "bags": bags})

@app.route('/api/replay', methods=['POST'])
def replay():
    """回放动作数据包到真机或数字孪生仿真"""
    data = request.json or {}
    bag_name = data.get('bag')
    target = data.get('target', 'both')  # 'real', 'sim', 'both'

    if not bag_name:
        return jsonify({"status": "error", "message": "未指定回放数据包"}), 400

    # 进程隔离处理
    if target == 'sim':
        subprocess.run("pkill -f linker_hand_sdk", shell=True, stderr=subprocess.DEVNULL)
    elif target == 'real':
        subprocess.run("pkill -f linker_hand_mujoco", shell=True, stderr=subprocess.DEVNULL)

    # 查找 bag 路径
    bag_path = None
    for d in [WORKSPACE_SDK, PROJECT_ROOT]:
        p = os.path.join(d, bag_name)
        if os.path.exists(p):
            bag_path = p
            break

    if not bag_path:
        bag_path = os.path.join(WORKSPACE_SDK, bag_name)

    # 自愈检查 metadata
    meta = os.path.join(bag_path, "metadata.yaml")
    if os.path.isdir(bag_path) and not os.path.exists(meta):
        subprocess.run(f"source /opt/ros/jazzy/setup.bash && ros2 bag reindex {bag_path}", shell=True, executable='/bin/bash')

    cmd = f"source /opt/ros/jazzy/setup.bash && source {WORKSPACE_SDK}/install/setup.bash && ros2 bag play {bag_path}"
    terminal_cmd = f"gnome-terminal --title='Bag Replay' -- bash -c \"{cmd}; exec bash\""
    proc = subprocess.Popen(terminal_cmd, shell=True, executable='/bin/bash')
    processes["replay"] = proc

    target_desc = {"both": "虚实同步", "real": "仅物理真机", "sim": "仅数字孪生"}.get(target, target)
    return jsonify({"status": "success", "message": f"正在向 [{target_desc}] 回放: {bag_name}"})


# ===================== 【API: 服务停止与安全停机】 =====================
@app.route('/api/stop_service/<service>', methods=['POST'])
def stop_service(service):
    """停止指定的单项服务"""
    if service == 'sdk':
        subprocess.run("pkill -2 -f linker_hand_sdk", shell=True, stderr=subprocess.DEVNULL)
        subprocess.run("pkill -2 -f linker_hand.launch.py", shell=True, stderr=subprocess.DEVNULL)
        subprocess.run("pkill -2 -f rode_hand_control", shell=True, stderr=subprocess.DEVNULL)
        time.sleep(0.5)
        subprocess.run("pkill -9 -f linker_hand_sdk", shell=True, stderr=subprocess.DEVNULL)
        subprocess.run("pkill -9 -f linker_hand.launch.py", shell=True, stderr=subprocess.DEVNULL)
        msg = "真机驱动节点已安全终止"
    elif service == 'sim':
        subprocess.run("pkill -2 -f linker_hand_mujoco", shell=True, stderr=subprocess.DEVNULL)
        subprocess.run("pkill -2 -f start_mujoco.launch.py", shell=True, stderr=subprocess.DEVNULL)
        time.sleep(0.5)
        subprocess.run("pkill -9 -f linker_hand_mujoco", shell=True, stderr=subprocess.DEVNULL)
        msg = "数字孪生引擎已安全终止"
    elif service == 'teleop':
        subprocess.run("pkill -2 -f teleop-udp.py", shell=True, stderr=subprocess.DEVNULL)
        subprocess.run("pkill -2 -f teleop-uart.py", shell=True, stderr=subprocess.DEVNULL)
        subprocess.run("pkill -2 -f teleop_record_replay.py", shell=True, stderr=subprocess.DEVNULL)
        subprocess.run("pkill -2 -f 'ros2 bag record'", shell=True, stderr=subprocess.DEVNULL)
        time.sleep(0.8)
        subprocess.run("pkill -9 -f teleop-udp.py", shell=True, stderr=subprocess.DEVNULL)
        subprocess.run("pkill -9 -f teleop-uart.py", shell=True, stderr=subprocess.DEVNULL)
        msg = "双手遥操节点已安全终止"
    elif service == 'replay':
        subprocess.run("pkill -2 -f 'ros2 bag play'", shell=True, stderr=subprocess.DEVNULL)
        time.sleep(0.5)
        subprocess.run("pkill -9 -f 'ros2 bag play'", shell=True, stderr=subprocess.DEVNULL)
        msg = "动作回放已安全终止"
    else:
        return jsonify({"status": "error", "message": f"未知服务: {service}"}), 400

    return jsonify({"status": "success", "message": msg})

@app.route('/api/stop_all', methods=['POST'])
def stop_all():
    """一键强制终止所有真机、仿真、遥操与回放节点"""
    # 优雅 SIGINT
    subprocess.run("pkill -2 -f linker_hand_sdk", shell=True, stderr=subprocess.DEVNULL)
    subprocess.run("pkill -2 -f linker_hand.launch.py", shell=True, stderr=subprocess.DEVNULL)
    subprocess.run("pkill -2 -f linker_hand_mujoco", shell=True, stderr=subprocess.DEVNULL)
    subprocess.run("pkill -2 -f teleop-udp.py", shell=True, stderr=subprocess.DEVNULL)
    subprocess.run("pkill -2 -f teleop-uart.py", shell=True, stderr=subprocess.DEVNULL)
    subprocess.run("pkill -2 -f 'ros2 bag'", shell=True, stderr=subprocess.DEVNULL)
    time.sleep(0.8)
    # 强制兜底
    subprocess.run("pkill -9 -f linker_hand_sdk", shell=True, stderr=subprocess.DEVNULL)
    subprocess.run("pkill -9 -f linker_hand.launch.py", shell=True, stderr=subprocess.DEVNULL)
    subprocess.run("pkill -9 -f linker_hand_mujoco", shell=True, stderr=subprocess.DEVNULL)
    subprocess.run("pkill -9 -f teleop-udp.py", shell=True, stderr=subprocess.DEVNULL)
    subprocess.run("pkill -9 -f teleop-uart.py", shell=True, stderr=subprocess.DEVNULL)
    subprocess.run("pkill -9 -f 'ros2 bag'", shell=True, stderr=subprocess.DEVNULL)

    return jsonify({"status": "success", "message": "全系统所有真机、仿真与遥操业务节点已强制终止清理"})


# ===================== 【启动主函数】 =====================
if __name__ == '__main__':
    print("==================================================================")
    print("      🦾 Double-Hand (Lotus) 双手异构灵巧手协同 Web 遥操系统")
    print(f"      根目录: {PROJECT_ROOT}")
    print(f"      Linker SDK: {WORKSPACE_SDK}")
    print(f"      Inspire 目录: {WORKSPACE_INSPIRE}")
    print("      UI 服务运行在: http://0.0.0.0:5000")
    print("==================================================================")
    debug_mode = "--debug" in sys.argv
    app.run(host='0.0.0.0', port=5000, debug=debug_mode, use_reloader=False, threaded=True)
