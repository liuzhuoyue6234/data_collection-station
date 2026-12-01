#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy, math, sys
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
import rclpy.time
from std_msgs.msg import String, Header, Float32MultiArray
from sensor_msgs.msg import JointState
import time, threading, json
import sys, os
import numpy as np
import mujoco
import mujoco.viewer
from PyQt5.QtWidgets import QApplication, QWidget, QSlider, QVBoxLayout, QLabel
from PyQt5.QtCore import Qt

# MJPEG Streamer imports
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
from PIL import Image, ImageDraw

from urllib.parse import urlparse, parse_qs
try:
    from .utils.mapping import *
    from .utils.retargeting_engine import RetargetingEngine
except (ImportError, ValueError):
    from utils.mapping import *
    from utils.retargeting_engine import RetargetingEngine

current_jpeg = None
running = True

cam_azimuth = 90.0
cam_elevation = -20.0
cam_distance = 0.5

JOINT_CONFIG = {
    "L6": {
        "map": L6_JOINT_MAP,
        "arc": L6_JOINT_ARC,
        "motor_count": 6
    },
    "L7": {
        "map": L7_JOINT_MAP,
        "arc": L7_JOINT_ARC,
        "motor_count": 7
    },
    "L10": {
        "map": L10_JOINT_MAP,
        "arc": L10_JOINT_ARC,
        "motor_count": 10
    },
    "L20": {
        "map": L20_JOINT_MAP,
        "arc": L20_JOINT_ARC,
        "motor_count": 20
    },
    "L21": {
        "map": L21_JOINT_MAP,
        "arc": L21_JOINT_ARC,
        "motor_count": 25
    }
}

def make_placeholder_frame(text="MuJoCo Desktop GUI Active"):
    try:
        img = Image.new('RGB', (640, 480), color=(25, 25, 30))
        draw = ImageDraw.Draw(img)
        lines = text.split('\n')
        y = 200
        for line in lines:
            draw.text((80, y), line, fill=(200, 220, 240))
            y += 30
        buf = io.BytesIO()
        img.save(buf, format='JPEG', quality=70)
        return buf.getvalue()
    except Exception:
        return None

class MJPEGHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        global current_jpeg, running, cam_azimuth, cam_elevation, cam_distance
        
        parsed = urlparse(self.path)
        if parsed.path == '/cam':
            qs = parse_qs(parsed.query)
            try:
                if 'dx' in qs:
                    cam_azimuth -= float(qs['dx'][0]) * 0.5
                if 'dy' in qs:
                    cam_elevation += float(qs['dy'][0]) * 0.5
                if 'dz' in qs:
                    cam_distance += float(qs['dz'][0]) * 0.002
                
                # 限制视角范围
                cam_elevation = max(-89.0, min(89.0, cam_elevation))
                cam_distance = max(0.05, cam_distance)
            except Exception:
                pass
            
            self.send_response(200)
            self.send_header('Access-Control-Allow-Origin', '*')
            self.end_headers()
            return
        
        if parsed.path == '/video_feed':
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.send_header('Access-Control-Allow-Origin', '*')
            self.end_headers()
            while running:
                try:
                    frame = current_jpeg
                    if frame:
                        header = b'--frame\r\n'
                        header += b'Content-Type: image/jpeg\r\n'
                        header += f'Content-Length: {len(frame)}\r\n\r\n'.encode('utf-8')
                        self.wfile.write(header)
                        self.wfile.write(frame)
                        self.wfile.write(b'\r\n')
                    time.sleep(0.033)
                except Exception:
                    break
        else:
            self.send_response(404)
            self.end_headers()

def start_mjpeg_server():
    try:
        server = ThreadingHTTPServer(('0.0.0.0', 8081), MJPEGHandler)
        server.serve_forever()
    except Exception as e:
        print(f"[*] MJPEG server warning: {e}", flush=True)

# The JSON configuration path for retargeting
MAPPING_PROFILE_PATH = os.path.join(
    os.path.dirname(os.path.abspath(__file__)),
    "utils/hand_mapping_profile.json"
)

def inspire_stroke_to_joint_angles(strokes):
    """
    将左手 Inspire 灵巧手 6 电缸行程 (0~1000, 1000伸直/0握拳) 转换为 12 个 URDF 关节弧度
    """
    s = [max(0.0, min(1000.0, float(v))) for v in strokes]
    t_rot = 1.0 - (s[0] / 1000.0)
    t_flex = 1.0 - (s[1] / 1000.0)
    i_flex = 1.0 - (s[2] / 1000.0)
    m_flex = 1.0 - (s[3] / 1000.0)
    r_flex = 1.0 - (s[4] / 1000.0)
    p_flex = 1.0 - (s[5] / 1000.0)
    return [
        0.3 + t_rot * 1.1,   # L_thumb_MCP_joint1 (0.3 ~ 1.4)
        1.5 + t_flex * 0.5,  # L_thumb_MCP_joint2 (1.5 ~ 2.0)
        0.0 + t_flex * 1.0,  # L_thumb_PIP_joint  (0.0 ~ 1.0)
        0.0 + t_flex * 1.2,  # L_thumb_DIP_joint  (0.0 ~ 1.2)
        0.0 + i_flex * 1.7,  # L_index_MCP_joint  (0.0 ~ 1.7)
        0.0 + i_flex * 1.6,  # L_index_DIP_joint  (0.0 ~ 1.6)
        0.0 + m_flex * 1.7,  # L_middle_MCP_joint (0.0 ~ 1.7)
        0.0 + m_flex * 1.6,  # L_middle_DIP_joint (0.0 ~ 1.6)
        0.0 + r_flex * 1.7,  # L_ring_MCP_joint   (0.0 ~ 1.7)
        0.0 + r_flex * 1.6,  # L_ring_DIP_joint   (0.0 ~ 1.6)
        0.0 + p_flex * 1.7,  # L_pinky_MCP_joint  (0.0 ~ 1.7)
        0.0 + p_flex * 1.6   # L_pinky_DIP_joint  (0.0 ~ 1.6)
    ]

class MujocoNode(Node):
    def __init__(self):
        super().__init__('linker_hand_mujoco_ros2_node')
        self.declare_parameter("hand_type", "right")
        self.hand_type = self.get_parameter('hand_type').get_parameter_value().string_value
        self.declare_parameter("hand_joint", "L6")
        self.hand_joint = self.get_parameter('hand_joint').get_parameter_value().string_value
        self.declare_parameter("headless", False)
        self.headless = self.get_parameter('headless').get_parameter_value().bool_value
        self.declare_parameter("dual_hands", True)
        self.dual_hands = self.get_parameter('dual_hands').get_parameter_value().bool_value

        if self.hand_joint.upper() in ["DUAL", "DUAL_HANDS"]:
            self.dual_hands = True

        # 双手模式与单手模式订阅分流
        if self.dual_hands:
            self.get_logger().info("👐 [MuJoCo] 启动双手协同仿真模式 (左手 Inspire + 右手 Linker)")
            self.create_subscription(JointState, "/cb_right_hand_control_cmd", self.right_hand_cb, 10)
            self.create_subscription(JointState, "/cb_left_hand_control_cmd", self.left_hand_cb, 10)
            # 兼容单侧默认控制话题
            if f"/cb_{self.hand_type}_hand_control_cmd" not in ["/cb_right_hand_control_cmd", "/cb_left_hand_control_cmd"]:
                self.create_subscription(JointState, f"/cb_{self.hand_type}_hand_control_cmd", self.right_hand_cb, 10)
        else:
            self.create_subscription(JointState, f"/cb_{self.hand_type}_hand_control_cmd", self.hand_cb, 10)
        
        # 配置手部映射参数
        joint_config = JOINT_CONFIG.get(self.hand_joint.upper(), JOINT_CONFIG.get("L6"))
        if joint_config:
            self.joint_map = joint_config["map"]
            self.joint_arc = joint_config["arc"]
            self.motor_count = joint_config.get("motor_count", len(self.joint_map))
        else:
            self.joint_map = None
            self.joint_arc = None
            self.motor_count = None

        # 初始化重定向映射引擎 (Kinematic Retargeting Engine)
        try:
            self.retargeting_engine = RetargetingEngine(MAPPING_PROFILE_PATH)
            self.get_logger().info(f"Loaded Retargeting Profile: {self.retargeting_engine.config.get('profile_name')}")
        except Exception as e:
            self.get_logger().warn(f"Retargeting Engine not loaded: {e}")
            self.retargeting_engine = None

        # 模型文件路径选择
        if self.dual_hands:
            candidates = [
                os.path.join(os.path.dirname(os.path.abspath(__file__)), "urdf/dual_hands_l6.xml"),
                os.path.join(os.path.dirname(os.path.abspath(__file__)), "../share/linker_hand_mujoco_ros2/urdf/dual_hands_l6.xml"),
                "/home/admi/projects/double-hand-web/linker-hand/linkerhand-sim/linker_hand_mujoco_ros2/linker_hand_mujoco_ros2/urdf/dual_hands_l6.xml"
            ]
            XML_PATH = None
            for c in candidates:
                if os.path.exists(c):
                    XML_PATH = c
                    break
            if not XML_PATH:
                XML_PATH = candidates[0]
        else:
            XML_PATH = os.path.join(
                os.path.dirname(os.path.abspath(__file__)),
                f"urdf/{self.hand_joint.upper()}/linker_hand_{self.hand_joint.lower()}_{self.hand_type}/linker_hand_{self.hand_joint.lower()}_{self.hand_type}.xml"
            )

        # --- 加载模型 ---
        self.model = mujoco.MjModel.from_xml_path(XML_PATH)
        self.model.dof_damping[:] = 0.8  # 所有关节都设置为 0.8 阻尼
        self.data = mujoco.MjData(self.model)

        print("=" * 20, flush=True)
        print(f"MuJoCo Version: {mujoco.mj_versionString()}", flush=True)
        hand_info = "Dual Hands (Inspire-L + Linker-R)" if self.dual_hands else f"{self.hand_joint.upper()} ({self.hand_type})"
        print(f"Model: {hand_info}, Nu: {self.model.nu}, Njnt: {self.model.njnt}", flush=True)
        print("=" * 20, flush=True)
        self.data.qpos[:] = 0
        self.data.qvel[:] = 0
        self.model.opt.disableflags = 1
        mujoco.mj_forward(self.model, self.data)

        joint_count = self.model.nu
        for i in range(self.model.njnt):
            joint_name = self.model.joint(i).name
            print(f"Joint {i}: {joint_name}", flush=True)
        self.ctrl_values = np.zeros(joint_count)

        # 获取 actuator 控制范围
        self.ctrl_ranges = self.model.actuator_ctrlrange.copy()
        
        # 启动后台推流服务器
        self.server_thread = threading.Thread(target=start_mjpeg_server, daemon=True)
        self.server_thread.start()
        
        # 启动仿真线程 (GUI 窗口或 Headless 流)
        sim_thread = threading.Thread(target=self.mujoco_thread, daemon=True)
        sim_thread.start()

    # --- MuJoCo 模拟线程 ---
    def mujoco_thread(self):
        global current_jpeg, running, cam_azimuth, cam_elevation, cam_distance

        has_display = bool(os.environ.get("DISPLAY"))
        use_gui = (not self.headless) and has_display

        if use_gui:
            try:
                print(f"[*] 启动 MuJoCo 原生 3D 可视化窗口 (hand: {self.hand_joint} {self.hand_type})...", flush=True)
                current_jpeg = make_placeholder_frame("MuJoCo Desktop 3D GUI Window is Active\n(Running natively on display :1)\nTo stream over HTTP, pass headless:=true")
                with mujoco.viewer.launch_passive(self.model, self.data) as viewer:
                    print("✅ MuJoCo 原生 3D 窗口已就绪！可用鼠标左键旋转视角、右键平移、滚轮缩放。", flush=True)
                    while viewer.is_running() and running:
                        self.data.ctrl[:] = self.ctrl_values
                        mujoco.mj_step(self.model, self.data)
                        viewer.sync()
                        time.sleep(0.002)
                return
            except Exception as e:
                print(f"[!] 无法启动 MuJoCo GUI 窗口 ({e})，自动切换至 Headless 模式 (Web 8081)...", flush=True)

        # Headless 模式 (Web 推流)
        try:
            renderer = mujoco.Renderer(self.model, 480, 640)
            print("MuJoCo Headless simulation running and streaming to port 8081 (http://localhost:8081/video_feed)...", flush=True)

            cam = mujoco.MjvCamera()
            mujoco.mjv_defaultFreeCamera(self.model, cam)
            opt = mujoco.MjvOption()

            while running:
                self.data.ctrl[:] = self.ctrl_values
                mujoco.mj_step(self.model, self.data)

                # 更新摄像机状态
                cam.azimuth = cam_azimuth
                cam.elevation = cam_elevation
                cam.distance = cam_distance

                # 使用自定义摄像机渲染场景
                mujoco.mjv_updateScene(self.model, self.data, opt, None, cam, mujoco.mjtCatBit.mjCAT_ALL, renderer.scene)
                pixels = renderer.render()

                img = Image.fromarray(pixels)
                buf = io.BytesIO()
                img.save(buf, format='JPEG', quality=50)
                current_jpeg = buf.getvalue()

                time.sleep(0.01)
        except Exception as e:
            print(f"[!] Headless renderer error: {e}", flush=True)

    def right_hand_cb(self, data):
        """处理右手 (Linker Hand) 控制指令"""
        if not self.dual_hands:
            self.hand_cb(data)
            return

        position = list(data.position)
        p_len = len(position)
        if p_len == 0:
            return

        try:
            if p_len == 11:
                self.ctrl_values[0:11] = position
            elif p_len == 6:
                tmp = range_to_arc_right(position, "L6")
                res = self.map_position_array(tmp, L6_JOINT_MAP)
                self.ctrl_values[0:11] = res
            elif p_len == 20 and self.retargeting_engine is not None:
                urdf_target = self.retargeting_engine.compute_urdf(position)
                if len(urdf_target) >= 11:
                    self.ctrl_values[0:11] = urdf_target[:11]
            elif p_len == self.model.nu:
                self.ctrl_values[:] = position
        except Exception as e:
            self.get_logger().error(f"Error in right_hand_cb: {e}", throttle_duration_sec=2.0)

    def left_hand_cb(self, data):
        """处理左手 (Inspire Hand) 控制指令"""
        if not self.dual_hands:
            self.hand_cb(data)
            return

        position = list(data.position)
        p_len = len(position)
        if p_len == 0:
            return

        try:
            if p_len == 12:
                self.ctrl_values[11:23] = position
            elif p_len == 6:
                # 6 个微型直线电缸行程 (0-1000) -> 映射为 12 关节角度
                angles = inspire_stroke_to_joint_angles(position)
                self.ctrl_values[11:23] = angles
            elif p_len == self.model.nu:
                self.ctrl_values[:] = position
        except Exception as e:
            self.get_logger().error(f"Error in left_hand_cb: {e}", throttle_duration_sec=2.0)

    def hand_cb(self, data):
        """
        接收控制指令的回调函数。兼容以下三种数据源:
        1. 遥测手套电机指令 (0-255 标定角度, 长度为灵巧手电机数量, 如 L6 为 6)
        2. 20 通道原始 ADC 数据 (通过 Kinematic Retargeting Engine 映射到 URDF)
        3. 直接 URDF 关节弧度 (长度与 self.model.nu 匹配)
        """
        position = list(data.position)
        p_len = len(position)
        if p_len == 0:
            return

        try:
            # 模式 1: 直接输入 URDF 关节角度 (长度等于执行器数量)
            if p_len == self.model.nu:
                self.ctrl_values[:] = position
                return

            # 模式 2: 遥控器/手套发送的电机控制角度 (0~255)
            # 例如: L6 收到 6 路控制量, L10 收到 10 路控制量
            if self.joint_map is not None and (p_len == self.motor_count or (self.hand_joint.upper() == "L6" and p_len == 6)):
                if self.hand_type == "left":
                    tmp = range_to_arc_left(position, self.hand_joint)
                else:
                    tmp = range_to_arc_right(position, self.hand_joint)
                res = self.map_position_array(tmp, self.joint_map)
                self.ctrl_values[:] = res
                return

            # 模式 3: 20 通道原始 ADC 数组 -> 运动学重定向 (当模型非 L20 时解算降维到 URDF)
            if p_len == 20 and self.retargeting_engine is not None and self.hand_joint.upper() != "L20":
                urdf_target_positions = self.retargeting_engine.compute_urdf(position)
                self.ctrl_values[:] = urdf_target_positions
                return

            # 模式 4: 其他兜底匹配
            if self.joint_map is not None:
                if self.hand_type == "left":
                    tmp = range_to_arc_left(position, self.hand_joint)
                else:
                    tmp = range_to_arc_right(position, self.hand_joint)
                res = self.map_position_array(tmp, self.joint_map)
                self.ctrl_values[:] = res
            elif self.retargeting_engine is not None and p_len == 20:
                urdf_target_positions = self.retargeting_engine.compute_urdf(position)
                self.ctrl_values[:] = urdf_target_positions
            else:
                self.get_logger().warn(
                    f"Received position length {p_len} does not match hand_joint {self.hand_joint} (expected {self.motor_count})",
                    throttle_duration_sec=2.0
                )
        except Exception as e:
            self.get_logger().error(f"Error in hand_cb: {e}", throttle_duration_sec=2.0)

    def map_position_array(self, position, joint_map):
        mapped_array = [0.0] * len(joint_map)
        for target_idx, source_idx in joint_map.items():
            if source_idx < len(position):
                mapped_array[target_idx] = position[source_idx]
        return mapped_array

def main(args=None):
    global running
    rclpy.init(args=args)
    node = MujocoNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        running = False
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
