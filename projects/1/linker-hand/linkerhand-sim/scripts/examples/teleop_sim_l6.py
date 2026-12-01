#!/usr/bin/env python3
import time
import struct
import json
import os
import sys
import threading
import socket

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Header
from builtin_interfaces.msg import Time

# ===================== 【手套核心配置 (UDP非透传模式)】 =====================
HOST = '0.0.0.0'
PORT = 8080
FRAME_HEADER = b"\xAA\x55"
FRAME_LENGTH = 52  # 新版非透传帧总长 52 字节
ADC_COUNT = 20
CALIB_FILE = "hand_calibration_udp_l6.json" # 为仿真单独存一个标定文件

adc_values = [0.0] * ADC_COUNT
running = True
latest_packet_time = 0.0
current_latency = 0.0

# ===================== 【灵巧手型号配置: L6 (Mujoco)】 =====================
# 仿真节点的日志显示，实际上 L6 的 URDF 模型包含 11 个驱动关节。
# 您的实体手套有 20 路独立 ADC (每指 4 路: 侧摆、根关节、中关节、末关节)
# 我们将这 11 个仿真关节，精准映射到您手套对应的真实独立关节传感器上：
# [大拇指] 横摆:ADC 0, 根部:ADC 1, 中/末:ADC 2
# [食指] 根部:ADC 5, 中/末:ADC 6
# [中指] 根部:ADC 9, 中/末:ADC 10
# [无名指] 根部:ADC 13, 中/末:ADC 14
# [小指] 根部:ADC 17, 中/末:ADC 18
HAND_MAP = [0, 1, 5, 9, 13, 17, 10, 13, 14, 17, 18] 
JOINT_NAMES = [
    "thumb_cmc_yaw", "thumb_cmc_pitch", "thumb_ip",
    "index_mcp_pitch", "index_dip",
    "middle_mcp_pitch", "middle_dip",
    "ring_mcp_pitch", "ring_dip",
    "pinky_mcp_pitch", "pinky_dip"
]

# ===================== 手套UDP接收线程 =====================
def udp_adc_thread():
    global adc_values, running
    
    stm32_base_time = None
    ubuntu_base_time = None
    
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            s.bind((HOST, PORT))
            print(f"\n[*] UDP 服务器已启动 (非透传模式)，正在监听本机端口 {PORT}，等待手套数据...")
            s.settimeout(1.0)
            
            buffer = b''
            while running:
                try:
                    data, addr = s.recvfrom(1024)
                    if not data:
                        continue
                    
                    buffer += data
                    while len(buffer) >= FRAME_LENGTH:
                        if buffer.startswith(FRAME_HEADER):
                            frame = buffer[:FRAME_LENGTH]
                            buffer = buffer[FRAME_LENGTH:]
                            
                            # 解析新版非透传帧格式 (26 个 uint16)
                            data_tuple = struct.unpack('<26H', frame)
                            # timestamp 是 data_tuple[3] (低16位) 和 data_tuple[4] (高16位)
                            timestamp_ms = data_tuple[3] | (data_tuple[4] << 16)
                            adc_raw = data_tuple[5:25]
                            
                            adc_values = [float(v) for v in adc_raw]
                            
                            global latest_packet_time
                            current_time = time.time()
                            latest_packet_time = current_time
                            
                            # 计算相对延时 (Jitter)
                            if stm32_base_time is None:
                                stm32_base_time = timestamp_ms
                                ubuntu_base_time = current_time
                            else:
                                expected_time = ubuntu_base_time + (timestamp_ms - stm32_base_time) / 1000.0
                                latency = (current_time - expected_time) * 1000.0
                                global current_latency
                                current_latency = latency

                        else:
                            buffer = buffer[1:]
                except socket.timeout:
                    continue
                except ConnectionResetError:
                    continue
    except Exception as e:
        print(f"\n❌ UDP 服务器异常: {e}")
        running = False

# ===================== 标定相关函数 =====================
def get_averaged_adc(samples=50, delay=0.01):
    avg_vals = [0.0] * ADC_COUNT
    for _ in range(samples):
        for i in range(ADC_COUNT):
            avg_vals[i] += adc_values[i]
        time.sleep(delay)
    return [round(v / samples, 2) for v in avg_vals]

def perform_calibration():
    print("\n" + "="*40)
    print("进入遥操手套物理标定模式 (UDP)")
    print("="*40)
    time.sleep(1)

    def wait_and_capture_global(action_name):
        print(f"\n👉 {action_name}...")
        print("💡 姿势摆好后，请按【回车键】锁定当前数据并采集...")
        enter_pressed = threading.Event()
        def wait_for_enter():
            input()  
            enter_pressed.set()  
        t = threading.Thread(target=wait_for_enter, daemon=True)
        t.start()
        
        while not enter_pressed.is_set():
            vals = [int(v) for v in adc_values]
            part1 = " ".join([f"{vals[i]:4d}" for i in range(10)])
            part2 = " ".join([f"{vals[i]:4d}" for i in range(10, 20)])
            sys.stdout.write(f"\r⏳ [0-9]: {part1} | [10-19]: {part2}    ")
            sys.stdout.flush()
            time.sleep(0.05)
            
        print("\n✅ 收到指令！正在记录稳定平均值...")
        return get_averaged_adc()
    
    val_straight = wait_and_capture_global("[动作 1/4]：请将手掌【完全摊平，手指自然向前】保持稳定")
    print("✅ 伸直基准采集完成！")
    val_fist = wait_and_capture_global("[动作 2/4]：请【全力握紧拳头】并保持稳定")
    print("✅ 握拳极值采集完成！")
    val_yaw_left = wait_and_capture_global("[动作 3/4]：请摊平手掌，【五指极力并拢交叉 / 向内收】保持稳定 (大拇指侧摆极值1)")
    print("✅ 侧摆内收采集完成！")
    val_yaw_right = wait_and_capture_global("[动作 4/4]：请摊平手掌，【五指极力张开 / 向外展】保持稳定 (大拇指侧摆极值2)")
    print("✅ 侧摆外展采集完成！")

    calib_min = [0.0] * ADC_COUNT
    calib_max = [0.0] * ADC_COUNT

    for i in range(ADC_COUNT):
        if i % 4 == 0:
            calib_min[i] = val_yaw_left[i]   
            calib_max[i] = val_yaw_right[i]  
        else:
            calib_min[i] = val_straight[i]   
            calib_max[i] = val_fist[i]       

    calib_data = {
        "calib_min": calib_min,
        "calib_max": calib_max,
        "calib_straight": val_straight  
    }
    with open(CALIB_FILE, 'w') as f:
        json.dump(calib_data, f, indent=4)
    print(f"\n🎉 完美标定成功！数据已保存至 {CALIB_FILE}")
    return calib_data

# ===================== ROS2 节点类 =====================
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

class TeleopGloveNode(Node):
    def __init__(self, calib_data):
        super().__init__('teleop_sim_l6')
        
        # 修复 QoS：由于 MuJoCo 仿真使用的是 RELIABLE (深度一般为10)，必须修改为对应的 QoS
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        # 仿真通常监听左手或右手命令
        self.pub = self.create_publisher(JointState, '/cb_left_hand_control_cmd', qos_profile)
        self.pub_right = self.create_publisher(JointState, '/cb_right_hand_control_cmd', qos_profile)
        
        self.calib_min = calib_data["calib_min"]
        self.calib_max = calib_data["calib_max"]
        
        num_joints = len(HAND_MAP)
        self.ema_angles = [0.0] * num_joints
        self.ema_alpha = 0.8 # 滤波平滑系数
        self.last_published_angles = [0] * num_joints
        
        # 20Hz 发送频率 (仿真中为了流畅可以稍微调高，比如 30Hz)
        self.timer = self.create_timer(1.0 / 30.0, self.timer_callback)
        self.get_logger().info('🚀 开始 L6 仿真遥操同步 (按 Ctrl+C 退出)...')

    def timer_callback(self):
        global running
        if not running:
            return
            
        num_joints = len(HAND_MAP)
        target_angles = [0] * num_joints
        
        for i in range(num_joints):
            adc_idx = HAND_MAP[i]
            current_adc = adc_values[adc_idx]
            
            c_min = self.calib_min[adc_idx]
            c_max = self.calib_max[adc_idx]
            
            if abs(c_max - c_min) < 10.0:
                percentage = 0.0
            else:
                min_adc, max_adc = min(c_min, c_max), max(c_min, c_max)
                clamped_adc = max(min_adc, min(current_adc, max_adc))
                percentage = (clamped_adc - c_min) / (c_max - c_min)
            
            # 仿真中 L6 关节的角度可能不是简单的 0-255，而是弧度（Radian）!
            # 但灵心巧手的接口为了统一，依然接受 0-255，仿真底层会自动转换。
            angle = percentage * 255.0
            self.ema_angles[i] = self.ema_alpha * angle + (1.0 - self.ema_alpha) * self.ema_angles[i]
            
            target_angles[i] = int(self.ema_angles[i])
            target_angles[i] = max(0, min(255, target_angles[i]))
        
        self.last_published_angles = target_angles.copy()
        
        global current_latency
        output_str = " | ".join([f"{val:3d}" for val in target_angles])
        sys.stdout.write(f"\r🖐️ L6 仿真映射(0-255) -> [{output_str}] | 网络延时: {current_latency:+6.1f} ms   ")
        sys.stdout.flush()
        
        # 构建 JointState 消息
        joint_state = JointState()
        joint_state.header = Header()
        global latest_packet_time
        if latest_packet_time > 0:
            joint_state.header.stamp = Time(sec=int(latest_packet_time), nanosec=int((latest_packet_time - int(latest_packet_time)) * 1e9))
        else:
            now = self.get_clock().now()
            joint_state.header.stamp = Time(sec=int(now.nanoseconds // 1e9), nanosec=int(now.nanoseconds % 1e9))
        
        # 给定位姿 (转化为 float 列表)
        joint_state.position = [float(v) for v in target_angles]
        # 根据 L6 URDF 的真实 joint 名字
        joint_state.name = JOINT_NAMES
        joint_state.velocity = [0.0] * len(target_angles)
        joint_state.effort = [0.0] * len(target_angles)
        
        # 考虑到不知道仿真是加载左手还是右手，干脆两个 Topic 一起发送
        self.pub.publish(joint_state)
        self.pub_right.publish(joint_state)

# ===================== 主函数 =====================
def main(args=None):
    global running

    print("=== Linker Hand L6 仿真遥操控制程序 (UDP) ===")
    
    # 1. 启动 UDP 接收线程
    net_thread = threading.Thread(target=udp_adc_thread, daemon=True)
    net_thread.start()
    time.sleep(0.5)

    # 2. 标定
    print("\n" + "-"*45)
    print("请选择操作模式：")
    print("[C] 全局标定：重新标定整只手套")
    print("[Enter] 直接启动：开始控制 (使用历史标定参数)")
    
    existing_calib = None
    if os.path.exists(CALIB_FILE):
        with open(CALIB_FILE, 'r') as f:
            existing_calib = json.load(f)

    if not existing_calib:
        print("⚠️ 未找到标定文件，自动进入全局标定模式...")
        calib_data = perform_calibration()
    else:
        try:
            choice = input("您的选择 (c/回车): ").strip().lower()
            if choice == 'c':
                calib_data = perform_calibration()
            else:
                print(f"🔄 正在加载历史标定参数 ({CALIB_FILE})...")
                calib_data = existing_calib
        except KeyboardInterrupt:
            running = False
            sys.exit(1)

    # 3. 初始化并运行 ROS2 节点
    rclpy.init(args=args)
    teleop_node = TeleopGloveNode(calib_data)

    try:
        rclpy.spin(teleop_node)
    except KeyboardInterrupt:
        print("\n🛑 收到退出指令。")
    finally:
        running = False
        print("保持当前动作，断开连接...")
        teleop_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        sys.exit(0)

if __name__ == '__main__':
    main()
