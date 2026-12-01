#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Inspired 灵巧手 遥操控制程序 (UDP 网络直连模式)
下位机固件: STM32G431RBT6 (Wireless20ADCv2 / ESP8266 Wi-Fi)
通信协议: UDP 监听 @ 8080 端口, 52 字节定长工业级二进制遥测帧 (CRC16/CCITT 校验)

ADC 通道物理拓扑映射 (每指4通道: 侧摆/MCP/PIP/DIP):
  - 大拇指 (Finger 1): ADC[0]=侧摆(Yaw), ADC[1]=根关节(MCP), ADC[2]=中关节(PIP), ADC[3]=末关节(DIP)
  - 食  指 (Finger 2): ADC[4]=侧摆(Yaw), ADC[5]=根关节(MCP), ADC[6]=中关节(PIP), ADC[7]=末关节(DIP)
  - 中  指 (Finger 3): ADC[8]=侧摆(Yaw), ADC[9]=根关节(MCP), ADC[10]=中关节(PIP), ADC[11]=末关节(DIP)
  - 无名指 (Finger 4): ADC[12]=侧摆(Yaw), ADC[13]=根关节(MCP), ADC[14]=中关节(PIP), ADC[15]=末关节(DIP)
  - 小拇指 (Finger 5): ADC[16]=侧摆(Yaw), ADC[17]=根关节(MCP), ADC[18]=中关节(PIP), ADC[19]=末关节(DIP)

Inspired 灵巧手 6 电缸映射 (0-1000 行程):
  - 电缸 1: 小指根关节 -> ADC[17]
  - 电缸 2: 无名指根关节 -> ADC[13]
  - 电缸 3: 中指根关节 -> ADC[9]
  - 电缸 4: 食指根关节 -> ADC[5]
  - 电缸 5: 拇指根关节弯曲 -> ADC[1]
  - 电缸 6: 拇指侧摆 -> ADC[0]
"""

import time
import struct
import json
import os
import sys
import threading
import argparse
import socket
import serial
import serial.tools.list_ports

# ===================== 【默认配置参数】 =====================
DEFAULT_UDP_HOST = '0.0.0.0'
DEFAULT_UDP_PORT = 8080
FRAME_HEADER = b"\x55\xAA"       # 帧头: 0x55, 0xAA (STM32 端 header[0]=0x55, header[1]=0xAA)
FRAME_LENGTH = 52                # 工业级遥测帧定长 52 字节 (SensorPacket_t)
ADC_COUNT = 20                   # 20 路采集通道
CALIB_FILE = "hand_calibration_udp.json"
CALIB_FILE_BACKUP = "hand_calibration.json"

# 全局共享状态
adc_values = [0.0] * ADC_COUNT
running = True
latest_packet_time = 0.0
current_latency = 0.0
current_dev_id = 1
current_seq = 0
valid_frame_count = 0
crc_error_count = 0

# ===================== 【Inspired 灵巧手配置】 =====================
BAUDRATE_HAND = 115200
# 寄存器地址
regdict = {
    'speedSet': 1522,
    'forceSet': 1498,
    'angleSet': 1486
}

# Inspired 灵巧手 6 电缸映射: [小指, 无名指, 中指, 食指, 拇指屈伸, 拇指侧摆]
HAND_MAP = [17, 13, 9, 5, 1, 0]

# 死区门限：目标角度变化小于该阈值(0-1000)不产生新动作，消除底噪颤动与自发爬行
DEADZONE = 6

def choose_serial_port(prompt_msg):
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        print(f"❌ 未检测到可用串口！无法连接{prompt_msg}")
        return None
    print(f"\n==== 可用串口 ({prompt_msg}) ====")
    for i, p in enumerate(ports):
        print(f"{i}: {p.device} - {p.description}")
    while True:
        try:
            user_input = input(f"请选择 {prompt_msg} 串口序号(数字): ").strip()
            if not user_input: continue
            idx = int(user_input)
            if 0 <= idx < len(ports): return ports[idx].device
            else: print("❌ 序号超出范围，请重新输入。")
        except ValueError:
            print("❌ 输入无效，请输入数字。")
        except KeyboardInterrupt:
            return None

# ===================== 校验工具函数 =====================
def calc_crc16_bytestream(data: bytes) -> int:
    """
    计算 CRC-16/CCITT 校验值 (多项式 0x1021，初始值 0x0000)
    入参 data 为字节流 (bytes 或 bytearray)
    与 STM32 端的 CRC16_CCITT_ByteStream() 算法保持一致
    """
    crc = 0x0000
    for b in data:
        crc ^= (b << 8)
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc

# ===================== 手套 UDP 接收线程 =====================
def udp_adc_thread(host, port):
    global adc_values, running, latest_packet_time, current_latency
    global current_dev_id, current_seq, valid_frame_count, crc_error_count
    
    stm32_base_time = None
    ubuntu_base_time = None
    
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            s.bind((host, port))
            print(f"\n[*] UDP 服务器已启动，正在监听本机端口 {port}，等待手套数据...")
            s.settimeout(1.0)
            
            buffer = b''
            total_bytes_received = 0
            
            while running:
                try:
                    data, addr = s.recvfrom(1024)
                    if not data:
                        continue
                    
                    buffer += data
                    total_bytes_received += len(data)
                    
                    # 定长滑窗切帧与解析
                    while len(buffer) >= FRAME_LENGTH:
                        header_idx = buffer.find(FRAME_HEADER)
                        
                        # 缓冲区中无帧头：保留最后 1 字节（防止半个 0x55 被截断）
                        if header_idx == -1:
                            buffer = buffer[-1:] if buffer.endswith(b"\x55") else b""
                            break
                            
                        # 丢弃帧头前的脏数据
                        if header_idx > 0:
                            buffer = buffer[header_idx:]
                            
                        # 检查剩余数据是否足够一整帧
                        if len(buffer) < FRAME_LENGTH:
                            break
                            
                        # 提取候选帧（52 字节）
                        frame_candidate = buffer[:FRAME_LENGTH]
                        
                        # 计算前 50 字节的 CRC16 校验值
                        calculated_crc = calc_crc16_bytestream(frame_candidate[:50])
                        recv_crc = struct.unpack('<H', frame_candidate[50:52])[0]
                        
                        if calculated_crc == recv_crc:
                            # 校验通过：整帧合法，切除已处理的 52 字节
                            buffer = buffer[FRAME_LENGTH:]
                            valid_frame_count += 1
                            
                            # 原生结构体解包: 
                            # dev_id(uint16), frame_seq(uint16), timestamp_ms(uint32), 20路ADC(20*uint16)
                            dev_id, frame_seq, timestamp_ms = struct.unpack('<HHI', frame_candidate[2:10])
                            adc_raw = struct.unpack('<20H', frame_candidate[10:50])
                            
                            current_dev_id = dev_id
                            current_seq = frame_seq
                            adc_values = [float(v) for v in adc_raw]
                            
                            current_time = time.time()
                            latest_packet_time = current_time
                            
                            # 计算相对延时并消除长周期时钟漂移 (32位原生时间戳 49.7天不回绕)
                            if stm32_base_time is None or timestamp_ms < stm32_base_time:
                                stm32_base_time = timestamp_ms
                                ubuntu_base_time = current_time
                                current_latency = 0.0
                            else:
                                expected_time = ubuntu_base_time + (timestamp_ms - stm32_base_time) / 1000.0
                                drift = current_time - expected_time
                                
                                # 若单片机复位或跳变大于 2 秒，重设基准
                                if abs(drift) > 2.0:
                                    stm32_base_time = timestamp_ms
                                    ubuntu_base_time = current_time
                                    current_latency = 0.0
                                else:
                                    # 缓慢跟踪并抵消晶振温漂
                                    ubuntu_base_time += drift * 0.001
                                    current_latency = drift * 1000.0
                        else:
                            # CRC 校验失败：跳过假帧头 (2 字节)，滑动重同步
                            crc_error_count += 1
                            buffer = buffer[len(FRAME_HEADER):]
                            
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
    print("\n" + "="*50)
    print("进入遥操手套物理标定模式 (UDP 模式)")
    print("="*50)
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
            thumb_str = f"拇指[侧:{vals[0]:4d} 根:{vals[1]:4d} 中:{vals[2]:4d} 末:{vals[3]:4d}]"
            other_str = f"根关节[食:{vals[5]:4d} 中:{vals[9]:4d} 无:{vals[13]:4d} 小:{vals[17]:4d}]"
            sys.stdout.write(f"\r⏳ {thumb_str} | {other_str}   ")
            sys.stdout.flush()
            time.sleep(0.05)
            
        print("\n✅ 收到指令！正在记录稳定平均值...")
        return get_averaged_adc()
    
    val_straight = wait_and_capture_global("[动作 1/4]：请将手掌【完全摊平，手指自然向前伸直】保持稳定")
    print("✅ 伸直基准采集完成！")
    val_fist     = wait_and_capture_global("[动作 2/4]：请【全力握紧拳头】并保持稳定")
    print("✅ 握拳极值采集完成！")
    val_yaw_in   = wait_and_capture_global("[动作 3/4]：请摊平手掌，【五指极力并拢交叉 / 向内收】保持稳定 (侧摆极值: 内收)")
    print("✅ 侧摆内收采集完成！")
    val_yaw_out  = wait_and_capture_global("[动作 4/4]：请摊平手掌，【五指极力张开 / 向外展】保持稳定 (侧摆极值: 外展)")
    print("✅ 侧摆外展采集完成！")

    calib_min = [0.0] * ADC_COUNT
    calib_max = [0.0] * ADC_COUNT

    for i in range(ADC_COUNT):
        if i % 4 == 0:
            calib_min[i] = val_yaw_in[i]   
            calib_max[i] = val_yaw_out[i]  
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
    print(f"\n🎉 全局标定成功！数据已保存至 {CALIB_FILE}")
    return calib_data

def perform_thumb_calibration(existing_calib):
    if existing_calib is None or "calib_min" not in existing_calib:
        print("⚠️ 尚未找到历史全局标定，将创建初始配置...")
        existing_calib = {
            "calib_min": [0.0]*ADC_COUNT, "calib_max": [0.0]*ADC_COUNT, "calib_straight": [0.0]*ADC_COUNT
        }
    print("\n" + "="*50)
    print("🔍 进入【大拇指专属】精细标定模式 (ADC 0~3)")
    print("="*50)
    time.sleep(0.5)

    def wait_and_capture(action_name):
        print(f"\n👉 准备【{action_name}】...")
        print("💡 姿势摆好后，请按【回车键】锁定当前数据...")
        enter_pressed = threading.Event()
        def wait_for_enter():
            input()  
            enter_pressed.set()  
        t = threading.Thread(target=wait_for_enter, daemon=True)
        t.start()
        
        while not enter_pressed.is_set():
            sys.stdout.write(
                f"\r⏳ 实时观测中 -> 侧摆(ADC 0): {int(adc_values[0]):4d} | "
                f"根关节(ADC 1): {int(adc_values[1]):4d} | "
                f"中关节(ADC 2): {int(adc_values[2]):4d} | "
                f"末关节(ADC 3): {int(adc_values[3]):4d}    "
            )
            sys.stdout.flush()
            time.sleep(0.05) 
            
        print("\n✅ 收到指令！正在记录稳定平均值...")
        final_vals = get_averaged_adc(samples=20)
        print(
            f"🎯 最终锁定数值 -> 侧摆(ADC 0): {final_vals[0]:.1f} | "
            f"根关节(ADC 1): {final_vals[1]:.1f} | "
            f"中关节(ADC 2): {final_vals[2]:.1f} | "
            f"末关节(ADC 3): {final_vals[3]:.1f}"
        )
        return final_vals

    val_straight = wait_and_capture("大拇指完全摊平伸直 (基准)")
    val_fist     = wait_and_capture("大拇指极力往下弯曲 (屈伸极限)")
    val_yaw_in   = wait_and_capture("大拇指极力内收/向掌心贴合 (侧摆极值1: 内收)")
    val_yaw_out  = wait_and_capture("大拇指极力外展/向外张开 (侧摆极值2: 外展)")

    if "calib_straight" not in existing_calib:
        existing_calib["calib_straight"] = [0.0] * ADC_COUNT

    for i in range(4):
        existing_calib["calib_straight"][i] = val_straight[i]
        
    for i in [1, 2, 3]:
        existing_calib["calib_min"][i] = val_straight[i]
        existing_calib["calib_max"][i] = val_fist[i]
        
    existing_calib["calib_min"][0] = val_yaw_in[0]
    existing_calib["calib_max"][0] = val_yaw_out[0]

    with open(CALIB_FILE, 'w') as f:
        json.dump(existing_calib, f, indent=4)
    print(f"\n🎉 大拇指专属标定完成！最新参数已更新至 {CALIB_FILE}")
    return existing_calib

# ===================== 灵巧手控制相关函数 =====================
def open_hand_serial(port):
    try:
        ser = serial.Serial(port=port, baudrate=BAUDRATE_HAND, timeout=0.1)
        print(f"✅ 灵巧手串口已连接: {port}")
        return ser
    except Exception as e:
        print(f"❌ 灵巧手连接失败: {e}")
        return None

def writeRegister(ser, id, add, num, val):
    bytes_data = [0xEB, 0x90, id, num + 3, 0x12, add & 0xFF, (add >> 8) & 0xFF]
    for i in range(num):
        bytes_data.append(val[i])
    checksum = sum(bytes_data[2:]) & 0xFF
    bytes_data.append(checksum)
    
    if ser and ser.is_open:
        ser.write(bytes_data)
        time.sleep(0.01)
        ser.read_all()

def write6(ser, id, cmd_str, val):
    if cmd_str in ['angleSet', 'forceSet', 'speedSet']:
        val_reg = []
        for i in range(6):
            v = int(val[i])
            val_reg.append(v & 0xFF)
            val_reg.append((v >> 8) & 0xFF)
        writeRegister(ser, id, regdict[cmd_str], 12, val_reg)

def compute_raw_angle(adc_val, c_min, c_max):
    """根据标定极值安全计算电缸目标行程 (0-1000)"""
    span = c_max - c_min
    if abs(span) < 20.0:
        return 0.0
    min_adc, max_adc = min(c_min, c_max), max(c_min, c_max)
    clamped_adc = max(min_adc, min(adc_val, max_adc))
    percentage = (clamped_adc - c_min) / span
    percentage = max(0.0, min(1.0, percentage))
    return percentage * 1000.0

# ===================== 主函数 =====================
def main():
    global running

    parser = argparse.ArgumentParser(description="Inspired 灵巧手 遥操控制程序 (UDP 网络直连模式)")
    parser.add_argument('--port', type=int, default=DEFAULT_UDP_PORT, help=f"UDP 监听端口 (默认: {DEFAULT_UDP_PORT})")
    parsed_args, remaining_args = parser.parse_known_args()

    print("==========================================================")
    print("      Inspired 灵巧手 遥操控制程序 (UDP 网络直连模式)")
    print(f"      监听端口: {parsed_args.port} | 协议: 52 字节标准帧 (0x55 0xAA)")
    print("==========================================================")
    
    # 1. 串口选择 (灵巧手)
    hand_port = choose_serial_port("Inspired灵巧手")
    if not hand_port: sys.exit(1)

    # 2. 启动 UDP 接收线程
    net_thread = threading.Thread(target=udp_adc_thread, args=(DEFAULT_UDP_HOST, parsed_args.port), daemon=True)
    net_thread.start()

    # 3. 标定参数管理
    print("\n" + "-"*48)
    print("请选择操作模式：")
    print("  [C]     全局标定：重新标定整只手套所有通道")
    print("  [T]     拇指标定：单独重新标定大拇指 (ADC 0~3)")
    print("  [Enter] 直接启动：使用历史标定参数开始控制")
    print("-"*48)
    
    existing_calib = None
    calib_path = CALIB_FILE if os.path.exists(CALIB_FILE) else CALIB_FILE_BACKUP
    if os.path.exists(calib_path):
        try:
            with open(calib_path, 'r') as f:
                existing_calib = json.load(f)
        except Exception as e:
            print(f"⚠️ 读取历史标定文件失败: {e}")

    if not existing_calib:
        print("⚠️ 未找到标定文件，自动进入全局标定模式...")
        calib_data = perform_calibration()
    else:
        try:
            choice = input("您的选择 (c/t/回车): ").strip().lower()
            if choice == 'c':
                calib_data = perform_calibration()
            elif choice == 't':
                calib_data = perform_thumb_calibration(existing_calib)
            else:
                print(f"🔄 正在加载历史标定参数 ({calib_path})...")
                calib_data = existing_calib
        except KeyboardInterrupt:
            running = False
            sys.exit(0)

    # 4. 连接灵巧手并初始化
    hand_ser = open_hand_serial(hand_port)
    if not hand_ser:
        running = False
        sys.exit(1)

    print("\n初始化灵巧手参数 (速度/力度)...")
    write6(hand_ser, 1, 'speedSet', [1000, 1000, 1000, 1000, 1000, 1000])
    time.sleep(0.3)
    write6(hand_ser, 1, 'forceSet', [300, 300, 300, 300, 300, 300]) # 300是相对安全的抓握力阈值
    time.sleep(0.3)

    calib_min = calib_data["calib_min"]
    calib_max = calib_data["calib_max"]

    # 5. 等待 UDP 手套数据就绪
    print("⏳ 正在等待 UDP 手套数据流就绪...")
    t_wait = time.time()
    while valid_frame_count < 5 and time.time() - t_wait < 5.0:
        time.sleep(0.05)

    if valid_frame_count == 0:
        print("⚠️ 警告: 尚未接收到 UDP 手套数据，请检查 Wi-Fi 连接或端口号！")
    else:
        hand_tag = "左手" if current_dev_id == 1 else ("右手" if current_dev_id == 2 else f"ID:{current_dev_id}")
        print(f"✅ UDP 手套数据就绪 (设备: {hand_tag}, 接收帧数: {valid_frame_count})")

    # 6. 用手套当前实际姿态预置 EMA 初始值，防止冷启动从 0 爬行突变
    init_angles = [0] * 6
    for i in range(6):
        adc_idx = HAND_MAP[i]
        angle = compute_raw_angle(adc_values[adc_idx], calib_min[adc_idx], calib_max[adc_idx])
        init_angles[i] = int(angle)
    
    ema_angles = [float(v) for v in init_angles]
    last_sent_angles = list(init_angles)

    write6(hand_ser, 1, 'angleSet', last_sent_angles)
    time.sleep(0.2)

    print("\n🚀 开始实时遥操同步 (按 Ctrl+C 退出)...")

    ema_alpha = 0.35 # 滤波平滑系数
    last_send_time = time.time()

    try:
        while running:
            loop_start = time.time()
            target_angles = [0] * 6
            
            # 读取 6 个对应的手套数据通道
            for i in range(6):
                adc_idx = HAND_MAP[i]
                current_adc = adc_values[adc_idx]
                c_min = calib_min[adc_idx]
                c_max = calib_max[adc_idx]

                raw_angle = compute_raw_angle(current_adc, c_min, c_max)
                ema_angles[i] = ema_alpha * raw_angle + (1.0 - ema_alpha) * ema_angles[i]
                target_angles[i] = max(0, min(1000, int(round(ema_angles[i]))))

            # 死区与变化量检测：判断是否有电缸的角度变化超过了 DEADZONE
            need_send = False
            for i in range(6):
                if abs(target_angles[i] - last_sent_angles[i]) >= DEADZONE:
                    need_send = True
                    break
            
            # 心跳保活：如果超过 500ms 没有下发任何指令，强制下发一次维持连接
            if time.time() - last_send_time > 0.5:
                need_send = True

            serial_delay = 0.0
            if need_send:
                write_start = time.time()
                write6(hand_ser, 1, 'angleSet', target_angles)
                write_end = time.time()
                serial_delay = (write_end - write_start) * 1000
                last_sent_angles = list(target_angles)
                last_send_time = time.time()
            
            # 控制频率 (~40Hz)
            time.sleep(0.02)
            
            loop_end = time.time()
            total_loop_delay = (loop_end - loop_start) * 1000
            
            # 状态指示
            hand_tag = "左手" if current_dev_id == 1 else ("右手" if current_dev_id == 2 else f"ID:{current_dev_id}")
            conn_status = "🟢" if (time.time() - latest_packet_time < 0.3) else "🔴断开"

            sys.stdout.write(
                f"\r🖐️ [{hand_tag} #{current_seq:05d}] 映射: 1:{last_sent_angles[0]:4d}|2:{last_sent_angles[1]:4d}|3:{last_sent_angles[2]:4d}|"
                f"4:{last_sent_angles[3]:4d}|5:{last_sent_angles[4]:4d}|6:{last_sent_angles[5]:4d} {conn_status} "
                f"| 延时:{current_latency:+5.1f}ms | 下发:{serial_delay:4.1f}ms | 循环:{total_loop_delay:4.1f}ms   "
            )
            sys.stdout.flush()
            
    except KeyboardInterrupt:
        print("\n🛑 收到退出指令。")
    finally:
        running = False
        print("保持当前动作，断开连接...")
        if hand_ser and hand_ser.is_open:
            hand_ser.close()
        sys.exit(0)

if __name__ == '__main__':
    main()
