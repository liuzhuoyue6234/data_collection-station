#!/usr/bin/env python3
import time
import serial
import serial.tools.list_ports
import struct
import json
import os
import sys
import threading

# ===================== 【手套核心配置 (对齐下位机 main.c 52 字节标准遥测帧)】 =====================
BAUDRATE_GLOVE = 115200
FRAME_HEADER = b"\x55\xAA"   # 帧头: 0x55, 0xAA (网络物理序: 0x55先发, 0xAA后发)
FRAME_LENGTH = 52            # 工业级 52 字节定长帧 (sizeof(SensorPacket_t))
ADC_COUNT = 20
CALIB_FILE = "hand_calibration.json"

adc_values = [0.0] * ADC_COUNT
running = True
glove_rx_count = 0
glove_crc_err_count = 0
glove_dev_id = 0
glove_frame_seq = 0
glove_timestamp_ms = 0
last_eskin_msg = "Wait..."
glove_write_lock = threading.Lock()

# CRC16-CCITT 查表预计算 (多项式 0x1021, 初始值 0x0000, 对应 main.c 中的 CRC16_CCITT_ByteStream)
CRC16_TABLE = []
for i in range(256):
    curr = i << 8
    for _ in range(8):
        if curr & 0x8000:
            curr = ((curr << 1) ^ 0x1021) & 0xFFFF
        else:
            curr = (curr << 1) & 0xFFFF
    CRC16_TABLE.append(curr)

def crc16_ccitt(data: bytes) -> int:
    """计算字节流的 CRC16-CCITT 校验码 (与 STM32 main.c 完全一致)"""
    crc = 0x0000
    for byte in data:
        crc = ((crc << 8) & 0xFFFF) ^ CRC16_TABLE[(crc >> 8) ^ byte]
    return crc

# ===================== 【灵巧手配置】 =====================
BAUDRATE_HAND = 115200
# 寄存器地址
regdict = {
    'speedSet': 1522,
    'forceSet': 1498,
    'angleSet': 1486
}

# 假设 Inspired 灵巧手的 6 个电缸对应： [电缸1, 电缸2, 电缸3, 电缸4, 电缸5, 电缸6]
HAND_MAP = [17, 13, 9, 5, 1, 0]

# ===================== 【电子皮肤/力反馈配置】 =====================
BAUDRATE_ESKIN = 115200
POLL_FRAMES = {
    1: bytes.fromhex("AA 55 01 01 00 00 01 00 D0 D2"),
    2: bytes.fromhex("AA 55 02 01 00 00 01 00 30 1C"),
    3: bytes.fromhex("AA 55 03 01 00 00 01 00 90 59"),
    4: bytes.fromhex("AA 55 04 01 00 00 01 00 D1 91"),
    5: bytes.fromhex("AA 55 05 01 00 00 01 00 71 D4"),
}
ESKIN_INITIAL_ANGLE = [108, 96, 100, 102, 104]  # 初始角度值

# ===================== 串口选择函数 =====================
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

# ===================== 手套读取线程 =====================
def serial_adc_thread(ser):
    global adc_values, running, glove_rx_count, glove_crc_err_count
    global glove_dev_id, glove_frame_seq, glove_timestamp_ms
    try:
        print(f"✅ 手套串口已连接，正在后台采集数据...\n")
        buffer = b""
        while running:
            data = ser.read(1024)
            if data:
                buffer += data
                while True:
                    # 1. 优先检测 52 字节工业级标准帧 (main.c: 0x55 0xAA)
                    if buffer.startswith(FRAME_HEADER):
                        if len(buffer) < FRAME_LENGTH:
                            break  # 帧数据尚未接收完整，跳出等待后续数据
                        
                        frame = buffer[:FRAME_LENGTH]
                        recv_crc = struct.unpack('<H', frame[50:52])[0]
                        calc_crc = crc16_ccitt(frame[:50])
                        
                        if recv_crc == calc_crc:
                            # CRC16 校验通过，解析设备ID、帧序号、时间戳与20路ADC
                            glove_dev_id, glove_frame_seq, glove_timestamp_ms = struct.unpack('<HHI', frame[2:10])
                            adc_raw = struct.unpack('<20H', frame[10:50])
                            adc_values = [float(v) for v in adc_raw]
                            glove_rx_count += 1
                            buffer = buffer[FRAME_LENGTH:]
                            continue
                        else:
                            # CRC 校验失败，滑移1字节重新寻头
                            glove_crc_err_count += 1
                            buffer = buffer[1:]
                            continue

                    # 2. 兼容旧版 48 字节帧 (0xAA 0x55)
                    if buffer.startswith(b"\xAA\x55") and len(buffer) >= 48:
                        frame = buffer[:48]
                        words = struct.unpack('<24H', frame)
                        adc_values = [float(v) for v in words[3:23]]
                        glove_rx_count += 1
                        buffer = buffer[48:]
                        continue

                    # 3. 快速跳过无效杂散字节至下一个潜在帧头
                    pos_v2 = buffer.find(FRAME_HEADER)
                    pos_v1 = buffer.find(b"\xAA\x55")
                    candidates = [p for p in (pos_v2, pos_v1) if p >= 0]
                    if candidates:
                        buffer = buffer[min(candidates):]
                    else:
                        buffer = buffer[-1:] if (buffer.endswith(b"\x55") or buffer.endswith(b"\xAA")) else b""
                        break

            time.sleep(0.001)
    except Exception as e:
        print(f"\n❌ 手套串口异常停止: {e}")
        running = False

# ===================== 电子皮肤轮询与力反馈发送线程 =====================
def eskin_polling_thread(rs485_port, ser_uart):
    global running, last_eskin_msg
    try:
        ser_485 = serial.Serial(rs485_port, BAUDRATE_ESKIN, timeout=0.1)
        print(f"✅ 电子皮肤 RS485 ({rs485_port}) 已连接，开始后台轮询采集...")
        
        while running:
            board_angles = []
            for board_id, frame in POLL_FRAMES.items():
                if not running:
                    break
                
                # 清空接收缓冲区，防止上次残留数据影响本次读取
                ser_485.reset_input_buffer()
                
                # 发送查询指令
                ser_485.write(frame)
                
                # 响应时间
                time.sleep(0.02) 
                
                # 读取响应
                response = ser_485.read(10)
                
                if len(response) == 10:
                    if response[0] == 0xAA and response[1] == 0x55:
                        recv_id = response[2]
                        cmd = response[3]
                        
                        if recv_id == board_id and cmd == 0x04:
                            adc_l = response[6]
                            adc_h = response[7]
                            adc_value = adc_l | (adc_h << 8)
                            angle = (4096 - adc_value) / 100.0
                            
                            if board_id in [1, 4, 5]:
                                final_angle = ESKIN_INITIAL_ANGLE[board_id - 1] + angle
                            elif board_id in [2, 3]:
                                final_angle = ESKIN_INITIAL_ANGLE[board_id - 1] - angle
                            else:
                                final_angle = ESKIN_INITIAL_ANGLE[board_id - 1]
                                
                            board_angles.append(f"{final_angle:.2f}")
                
                # 每次轮询之间的间隔
                time.sleep(0.05)
                
            if board_angles:
                msg = ",".join(board_angles)
                with glove_write_lock:
                    ser_uart.write((msg + "\r\n").encode('utf-8'))
                    ser_uart.flush()
                last_eskin_msg = msg
            else:
                last_eskin_msg = "Timeout/No Data"
                
    except Exception as e:
        print(f"\n❌ 电子皮肤采集线程异常: {e}")
    finally:
        if 'ser_485' in locals() and ser_485.is_open:
            ser_485.close()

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
    print("进入遥操手套物理标定模式")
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

def perform_thumb_calibration(existing_calib):
    if existing_calib is None:
        print("⚠️ 尚未进行过全局标定，将创建初始配置...")
        existing_calib = {
            "calib_min": [0.0]*ADC_COUNT, "calib_max": [0.0]*ADC_COUNT, "calib_straight": [0.0]*ADC_COUNT
        }
    print("\n" + "="*45)
    print("🔍 进入【大拇指专属】精细标定模式")
    print("="*45)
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
            sys.stdout.write(f"\r⏳ 实时观测中 -> 侧摆(ADC 0): {int(adc_values[0]):4d} | 屈伸(ADC 1): {int(adc_values[1]):4d}    ")
            sys.stdout.flush()
            time.sleep(0.05) 
            
        print("\n✅ 收到指令！正在记录稳定平均值...")
        final_vals = get_averaged_adc(samples=20)
        print(f"🎯 最终锁定数值 -> 侧摆: {final_vals[0]:.1f} | 屈伸: {final_vals[1]:.1f}")
        return final_vals

    val_straight  = wait_and_capture("完全摊平伸直 (基准)")
    val_fist      = wait_and_capture("极力往下弯曲 (屈伸极值)")
    val_yaw_left  = wait_and_capture("极力内收/向掌心靠拢 (侧摆左极限)")
    val_yaw_right = wait_and_capture("极力外展/向外张开 (侧摆右极限)")

    if "calib_straight" not in existing_calib:
        existing_calib["calib_straight"] = [0.0] * ADC_COUNT

    for i in range(4): existing_calib["calib_straight"][i] = val_straight[i]
    for i in [1, 2, 3]:
        existing_calib["calib_min"][i] = val_straight[i]
        existing_calib["calib_max"][i] = val_fist[i]
    existing_calib["calib_min"][0] = val_yaw_left[0]
    existing_calib["calib_max"][0] = val_yaw_right[0]

    with open(CALIB_FILE, 'w') as f: json.dump(existing_calib, f, indent=4)
    print(f"\n🎉 大拇指专属标定完成！最新极限值已保存至 {CALIB_FILE}")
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

# 灵巧手死区门限：目标角度变化小于该阈值(0-1000)不产生新动作，消除底噪颤动与自发蠕动
DEADZONE = 6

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

    print("=== Inspired 灵巧手 遥操控制程序 (带电子皮肤力反馈) ===")
    
    # 1. 串口选择
    glove_port = choose_serial_port("遥操手套 (收发ADC与力反馈)")
    if not glove_port: sys.exit(1)
    
    hand_port = choose_serial_port("Inspired灵巧手")
    if not hand_port: sys.exit(1)

    rs485_port = choose_serial_port("电子皮肤 (RS485采集板)")
    if not rs485_port: sys.exit(1)

    try:
        glove_ser = serial.Serial(port=glove_port, baudrate=BAUDRATE_GLOVE, timeout=0.01)
    except Exception as e:
        print(f"❌ 遥操手套串口打开失败: {e}")
        sys.exit(1)

    # 2. 启动手套读取线程
    serial_thread = threading.Thread(target=serial_adc_thread, args=(glove_ser,), daemon=True)
    serial_thread.start()
    time.sleep(0.5)

    # 3. 启动电子皮肤及力反馈线程
    eskin_thread = threading.Thread(target=eskin_polling_thread, args=(rs485_port, glove_ser), daemon=True)
    eskin_thread.start()
    time.sleep(0.5)

    # 4. 标定
    print("\n" + "-"*45)
    print("请选择操作模式：")
    print("[C] 全局标定：重新标定整只手套")
    print("[T] 拇指标定：单独重新标定大拇指")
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
            choice = input("您的选择 (c/t/回车): ").strip().lower()
            if choice == 'c':
                calib_data = perform_calibration()
            elif choice == 't':
                calib_data = perform_thumb_calibration(existing_calib)
            else:
                print(f"🔄 正在加载历史标定参数 ({CALIB_FILE})...")
                calib_data = existing_calib
        except KeyboardInterrupt:
            running = False
            sys.exit(1)

    # 5. 连接灵巧手并初始化
    hand_ser = open_hand_serial(hand_port)
    if not hand_ser:
        running = False
        sys.exit(1)

    print("\n初始化灵巧手参数 (速度/力度)...")
    write6(hand_ser, 1, 'speedSet', [1000, 1000, 1000, 1000, 1000, 1000])
    time.sleep(0.5)
    write6(hand_ser, 1, 'forceSet', [300, 300, 300, 300, 300, 300]) # 300是相对安全的抓握力阈值
    time.sleep(0.5)
    
    print("\n🚀 开始实时遥操同步 (按 Ctrl+C 退出)...")
    
    calib_min = calib_data["calib_min"]
    calib_max = calib_data["calib_max"]
    
    # 6. 等待手套第一批有效数据稳定到达
    print("⏳ 正在等待手套数据流就绪...")
    t_wait = time.time()
    while glove_rx_count < 5 and time.time() - t_wait < 3.0:
        time.sleep(0.05)

    if glove_rx_count == 0:
        print("⚠️ 警告: 尚未接收到手套有效数据，请检查手套供电或串口选择！")
    else:
        print(f"✅ 手套数据同步就绪 (设备ID: 0x{glove_dev_id:04X}, 接收帧数: {glove_rx_count})")

    # 7. 用手套当前实际姿态预置 EMA 初始值，防止冷启动从 0 爬行突变
    init_angles = [0] * 6
    for i in range(6):
        adc_idx = HAND_MAP[i]
        angle = compute_raw_angle(adc_values[adc_idx], calib_min[adc_idx], calib_max[adc_idx])
        init_angles[i] = int(angle)
    
    ema_angles = [float(v) for v in init_angles]
    last_sent_angles = list(init_angles)

    # 下发当前手套对齐的初始姿态
    write6(hand_ser, 1, 'angleSet', last_sent_angles)
    time.sleep(0.2)

    print("\n🚀 开始实时遥操同步 (按 Ctrl+C 退出)...")
    
    ema_alpha = 0.35 # 滤波平滑系数
    last_send_time = time.time()

    try:
        while running:
            target_angles = [0] * 6
            
            # 读取6个对应的手套数据通道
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

            if need_send:
                write6(hand_ser, 1, 'angleSet', target_angles)
                last_sent_angles = list(target_angles)
                last_send_time = time.time()
            
            # 在终端打印当前下发给灵巧手的值以及诊断信息
            sys.stdout.write(f"\r🖐️ 映射: 1:{last_sent_angles[0]:3d}|2:{last_sent_angles[1]:3d}|3:{last_sent_angles[2]:3d}|4:{last_sent_angles[3]:3d}|5:{last_sent_angles[4]:3d}|6:{last_sent_angles[5]:3d} | 📦 手套帧:{glove_rx_count} | 🎯 皮肤反馈: {last_eskin_msg:<30}")
            sys.stdout.flush()
            
            # 控制频率 (~40Hz)
            time.sleep(0.02)
            
    except KeyboardInterrupt:
        print("\n🛑 收到退出指令。")
    finally:
        running = False
        print("保持当前动作，断开连接...")
        if hand_ser and hand_ser.is_open:
            hand_ser.close()
        if 'glove_ser' in locals() and glove_ser.is_open:
            glove_ser.close()
        sys.exit(0)

if __name__ == '__main__':
    main()
