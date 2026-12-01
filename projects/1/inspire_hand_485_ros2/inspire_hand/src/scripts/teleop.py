#!/usr/bin/env python3
import time
import serial
import serial.tools.list_ports
import struct
import json
import os
import sys
import threading

# ===================== 【手套核心配置 (对齐下位机 main.c 52 字节标准帧)】 =====================
BAUDRATE_GLOVE = 115200
FRAME_HEADER = b"\x55\xAA"   # 帧头: 0x55, 0xAA (下位机网络物理序: 0x55先发, 0xAA后发)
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
last_glove_rx_time = 0.0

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

# 手套ADC通道到灵巧手6个电缸的映射关系
# Inspired 灵巧手 6 个电缸对应： [电缸1(小指), 电缸2(无名指), 电缸3(中指), 电缸4(食指), 电缸5(拇指屈伸), 电缸6(拇指侧摆)]
# 对应手套通道： 17=小指根, 13=无名指根, 9=中指根, 5=食指根, 1=拇指根关节屈伸, 0=拇指侧摆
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

# ===================== 手套读取线程 =====================
def serial_adc_thread(port):
    global adc_values, running, glove_rx_count, glove_crc_err_count
    global glove_dev_id, glove_frame_seq, glove_timestamp_ms, last_glove_rx_time
    ser = None
    try:
        ser = serial.Serial(port=port, baudrate=BAUDRATE_GLOVE, timeout=0.01)
        print(f"✅ 手套串口已连接: {port}，正在后台采集数据...\n")
        buffer = b""
        while running:
            data = ser.read(1024)
            if data:
                buffer += data
                while True:
                    # 1. 优先定位 52 字节工业级标准帧 (main.c: 0x55 0xAA)
                    idx = buffer.find(FRAME_HEADER)
                    if idx == -1:
                        # 缓冲区未找到帧头，仅保留最后一个字节(若为0x55)，其余无效字节丢弃
                        buffer = buffer[-1:] if buffer.endswith(b"\x55") else b""
                        break
                    
                    if idx > 0:
                        buffer = buffer[idx:]
                    
                    if len(buffer) < FRAME_LENGTH:
                        break  # 数据尚未满 52 字节，等待后续数据
                    
                    frame = buffer[:FRAME_LENGTH]
                    recv_crc = struct.unpack('<H', frame[50:52])[0]
                    calc_crc = crc16_ccitt(frame[:50])
                    
                    if recv_crc == calc_crc:
                        # CRC16 校验通过，提取设备ID、帧序号、毫秒时间戳与20路ADC (偏移量 10 到 50)
                        glove_dev_id, glove_frame_seq, glove_timestamp_ms = struct.unpack('<HHI', frame[2:10])
                        adc_raw = struct.unpack('<20H', frame[10:50])
                        adc_values = [float(v) for v in adc_raw]
                        glove_rx_count += 1
                        last_glove_rx_time = time.time()
                        buffer = buffer[FRAME_LENGTH:]
                    else:
                        # CRC 校验失败，滑移1字节重新寻头
                        glove_crc_err_count += 1
                        buffer = buffer[1:]

            time.sleep(0.001)
    except Exception as e:
        print(f"\n❌ 手套串口异常停止: {e}")
        running = False
    finally:
        if ser and ser.is_open:
            ser.close()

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

def compute_raw_angle(adc_val, c_min, c_max):
    """根据标定极值安全计算电缸目标行程 (0-1000)"""
    span = c_max - c_min
    if abs(span) < 20.0:
        # 行程过小视为未标定或失效，置零保护防止底噪被百倍放大
        return 0.0
    min_adc, max_adc = min(c_min, c_max), max(c_min, c_max)
    clamped_adc = max(min_adc, min(adc_val, max_adc))
    percentage = (clamped_adc - c_min) / span
    percentage = max(0.0, min(1.0, percentage))
    return (1 - percentage) * 1000.0

# ===================== 主函数 =====================
def main():
    global running

    print("=== Inspired 灵巧手 遥操控制程序 ===")
    
    # 1. 串口选择
    glove_port = choose_serial_port("遥操手套")
    if not glove_port: sys.exit(1)
    
    hand_port = choose_serial_port("Inspired灵巧手")
    if not hand_port: sys.exit(1)

    # 2. 启动手套读取线程
    serial_thread = threading.Thread(target=serial_adc_thread, args=(glove_port,), daemon=True)
    serial_thread.start()

    # 3. 标定配置加载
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

    # 4. 连接灵巧手并初始化
    hand_ser = open_hand_serial(hand_port)
    if not hand_ser:
        running = False
        sys.exit(1)

    print("\n初始化灵巧手参数 (速度/力度)...")
    write6(hand_ser, 1, 'speedSet', [1000, 1000, 1000, 1000, 1000, 1000])
    time.sleep(0.3)
    write6(hand_ser, 1, 'forceSet', [300, 300, 300, 300, 300, 300]) # 安全抓握阈值
    time.sleep(0.3)

    calib_min = calib_data["calib_min"]
    calib_max = calib_data["calib_max"]

    # 5. 等待手套第一批有效数据稳定到达
    print("⏳ 正在等待手套数据流就绪...")
    t_wait = time.time()
    while glove_rx_count < 5 and time.time() - t_wait < 3.0:
        time.sleep(0.05)

    if glove_rx_count == 0:
        print("⚠️ 警告: 尚未接收到手套有效数据，请检查手套供电或串口选择！")
    else:
        print(f"✅ 手套数据同步就绪 (设备ID: 0x{glove_dev_id:04X}, 接收帧数: {glove_rx_count})")

    # 6. 用手套当前实际姿态预置 EMA 初始值，防止冷启动从 0 爬行突变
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
            loop_start = time.time()
            target_angles = [0] * 6
            
            # 读取 6 个映射的手套通道
            for i in range(6):
                adc_idx = HAND_MAP[i]
                current_adc = adc_values[adc_idx]
                c_min = calib_min[adc_idx]
                c_max = calib_max[adc_idx]

                raw_angle = compute_raw_angle(current_adc, c_min, c_max)

                # EMA 平滑低通滤波
                ema_angles[i] = ema_alpha * raw_angle + (1.0 - ema_alpha) * ema_angles[i]
                
                # 安全钳位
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
            
            # 状态指示：手套当前是否在正常更新数据
            conn_status = "🟢" if (time.time() - last_glove_rx_time < 0.3) else "🔴离线"

            # 在终端打印当前下发状态、手套帧号与耗时
            sys.stdout.write(
                f"\r🖐️ 映射: 1:{last_sent_angles[0]:4d}|2:{last_sent_angles[1]:4d}|3:{last_sent_angles[2]:4d}|"
                f"4:{last_sent_angles[3]:4d}|5:{last_sent_angles[4]:4d}|6:{last_sent_angles[5]:4d} "
                f"| 📦 帧:{glove_frame_seq:5d} {conn_status} "
                f"| 下发耗时:{serial_delay:4.1f}ms | 循环总耗时:{total_loop_delay:4.1f}ms   "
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
