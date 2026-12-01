import socket
import struct

# ================= 配置参数 =================
# 0.0.0.0 表示监听本机所有的网卡 IP 地址
HOST = '0.0.0.0'  
# 必须与 STM32 代码中的 SERVER_PORT 保持一致
PORT = 8080       
# 帧长度 (24 个 uint16_t = 48 字节)
FRAME_SIZE = 48   
# ============================================

def parse_frame(frame_bytes):
    """
    解析 48 字节的数据帧
    使用 struct 解包：'<' 表示小端模式，'24H' 表示 24 个无符号 16 位整数 (uint16_t)
    """
    try:
        # 解包数据
        data_tuple = struct.unpack('<24H', frame_bytes)
        
        header = data_tuple[0]
        dev_id = (data_tuple[1] >> 8) & 0xFF
        seq = data_tuple[1] & 0xFF
        timestamp = data_tuple[2]
        adc_values = data_tuple[3:23]  # 20路ADC数据
        crc16 = data_tuple[23]
        
        # 打印解析结果
        print(f"[收到数据帧] 序号: {seq:3d} | 时间戳: {timestamp:5d} ms")
        print(f"  ADC: {adc_values}")
        # print(f"  校验码: 0x{crc16:04X}") # 如果需要看CRC可以取消注释
        print("-" * 60)
        
    except Exception as e:
        print(f"解析出错: {e}")

def main():
    # 创建 TCP Socket
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        # 允许端口复用，防止程序重启时提示端口被占用
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind((HOST, PORT))
        s.listen(1)
        print(f"[*] TCP 服务器已启动，正在监听端口 {PORT}...")
        print(f"[*] 请确保 STM32 的 SERVER_IP 设置为了本电脑的局域网 IP 地址")
        
        while True:
            print("\n[*] 等待 STM32 (WiFi 模块) 连接...")
            conn, addr = s.accept()
            with conn:
                print(f"[+] 客户端 {addr} 已连接！")
                
                buffer = b''
                while True:
                    try:
                        # 每次最多接收 1024 字节
                        data = conn.recv(1024)
                        if not data:
                            print("[-] 客户端断开连接。")
                            break
                        
                        # 将收到的数据加入缓冲区
                        buffer += data
                        
                        # 处理 TCP 粘包/半包：只要缓冲区大于等于一帧的长度，就开始寻找帧头
                        while len(buffer) >= FRAME_SIZE:
                            # 帧头是 0x55AA，小端模式下发送顺序是 0xAA, 0x55
                            if buffer[0] == 0xAA and buffer[1] == 0x55:
                                # 提取完整的一帧
                                frame = buffer[:FRAME_SIZE]
                                # 从缓冲区移除这一帧
                                buffer = buffer[FRAME_SIZE:]
                                # 解析这帧数据
                                parse_frame(frame)
                            else:
                                # 如果开头不是帧头，向后滑动 1 字节丢弃无效数据
                                buffer = buffer[1:]
                                
                    except ConnectionResetError:
                        print("[-] 客户端强行断开了连接。")
                        break
                    except KeyboardInterrupt:
                        print("\n[*] 服务器手动关闭")
                        return

if __name__ == "__main__":
    main()