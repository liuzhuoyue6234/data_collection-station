"""遥操链路基础监控：本机写入/发布不代表设备接收或实际运动。"""
import logging
from contextlib import nullcontext
import threading
import time

LOGGER = logging.getLogger("teleop.health")
if not LOGGER.handlers:
    handler = logging.StreamHandler()
    handler.setFormatter(logging.Formatter(
        "%(asctime)s %(levelname)s [%(name)s] %(message)s"))
    LOGGER.addHandler(handler)
    LOGGER.setLevel(logging.INFO)
    LOGGER.propagate = False


class HealthEvents:
    """按状态变化记录事件，持续故障每十秒提醒，避免控制频率刷屏。"""
    def __init__(self):
        self.states = {}
        self.lock = threading.Lock()

    def check(self, key, healthy, detail):
        now = time.monotonic()
        with self.lock:
            previous, last_log = self.states.get(key, (None, 0.0))
            if not healthy and (previous is not False or now - last_log >= 10.0):
                LOGGER.error("%s 异常: %s", key, detail)
                last_log = now
            elif healthy and previous is False:
                LOGGER.info("%s 已恢复: %s", key, detail)
                last_log = now
            self.states[key] = (healthy, last_log)


class InspireOutputMonitor:
    """两种手套输入共用同一套物理输出语义和线程故障处理。"""
    def setup_output_monitor(self):
        self.health_events = HealthEvents()
        self.target_angles = [0] * 6
        self.actual_angles = None
        self.last_sent_angles = None
        self.last_loop_tick = 0.0
        self.last_write_ok = 0.0
        self.write_attempts = 0
        self.write_successes = 0
        self.write_failures = 0
        self.last_read_ok = 0.0
        self.read_attempts = 0
        self.read_successes = 0
        self.read_failures = 0
        self.last_publish_ok = 0.0
        self.publish_successes = 0

    def connect(self):
        import serial
        if str(self.hand_port).lower() in ('sim', 'virtual'):
            self.is_virtual = True
            LOGGER.warning("左手输出: 显式仿真模式，物理控制未启用，执行状态未知")
            return True
        if not self.hand_port or str(self.hand_port).lower() == 'none':
            raise RuntimeError("未指定左手物理串口；仿真请显式指定 sim 或 virtual")
        try:
            self.ser = serial.Serial(port=self.hand_port, baudrate=self.baudrate,
                                     timeout=0.1, write_timeout=0.2)
        except Exception:
            LOGGER.exception("左手物理串口连接失败: %s；禁止自动回退仿真", self.hand_port)
            raise
        LOGGER.info("左手串口已打开: %s @ %s；设备接收/执行状态未知",
                    self.hand_port, self.baudrate)
        return True

    def _write_register(self, dev_id, addr, num, val):
        if self.is_virtual:
            return False
        self.write_attempts += 1
        packet = [0xEB, 0x90, dev_id, num + 3, 0x12, addr & 0xFF, (addr >> 8) & 0xFF]
        packet.extend(val[:num])
        packet.append(sum(packet[2:]) & 0xFF)
        try:
            if self.ser is None or not self.ser.is_open:
                raise IOError("物理串口未打开")
            perf = getattr(self, 'perf', None)
            with perf.stage('left.serial_write_ms') if perf else nullcontext():
                written = self.ser.write(bytearray(packet))
            self.last_write_ns = time.perf_counter_ns()
            if written != len(packet):
                raise IOError(f"串口写入不完整: {written}/{len(packet)} 字节")
            self.last_write_ok = time.monotonic()
            self.write_successes += 1
            if perf:
                perf.increment('left.serial_written')
            self.health_events.check("左手串口写入", True, "完整写入；设备接收/执行状态未知")
        except Exception:
            self.write_failures += 1
            # 无法保证部分帧后的设备协议状态，终止本控制任务并保留完整堆栈。
            LOGGER.exception("左手串口写入失败: port=%s dev_id=%s register=%s",
                             self.hand_port, dev_id, addr)
            raise
        with perf.stage('left.serial_settle_wait_ms') if perf else nullcontext():
            time.sleep(0.005)
        try:
            with perf.stage('left.serial_read_ms') if perf else nullcontext():
                self.ser.read_all()  # 清理写确认应答包 (约9字节)
            self.health_events.check("左手串口写应答", True, "应答清理完成")
        except Exception as exc:
            self.health_events.check("左手串口写应答", False, str(exc))
        return True

    def _read_register(self, dev_id, addr, num):
        if self.is_virtual or self.ser is None or not self.ser.is_open:
            return None
        self.read_attempts += 1
        packet = [0xEB, 0x90, dev_id, 0x04, 0x11, addr & 0xFF, (addr >> 8) & 0xFF, num]
        checksum = sum(packet[2:]) & 0xFF
        packet.append(checksum)
        try:
            perf = getattr(self, 'perf', None)
            with perf.stage('left.serial_read_ms') if perf else nullcontext():
                self.ser.reset_input_buffer()
                self.ser.write(bytearray(packet))
                expected_len = num + 8  # 0x90 0xEB + id + len + cmd + addr(2) + data(num) + checksum
                t_start = time.perf_counter()
                recv_buf = bytearray()
                while time.perf_counter() - t_start < 0.015:
                    n = self.ser.in_waiting
                    if n > 0:
                        recv_buf.extend(self.ser.read(n))
                        if len(recv_buf) >= expected_len:
                            break
                    else:
                        time.sleep(0.001)

                idx = recv_buf.find(b'\x90\xeb')
                if idx != -1 and len(recv_buf) >= idx + expected_len:
                    frame = recv_buf[idx : idx + expected_len]
                    if (sum(frame[2:-1]) & 0xFF) == frame[-1]:
                        self.last_read_ok = time.monotonic()
                        self.read_successes += 1
                        self.health_events.check("左手串口读取", True, "成功读取并校验通过")
                        return list(frame[7 : 7 + num])
            self.read_failures += 1
        except Exception as exc:
            self.read_failures += 1
            self.health_events.check("左手串口读取", False, str(exc))
        return None

    def _read_actual_angles(self, dev_id=1):
        """读取 Inspire 实际电缸行程角度 (寄存器 1546 / 0x060A，长度 12 字节)"""
        raw_bytes = self._read_register(dev_id, 1546, 12)
        if raw_bytes and len(raw_bytes) >= 12:
            angles = [
                (raw_bytes[2 * i] & 0xFF) | ((raw_bytes[2 * i + 1] & 0xFF) << 8)
                for i in range(6)
            ]
            self.actual_angles = angles
            return angles
        return None

    def output_status(self):
        mode = '显式仿真' if self.is_virtual else '物理串口'
        sent = self.last_sent_angles if self.last_sent_angles is not None else '尚无成功写入'
        act = self.actual_angles if self.actual_angles is not None else '未知'
        return (f"输出:{mode} 目标:{self.target_angles} 实际:{act} 本机写入:{sent} "
                f"成功/失败:{self.write_successes}/{self.write_failures} 读成/败:{self.read_successes}/{self.read_failures}")

    def run_control_monitored(self):
        try:
            self._control_loop()
        except Exception:
            LOGGER.exception("左手控制线程退出；物理执行状态未知")
        finally:
            self.running = False


class TeleopHealthMonitor:
    """由主线程轮询，独立于被监控的控制线程和 ROS 定时回调。"""
    def __init__(self, gloves, controller=None, node=None, ros_thread=None, right=False,
                 receiver=None):
        self.gloves = gloves
        self.controller = controller
        self.node = node
        self.ros_thread = ros_thread
        self.right = right
        self.receiver = receiver
        self.events = HealthEvents()
        self.last_poll = float('-inf')
        LOGGER.warning("监控已启用：串口完整写入和 ROS 发布仅为本机状态；设备接收/实际运动未知")

    def poll(self):
        now = time.monotonic()
        if now - self.last_poll < 1.0:
            return
        self.last_poll = now
        for name, glove in self.gloves:
            # 输入端在接收有效帧时更新单调时钟，避免系统时钟调整造成误判。
            tick = getattr(glove, 'last_rx_tick', 0.0)
            age = now - tick if tick else None
            self.events.check(name + "手套输入", age is not None and age < 0.5,
                              f"有效帧年龄={age if age is not None else '从未收到'}秒，累计帧={glove.rx_count}")
            thread = getattr(glove, 'thread', None)
            if thread is not None:
                self.events.check(name + "采集线程", thread.is_alive(), "检查手套串口采集线程")
        if self.receiver is not None:
            self.events.check("UDP接收线程", self.receiver.thread.is_alive(), "检查 UDP 接收任务")
        ctrl = self.controller
        if ctrl is not None:
            alive = ctrl.thread is not None and ctrl.thread.is_alive()
            self.events.check("左手控制任务", alive and bool(ctrl.last_loop_tick) and now - ctrl.last_loop_tick < 1.0,
                              f"线程存活={alive}，写入成功={ctrl.write_successes}，写入失败={ctrl.write_failures}")
            if not ctrl.is_virtual:
                self.events.check("左手物理串口", ctrl.ser is not None and ctrl.ser.is_open,
                                  f"端口={ctrl.hand_port}")
                self.events.check("左手输出进度", bool(ctrl.last_write_ok) and now - ctrl.last_write_ok < 1.5,
                                  "超过1.5秒没有完整写入（正常保活周期0.5秒），设备执行未知")
        if self.node is not None:
            alive = self.ros_thread is not None and self.ros_thread.is_alive()
            self.events.check("ROS执行线程", alive, "ROS executor 线程必须持续运行")
            if self.right:
                tick = getattr(self.node, 'last_callback_tick', 0.0)
                limit = max(1.0, 3.0 / self.node.monitor_rate_hz)
                self.events.check("右手发布回调", bool(tick) and now - tick < limit,
                                  f"发布成功={getattr(self.node, 'publish_successes', 0)}，超时阈值={limit:.2f}秒")
                self.check_publisher("右手", self.node.pub)
            if ctrl is not None:
                self.check_publisher("左手仿真", self.node.left_pub)
                self.events.check("左手ROS发布进度", bool(ctrl.last_publish_ok) and now - ctrl.last_publish_ok < 1.0,
                                  f"发布成功={ctrl.publish_successes}，检查左手控制任务/发布异常")
        elif ctrl is not None and ctrl.is_virtual:
            self.events.check("左手仿真输出", False, "未初始化 ROS 发布端，当前没有可用输出")

    def check_publisher(self, name, publisher):
        try:
            count = publisher.get_subscription_count()
            self.events.check(name + "ROS订阅匹配", count > 0,
                              f"话题={publisher.topic_name} 匹配订阅数={count}；订阅者可能是仿真或录制，硬件接收/运动未知")
            self.events.check(name + "ROS订阅查询", True, "查询成功")
        except Exception as exc:
            self.events.check(name + "ROS订阅查询", False, str(exc))


def spin_monitored(rclpy, node):
    try:
        rclpy.spin(node)
    except Exception:
        LOGGER.exception("ROS执行线程异常退出；右手发布可能已停止")
