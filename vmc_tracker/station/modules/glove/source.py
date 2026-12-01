"""手套数据源（STATION_DESIGN.md 8.2.1）：标定时代替遥操脚本接收手套数据。

UDP 版绑 udp_port、按帧里的 dev_id 分到各只手；UART 版分别打开每只手套的串口。
帧解析两者共用 frames.FrameParser。在后台线程里收，最近的帧放进环形缓冲。
"""

from __future__ import annotations

import socket
import threading
import time
from collections import deque

from .frames import FrameParser


class GloveSource:
    def __init__(self, transport: str, hands: dict[str, dict], udp_port: int = 8080, baud: int = 115200):
        self.transport = transport
        self.hands = hands
        self.udp_port = udp_port
        self.baud = baud
        self.frames: dict[str, deque] = {h: deque(maxlen=600) for h in hands}
        self.counts = {h: 0 for h in hands}
        self.crc_errors = 0
        self.error = ""
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []
        self._lock = threading.Lock()

    def start(self) -> None:
        if self.transport == "udp":
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                sock.bind(("0.0.0.0", self.udp_port))
            except OSError as exc:
                sock.close()
                raise RuntimeError(f"UDP {self.udp_port} 绑定失败（手套遥操或旧 Web UI 还在占用？）：{exc}") from exc
            sock.settimeout(0.1)
            by_id = {int(h["glove_dev_id"]): name for name, h in self.hands.items()}
            self._threads.append(threading.Thread(target=self._udp, args=(sock, by_id), daemon=True,
                                                  name="glove-calib-udp"))
        else:
            import serial

            for name, h in self.hands.items():
                try:
                    ser = serial.Serial(h["glove_serial"], self.baud, timeout=0.05)
                except (OSError, serial.SerialException) as exc:
                    self.stop()
                    raise RuntimeError(f"打不开手套串口 {h['glove_serial']}：{exc}") from exc
                self._threads.append(threading.Thread(target=self._uart, args=(ser, name), daemon=True,
                                                      name=f"glove-calib-{name}"))
        for t in self._threads:
            t.start()

    def stop(self) -> None:
        self._stop.set()
        for t in self._threads:
            t.join(timeout=1.0)

    def _push(self, hand: str, adc: tuple) -> None:
        with self._lock:
            self.frames[hand].append((time.monotonic(), [float(v) for v in adc]))
            self.counts[hand] += 1

    def _udp(self, sock: socket.socket, by_id: dict[int, str]) -> None:
        parsers: dict = {}
        try:
            while not self._stop.is_set():
                try:
                    data, addr = sock.recvfrom(2048)
                except socket.timeout:
                    continue
                except OSError as exc:
                    self.error = str(exc)
                    break
                p = parsers.setdefault(addr, FrameParser())
                for fr in p.feed(data):
                    hand = by_id.get(fr.dev_id)
                    if hand:
                        self._push(hand, fr.adc)
                self.crc_errors = sum(pp.crc_errors for pp in parsers.values())
        finally:
            sock.close()

    def _uart(self, ser, hand: str) -> None:
        p = FrameParser()
        try:
            while not self._stop.is_set():
                try:
                    data = ser.read(512)
                except Exception as exc:
                    self.error = str(exc)
                    break
                for fr in p.feed(data):
                    self._push(hand, fr.adc)
                self.crc_errors = p.crc_errors
        finally:
            ser.close()

    # ------------------------------------------------------------ 读取
    def latest(self, hand: str, max_age_s: float = 0.5) -> list[float] | None:
        with self._lock:
            if not self.frames[hand]:
                return None
            t, adc = self.frames[hand][-1]
        return adc if time.monotonic() - t < max_age_s else None

    def since(self, hand: str, t0: float) -> list[list[float]]:
        with self._lock:
            return [adc for t, adc in self.frames[hand] if t > t0]

    def rate(self, hand: str, window_s: float = 1.0) -> float:
        now = time.monotonic()
        with self._lock:
            n = sum(1 for t, _ in self.frames[hand] if now - t < window_s)
        return n / window_s