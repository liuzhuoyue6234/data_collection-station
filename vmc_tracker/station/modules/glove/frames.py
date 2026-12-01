"""手套帧解析，UDP 和 UART 共用（与 ~/projects/1/teleop-udp.py 一致）。

52 字节定长：0x55 0xAA | dev_id u16 | frame_seq u16 | timestamp_ms u32 | 20 × u16 ADC | CRC16/CCITT
全部小端；CRC 覆盖前 50 字节，多项式 0x1021，初值 0。
"""

from __future__ import annotations

import struct
from dataclasses import dataclass

HEADER = b"\x55\xAA"
FRAME_LEN = 52
ADC_COUNT = 20


def _table() -> list[int]:
    out = []
    for i in range(256):
        c = i << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
        out.append(c)
    return out


_CRC = _table()


def crc16_ccitt(data: bytes) -> int:
    crc = 0
    for b in data:
        crc = ((crc << 8) & 0xFFFF) ^ _CRC[(crc >> 8) ^ b]
    return crc


@dataclass
class Frame:
    dev_id: int
    seq: int
    ts_ms: int
    adc: tuple[int, ...]


def build_frame(dev_id: int, seq: int, ts_ms: int, adc: list[int]) -> bytes:
    body = HEADER + struct.pack("<HHI", dev_id, seq, ts_ms) + struct.pack("<20H", *adc)
    return body + struct.pack("<H", crc16_ccitt(body))


class FrameParser:
    """滑动窗口切帧。feed() 返回本次解出的帧；crc_errors 累计校验失败次数。"""

    def __init__(self) -> None:
        self.buf = bytearray()
        self.crc_errors = 0

    def feed(self, data: bytes) -> list[Frame]:
        self.buf.extend(data)
        out = []
        while len(self.buf) >= FRAME_LEN:
            idx = self.buf.find(HEADER)
            if idx == -1:
                self.buf = self.buf[-1:] if self.buf.endswith(b"\x55") else bytearray()
                break
            if idx > 0:
                del self.buf[:idx]
            if len(self.buf) < FRAME_LEN:
                break
            cand = bytes(self.buf[:FRAME_LEN])
            if crc16_ccitt(cand[:50]) == struct.unpack("<H", cand[50:52])[0]:
                dev_id, seq, ts = struct.unpack("<HHI", cand[2:10])
                out.append(Frame(dev_id, seq, ts, struct.unpack("<20H", cand[10:50])))
                del self.buf[:FRAME_LEN]
            else:
                self.crc_errors += 1
                del self.buf[:1]
        return out