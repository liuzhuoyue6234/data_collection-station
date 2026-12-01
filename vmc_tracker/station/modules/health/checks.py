"""自检用的设备探测函数。都是阻塞调用，由 health 模块放进线程池跑。"""

from __future__ import annotations

import errno
import os
import re
import shutil
import socket
import subprocess
import time
from pathlib import Path

USB_ROOT = Path("/sys/bus/usb/devices")


def _read(p: Path) -> str:
    try:
        return p.read_text(errors="replace").strip()
    except OSError:
        return ""


def usb_devices() -> list[dict]:
    out = []
    if not USB_ROOT.is_dir():
        return out
    for d in sorted(USB_ROOT.iterdir()):
        vid = _read(d / "idVendor")
        if not vid:
            continue
        out.append({
            "port": d.name, "vid": vid.lower(), "pid": _read(d / "idProduct").lower(),
            "serial": _read(d / "serial"), "product": _read(d / "product"),
            "speed_mbps": _read(d / "speed"),
        })
    return out


def find_usb(vid: str, pid: str | None = None, serial: str | None = None,
             devices: list[dict] | None = None) -> list[dict]:
    devices = usb_devices() if devices is None else devices
    vid = vid.lower()
    hits = [d for d in devices if d["vid"] == vid and (not pid or d["pid"] == pid.lower())]
    if serial:
        hits = [d for d in hits if d["serial"] == serial]
    return hits


def realsense_serials(timeout: float = 15.0) -> tuple[list[str] | None, str]:
    """rs-enumerate-devices -s 列出的序列号。工具不在时返回 (None, 原因)。"""
    exe = shutil.which("rs-enumerate-devices")
    if not exe:
        return None, "没有 rs-enumerate-devices"
    try:
        out = subprocess.run([exe, "-s"], capture_output=True, text=True, timeout=timeout).stdout
    except subprocess.TimeoutExpired:
        return None, "rs-enumerate-devices 超时"
    except OSError as exc:
        return None, str(exc)
    # 表格行形如 "RealSense D435I    348122075076    5.15.1.55"；其余行是 SDK 日志，忽略。
    serials = []
    for line in out.splitlines():
        if "RealSense" not in line:
            continue
        for tok in line.split():
            if tok.isdigit() and 9 <= len(tok) <= 15 and tok not in serials:
                serials.append(tok)
                break
    return serials, ""


def ping(host: str, timeout_s: float = 1.0) -> bool:
    try:
        r = subprocess.run(["ping", "-c", "1", "-W", str(max(1, int(round(timeout_s)))), host],
                           capture_output=True, timeout=timeout_s + 2)
        return r.returncode == 0
    except (OSError, subprocess.TimeoutExpired):
        return False


def local_addresses() -> set[str]:
    addrs = {"0.0.0.0", "127.0.0.1"}
    try:
        out = subprocess.run(["ip", "-4", "-o", "addr"], capture_output=True, text=True, timeout=3).stdout
        for m in re.finditer(r"inet (\d+\.\d+\.\d+\.\d+)/", out):
            addrs.add(m.group(1))
    except (OSError, subprocess.TimeoutExpired):
        pass
    return addrs


def udp_listen(host: str, port: int, timeout_s: float) -> dict:
    """在 host:port 上听 timeout_s，收到任何包就算设备在。"""
    if host not in local_addresses():
        return {"ok": False, "reason": f"本机没有 {host} 这个地址（网卡没接或没配 IP）"}
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind((host, port))
    except OSError as exc:
        sock.close()
        if exc.errno == errno.EADDRINUSE:
            return {"ok": None, "reason": f"UDP {host}:{port} 已被占用（驱动可能在运行）"}
        return {"ok": False, "reason": f"绑定 {host}:{port} 失败：{exc}"}
    sock.settimeout(0.2)
    end = time.monotonic() + timeout_s
    n = 0
    src = ""
    try:
        while time.monotonic() < end:
            try:
                _, addr = sock.recvfrom(4096)
                n += 1
                src = addr[0]
                break
            except socket.timeout:
                continue
    finally:
        sock.close()
    if n:
        return {"ok": True, "reason": f"收到 {src} 的数据"}
    return {"ok": False, "reason": f"{timeout_s:.1f} s 内 {host}:{port} 没收到数据"}


def serial_openable(path: str) -> dict:
    if not path:
        return {"ok": False, "reason": "没有配置串口路径"}
    if not os.path.exists(path):
        return {"ok": False, "reason": f"{path} 不存在"}
    try:
        import serial
    except ImportError:
        return {"ok": os.access(path, os.R_OK | os.W_OK), "reason": "没有 pyserial，只检查了读写权限"}
    try:
        with serial.Serial(path, 115200, timeout=0.05):
            pass
    except (OSError, serial.SerialException) as exc:
        return {"ok": False, "reason": f"打不开 {path}：{exc}"}
    return {"ok": True, "reason": ""}


def serial_inventory() -> list[dict]:
    """当前所有 USB 串口和它们的物理口 / 型号，换口以后对照 hands.yaml 用。"""
    by_path: dict[str, str] = {}
    by_id: dict[str, str] = {}
    for folder, table in (("/dev/serial/by-path", by_path), ("/dev/serial/by-id", by_id)):
        if os.path.isdir(folder):
            for name in os.listdir(folder):
                try:
                    real = os.path.realpath(os.path.join(folder, name))
                except OSError:
                    continue
                if folder.endswith("by-path") and "usbv2" in name:
                    continue
                table[real] = name
    out = []
    for dev in sorted(Path("/dev").glob("tty[UA][SC][BM]*")):
        real = str(dev)
        path_name = by_path.get(real, "")
        m = re.search(r"usb-0:([\d.]+):", path_name)
        out.append({"device": real, "usb_port": m.group(1) if m else "", "id": by_id.get(real, ""),
                    "by_path": path_name})
    return out


def disk_free_gb(path: str) -> float:
    p = Path(path)
    while not p.exists() and p != p.parent:
        p = p.parent
    st = os.statvfs(p)
    return st.f_bavail * st.f_frsize / 1e9