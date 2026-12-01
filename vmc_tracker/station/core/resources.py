"""独占资源检查：端口、设备、共享内存文件、进程。只读 /proc 和 /sys，不依赖第三方库。

资源写法（station.yaml 的 exclusive）：
    tcp:21110          有进程在监听这个 TCP 端口
    udp:8080           有进程绑定了这个 UDP 端口
    dev:/dev/ttyUSB0   设备被别的进程打开（设备不存在单独报 missing）
    odev:/dev/hand_x   可选设备：不存在放行；存在则不能被别的进程占用
    shm:/var/tmp/X     文件被别的进程打开或映射
    hidraw:1209:7690   该 USB vid:pid 的 hidraw 节点被别的进程打开
    proc:<正则>        有进程的程序名匹配这个正则（argv[0]；python / node 再加脚本路径，见 ProcInfo.program）

本机其他用户（root）的进程的 fd 读不到，这时只能知道端口被占、不知道是谁。
"""

from __future__ import annotations

import os
import re
import signal
from dataclasses import dataclass, field
from pathlib import Path

PROC = Path("/proc")


_INTERPRETERS = re.compile(r"^(python[\d.]*|node)$")


@dataclass
class ProcInfo:
    pid: int
    ppid: int
    pgid: int
    sid: int
    cmdline: str
    argv: list[str] = field(default_factory=list)

    @property
    def program(self) -> str:
        """程序本身：argv[0]，解释器（python / node）再加上脚本路径。
        proc: 规则只匹配这个，不匹配整条命令行，否则 bash -c '... teleop-udp.py ...' 之类会误报。"""
        if not self.argv:
            return ""
        prog = self.argv[0]
        if _INTERPRETERS.match(os.path.basename(prog)):
            it = iter(self.argv[1:])
            for arg in it:
                if arg in ("-m", "-c"):
                    nxt = next(it, "")
                    return f"{prog} {arg} {nxt}" if arg == "-m" else prog
                if not arg.startswith("-"):
                    return f"{prog} {arg}"
        return prog


@dataclass
class Conflict:
    resource: str
    kind: str                       # busy | missing | error
    detail: str
    pids: list[int] = field(default_factory=list)
    cmdlines: list[str] = field(default_factory=list)

    def as_dict(self) -> dict:
        return {"resource": self.resource, "kind": self.kind, "detail": self.detail,
                "pids": self.pids, "cmdlines": self.cmdlines}


def _read(path: Path) -> str | None:
    try:
        return path.read_text(errors="replace")
    except OSError:
        return None


def proc_info(pid: int) -> ProcInfo | None:
    stat = _read(PROC / str(pid) / "stat")
    if stat is None:
        return None
    # comm 可能含空格和括号，从最后一个 ')' 之后开始按空格切。
    rest = stat[stat.rfind(")") + 2:].split()
    try:
        ppid, pgid, sid = int(rest[1]), int(rest[2]), int(rest[3])
    except (IndexError, ValueError):
        return None
    if rest[0] == "Z":
        return None
    raw = b""
    try:
        raw = (PROC / str(pid) / "cmdline").read_bytes()
    except OSError:
        pass
    argv = [a.decode(errors="replace") for a in raw.split(b"\0") if a]
    return ProcInfo(pid, ppid, pgid, sid, " ".join(argv), argv)


def list_processes() -> list[ProcInfo]:
    out = []
    for entry in PROC.iterdir():
        if entry.name.isdigit():
            info = proc_info(int(entry.name))
            if info is not None:
                out.append(info)
    return out


def session_pids(sid: int) -> list[int]:
    return [p.pid for p in list_processes() if p.sid == sid]


def signal_session(sid: int, sig: int) -> int:
    """给会话里所有进程发信号，返回发出的个数。子进程即使换了进程组也逃不掉（除非自己 setsid）。"""
    n = 0
    for pid in session_pids(sid):
        try:
            os.kill(pid, sig)
            n += 1
        except ProcessLookupError:
            pass
        except PermissionError:
            pass
    return n


def _socket_inodes(proto: str, port: int) -> set[int]:
    inodes = set()
    for name in (proto, proto + "6"):
        text = _read(PROC / "net" / name)
        if not text:
            continue
        for line in text.splitlines()[1:]:
            cols = line.split()
            if len(cols) < 10:
                continue
            local, state, inode = cols[1], cols[3], cols[9]
            try:
                lport = int(local.rsplit(":", 1)[1], 16)
            except (IndexError, ValueError):
                continue
            if lport != port:
                continue
            if proto == "tcp" and state != "0A":   # 0A = LISTEN
                continue
            inodes.add(int(inode))
    return inodes


def _fd_targets(pid: int) -> list[str]:
    fd_dir = PROC / str(pid) / "fd"
    out = []
    try:
        for fd in fd_dir.iterdir():
            try:
                out.append(os.readlink(fd))
            except OSError:
                pass
    except OSError:
        pass
    return out


def socket_owners(inodes: set[int]) -> list[int]:
    if not inodes:
        return []
    wanted = {f"socket:[{i}]" for i in inodes}
    owners = []
    for p in list_processes():
        if any(t in wanted for t in _fd_targets(p.pid)):
            owners.append(p.pid)
    return owners


def listeners(proto: str, port: int) -> list[int]:
    """监听（tcp）或绑定（udp）在这个端口上的进程。"""
    return socket_owners(_socket_inodes(proto, port))


def start_ticks(pid: int) -> int | None:
    """进程启动时刻（开机以来的时钟滴答数）。和 pid 一起能唯一认出一个进程，pid 被复用也不会认错。"""
    stat = _read(PROC / str(pid) / "stat")
    if stat is None:
        return None
    rest = stat[stat.rfind(")") + 2:].split()
    try:
        return int(rest[19])
    except (IndexError, ValueError):
        return None


def file_users(path: str) -> list[int]:
    """打开或 mmap 了这个文件的进程。"""
    try:
        real = os.path.realpath(path)
    except OSError:
        real = path
    users = []
    for p in list_processes():
        if real in _fd_targets(p.pid):
            users.append(p.pid)
            continue
        maps = _read(PROC / str(p.pid) / "maps")
        if maps and real in maps:
            users.append(p.pid)
    return users


def hidraw_nodes(vid: str, pid: str) -> list[str]:
    want = f"{int(vid, 16):08X}:{int(pid, 16):08X}"
    nodes = []
    base = Path("/sys/class/hidraw")
    if not base.is_dir():
        return nodes
    for node in sorted(base.iterdir()):
        uevent = _read(node / "device" / "uevent") or ""
        for line in uevent.splitlines():
            if line.startswith("HID_ID=") and line.upper().endswith(want):
                nodes.append(f"/dev/{node.name}")
    return nodes


def _describe(pids: list[int]) -> list[str]:
    out = []
    for pid in pids:
        info = proc_info(pid)
        out.append(info.cmdline[:160] if info else "?")
    return out


def check_resource(resource: str, ignore_sids: set[int] | None = None,
                   ignore_pids: set[int] | None = None) -> Conflict | None:
    """检查一项独占资源。返回 None 表示可用。ignore_* 用来排除 station 自己的进程。"""
    ignore_sids = ignore_sids or set()
    ignore_pids = set(ignore_pids or set()) | {os.getpid()}
    kind, _, arg = resource.partition(":")

    def foreign(pids: list[int]) -> list[int]:
        keep = []
        for pid in pids:
            if pid in ignore_pids:
                continue
            info = proc_info(pid)
            if info and info.sid in ignore_sids:
                continue
            keep.append(pid)
        return keep

    if kind in ("tcp", "udp"):
        try:
            port = int(arg)
        except ValueError:
            return Conflict(resource, "error", f"端口写法不对：{arg}")
        inodes = _socket_inodes(kind, port)
        if not inodes:
            return None
        owners = socket_owners(inodes)
        others = foreign(owners)
        if owners and not others:
            return None
        what = "监听" if kind == "tcp" else "绑定"
        detail = f"{kind.upper()} {port} 已被{what}"
        if not owners:
            detail += "（占用进程属于其他用户，看不到是谁）"
        return Conflict(resource, "busy", detail, others, _describe(others))

    if kind in ("dev", "odev", "shm"):
        if not arg:
            return Conflict(resource, "error", "缺少路径")
        if kind in ("dev", "odev") and not os.path.exists(arg):
            if kind == "odev":
                return None  # 可选设备未接入：不挡启动（脚本侧可回退仿真 / 单侧遥操）
            return Conflict(resource, "missing", f"{arg} 不存在")
        if kind == "shm" and not os.path.exists(arg):
            return None
        others = foreign(file_users(arg))
        if others:
            return Conflict(resource, "busy", f"{arg} 正被其他进程使用", others, _describe(others))
        return None

    if kind == "hidraw":
        vid, _, pid = arg.partition(":")
        try:
            nodes = hidraw_nodes(vid, pid)
        except ValueError:
            return Conflict(resource, "error", f"vid:pid 写法不对：{arg}")
        others: list[int] = []
        for node in nodes:
            others.extend(foreign(file_users(node)))
        if others:
            return Conflict(resource, "busy", f"USB {arg} 的 hidraw 正被其他进程使用", others,
                            _describe(others))
        return None

    if kind == "proc":
        try:
            pat = re.compile(arg)
        except re.error as exc:
            return Conflict(resource, "error", f"正则有误：{exc}")
        hits = [p.pid for p in list_processes() if p.argv and pat.search(p.program)]
        others = foreign(hits)
        if others:
            return Conflict(resource, "busy", f"已有匹配 /{arg}/ 的进程在运行", others, _describe(others))
        return None

    return Conflict(resource, "error", f"不认识的资源类型 {kind}")


def kill_pids(pids: list[int], sig: int = signal.SIGTERM) -> None:
    for pid in pids:
        try:
            os.kill(pid, sig)
        except (ProcessLookupError, PermissionError):
            pass
