"""子进程管理（STATION_DESIGN.md 第 5 节）。

- 每个服务 start_new_session=True，停止时对整个会话依次发 SIGINT → SIGTERM → SIGKILL。
  会话比进程组更稳：ros2 launch 拉起的节点即使换了进程组，也还在同一个会话里。
- 就绪判断：端口可连、话题有新数据、固定延时，替代原来的固定 sleep。
- 启动前检查独占资源（core/resources.py）。
- 日志按 \\r 和 \\n 断行（teleop-udp.py 用 \\r 刷新单行仪表盘），\\r 行限频；进环形缓冲并落盘。
- 每个服务的会话号记在 data/run/services.json。后端异常退出后再启动，能认出上次遗留的进程
  （状态 orphan），可以正常停止，不会重复启动。
"""

from __future__ import annotations

import asyncio
import json
import logging
import os
import re
import signal
import socket
import time
from collections import deque
from dataclasses import dataclass, field
from datetime import datetime
from enum import Enum
from pathlib import Path
from typing import Any, Callable

from . import resources
from .bus import EventBus
from .config import Config, ConfigError, ServiceSpec
from .interlock import Interlock

log = logging.getLogger("station.supervisor")

_ANSI = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")
CR_LINE_MIN_INTERVAL = 1.0


class State(str, Enum):
    STOPPED = "stopped"
    STARTING = "starting"       # 进程已起，等待就绪
    RUNNING = "running"         # 已就绪
    UNREADY = "unready"         # 进程在跑，但就绪条件超时没满足
    STOPPING = "stopping"
    FAILED = "failed"           # 进程退出（非 station 主动停止）或起不来
    BLOCKED = "blocked"         # 启动前检查没过（资源被占、互锁、依赖）
    EXTERNAL = "external"       # 外部已运行，沿用，不由 station 停止
    ORPHAN = "orphan"           # 上次后端遗留的进程，可停止，没有日志


ALIVE = {State.STARTING, State.RUNNING, State.UNREADY, State.STOPPING, State.ORPHAN}
SATISFIES_DEP = {State.RUNNING, State.EXTERNAL, State.ORPHAN}


class LogBuffer:
    def __init__(self, maxlen: int = 3000):
        self.lines: deque[tuple[int, float, str]] = deque(maxlen=maxlen)
        self.seq = 0
        self._file = None

    def open_file(self, path: Path) -> None:
        self.close_file()
        path.parent.mkdir(parents=True, exist_ok=True)
        self._file = path.open("a", encoding="utf-8", buffering=1)

    def close_file(self) -> None:
        if self._file is not None:
            try:
                self._file.close()
            except OSError:
                pass
            self._file = None

    def add(self, text: str, ts: float | None = None) -> None:
        ts = ts or time.time()
        self.seq += 1
        self.lines.append((self.seq, ts, text))
        if self._file is not None:
            stamp = datetime.fromtimestamp(ts).strftime("%H:%M:%S.%f")[:-3]
            try:
                self._file.write(f"{stamp} {text}\n")
            except OSError:
                pass

    def since(self, after: int = 0, limit: int = 500) -> list[dict]:
        out = [{"seq": s, "ts": t, "text": x} for s, t, x in self.lines if s > after]
        return out[-limit:]


@dataclass
class Service:
    name: str
    label: str
    state: State = State.STOPPED
    message: str = ""
    pid: int | None = None
    sid: int | None = None
    started_at: float | None = None
    ready_at: float | None = None
    exit_code: int | None = None
    variant: str | None = None
    cmd: list[str] = field(default_factory=list)
    conflicts: list[dict] = field(default_factory=list)
    log: LogBuffer = field(default_factory=LogBuffer)
    proc: asyncio.subprocess.Process | None = None
    tasks: list[asyncio.Task] = field(default_factory=list)
    op_lock: asyncio.Lock = field(default_factory=asyncio.Lock)

    def snapshot(self) -> dict:
        now = time.time()
        return {
            "name": self.name, "label": self.label, "state": self.state.value,
            "message": self.message, "pid": self.pid, "sid": self.sid,
            "started_at": self.started_at, "ready_at": self.ready_at,
            "uptime_s": (now - self.started_at) if self.started_at and self.state in ALIVE else None,
            "exit_code": self.exit_code, "variant": self.variant, "cmd": self.cmd,
            "conflicts": self.conflicts, "log_seq": self.log.seq,
        }


class Supervisor:
    def __init__(self, config: Config, bus: EventBus, interlock: Interlock,
                 ros_env: dict[str, str] | None = None, logs_dir: Path | None = None,
                 run_file: Path | None = None):
        self.config = config
        self.bus = bus
        self.interlock = interlock
        self.ros_env = ros_env
        paths = config.station.get("paths", {})
        self.logs_dir = Path(logs_dir or paths.get("logs", "station/logs"))
        data_dir = Path(paths.get("data", "station/data"))
        self.run_file = Path(run_file or data_dir / "run" / "services.json")
        self.services: dict[str, Service] = {}
        for name in config.service_names():
            raw = config.station["services"][name]
            self.services[name] = Service(name, raw.get("label", name))
        # 由其他模块经 registry 提供的能力，后端组装时注入：
        self.topic_age: Callable[[str], float | None] | None = None
        self.call_action: Callable[[str], Any] | None = None
        self.cmd_hooks: dict[str, list[Callable[[], list[str]]]] = {}
        # 启动前改写已展开的 cmd（可替换参数值）；cmd_hooks 只追加。
        self.cmd_rewriters: dict[str, list[Callable[[list[str]], list[str]]]] = {}
        self.enabled_hook: Callable[[str], bool] | None = None
        self._start_tasks: dict[str, asyncio.Task] = {}

    # ---------------------------------------------------------------- 查询
    def own_sids(self) -> set[int]:
        return {s.sid for s in self.services.values() if s.sid and s.state in ALIVE}

    def snapshot(self) -> dict[str, dict]:
        out = {}
        for name, svc in self.services.items():
            snap = svc.snapshot()
            snap["autostart"] = self._autostart(name)
            snap["enabled"] = self.is_enabled(name)
            out[name] = snap
        return out

    def is_enabled(self, name: str) -> bool:
        return self.enabled_hook(name) if self.enabled_hook else True

    def _autostart(self, name: str) -> bool:
        return bool(self.config.station["services"][name].get("autostart", True))

    def resolve(self, name: str) -> ServiceSpec:
        spec = self.config.service(name)
        cmd = list(spec.cmd)
        for rewriter in self.cmd_rewriters.get(name, []):
            cmd = list(rewriter(cmd))
        extra: list[str] = []
        for hook in self.cmd_hooks.get(name, []):
            extra.extend(hook())
        if cmd != spec.cmd or extra:
            spec = spec.model_copy(update={"cmd": cmd + extra})
        return spec

    def check_conflicts(self, name: str) -> list[dict]:
        spec = self.resolve(name)
        own = self.own_sids()
        out = []
        for res in spec.exclusive:
            c = resources.check_resource(res, ignore_sids=own)
            if c is not None:
                out.append(c.as_dict())
        return out

    def dependents(self, name: str) -> list[str]:
        out = []
        for other in self.services:
            try:
                if name in self.config.service(other).depends_on:
                    out.append(other)
            except ConfigError:
                continue
        return out

    def order(self, names: list[str] | None = None) -> list[str]:
        """按依赖拓扑排序。"""
        names = list(names or self.services)
        seen: set[str] = set()
        out: list[str] = []

        def visit(n: str, stack: tuple[str, ...]) -> None:
            if n in seen:
                return
            if n in stack:
                raise ConfigError(f"服务依赖成环：{' → '.join(stack + (n,))}")
            for dep in self.config.service(n).depends_on:
                visit(dep, stack + (n,))
            seen.add(n)
            out.append(n)

        for n in names:
            visit(n, ())
        return out

    # ---------------------------------------------------------------- 状态
    def _set(self, svc: Service, state: State, message: str = "") -> None:
        svc.state = state
        svc.message = message
        self.bus.publish("service.state", {"name": svc.name, "state": state.value, "message": message},
                         source="supervisor")

    def _save_run_file(self) -> None:
        data = {}
        for name, svc in self.services.items():
            if svc.sid and svc.state in ALIVE:
                data[name] = {"pid": svc.pid, "sid": svc.sid, "started_at": svc.started_at,
                              "cmd": svc.cmd}
        try:
            self.run_file.parent.mkdir(parents=True, exist_ok=True)
            self.run_file.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
        except OSError as exc:
            log.warning("写 %s 失败：%s", self.run_file, exc)

    def recover_orphans(self) -> list[str]:
        """后端启动时调用：认出上次遗留、仍在运行的服务会话。"""
        if not self.run_file.is_file():
            return []
        try:
            data = json.loads(self.run_file.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            return []
        found = []
        for name, info in data.items():
            svc = self.services.get(name)
            sid = info.get("sid")
            if svc is None or not sid:
                continue
            pids = resources.session_pids(sid)
            if not pids:
                continue
            leader = resources.proc_info(sid)
            cmd = info.get("cmd") or []
            if leader is not None and cmd and os.path.basename(cmd[0]) not in leader.cmdline:
                continue  # 会话号被别的程序复用了
            svc.sid = sid
            svc.pid = info.get("pid")
            svc.started_at = info.get("started_at")
            svc.cmd = cmd
            self._set(svc, State.ORPHAN, f"上次后端遗留的进程（{len(pids)} 个），可直接停止")
            found.append(name)
        return found

    # ---------------------------------------------------------------- 启动
    async def start(self, name: str, force: bool = False) -> dict:
        """启动一个服务（连同未运行的依赖）。返回服务快照。"""
        if name not in self.services:
            raise KeyError(name)
        task = self._start_tasks.get(name)
        if task is None or task.done():
            task = asyncio.ensure_future(self._start(name, force))
            self._start_tasks[name] = task
        await asyncio.shield(task)
        return self.services[name].snapshot()

    async def _start(self, name: str, force: bool) -> None:
        svc = self.services[name]
        if svc.state in (State.STARTING, State.RUNNING, State.UNREADY, State.EXTERNAL, State.ORPHAN):
            return
        try:
            spec = self.resolve(name)
        except ConfigError as exc:
            svc.log.add(f"[station] 配置错误：{exc}")
            self._set(svc, State.FAILED, str(exc))
            return
        svc.variant = spec.variant
        svc.conflicts = []

        # 依赖：没在跑的先拉起来，然后等它就绪。
        for dep in spec.depends_on:
            dsvc = self.services[dep]
            if dsvc.state not in SATISFIES_DEP:
                if not self.is_enabled(dep):
                    self._set(svc, State.BLOCKED, f"依赖的服务 {dep} 未启用")
                    return
                await self.start(dep)
            if dsvc.state not in SATISFIES_DEP:
                self._set(svc, State.BLOCKED, f"依赖的服务 {dsvc.label or dep} 没有就绪（{dsvc.state.value}）")
                return

        ok, failing = self.interlock.check(f"service.{name}", extra=spec.requires)
        if not ok:
            why = "；".join(f"{f['name']}（{f['reason'] or f['description']}）" for f in failing)
            self._set(svc, State.BLOCKED, f"互锁不满足：{why}")
            return

        conflicts = self.check_conflicts(name)
        if conflicts and spec.adopt_external and all(c["kind"] == "busy" for c in conflicts):
            svc.conflicts = conflicts
            owners = sorted({p for c in conflicts for p in c["pids"]})
            svc.log.add(f"[station] 资源已被外部进程占用，按外部运行沿用：{conflicts[0]['detail']} pids={owners}")
            self._set(svc, State.EXTERNAL, "外部已运行，沿用（station 不负责停止）")
            return
        blocking = [c for c in conflicts if not (force and c["kind"] == "busy")]
        if blocking:
            svc.conflicts = conflicts
            self._set(svc, State.BLOCKED, "；".join(c["detail"] for c in blocking))
            return

        await self._spawn(svc, spec)

    def _child_env(self, spec: ServiceSpec) -> dict[str, str]:
        if spec.ros_env and self.ros_env is not None:
            env = dict(self.ros_env)
        else:
            env = dict(os.environ)
        for key in spec.env_unset:
            env.pop(key, None)
        env.update(spec.env)
        if spec.path_prepend:
            env["PATH"] = os.pathsep.join(spec.path_prepend + [env.get("PATH", "")])
        env.setdefault("PYTHONUNBUFFERED", "1")
        env.setdefault("RCUTILS_COLORIZED_OUTPUT", "0")
        # 子进程用系统 python3，不要被后端的 venv 带偏。
        env.pop("VIRTUAL_ENV", None)
        return env

    async def _spawn(self, svc: Service, spec: ServiceSpec) -> None:
        day = datetime.now().strftime("%Y-%m-%d")
        svc.log.open_file(self.logs_dir / day / f"{svc.name}.log")
        svc.log.add(f"[station] 启动：{' '.join(spec.cmd)}" + (f"  (cwd {spec.cwd})" if spec.cwd else ""))
        svc.cmd = spec.cmd
        svc.exit_code = None
        svc.ready_at = None
        try:
            proc = await asyncio.create_subprocess_exec(
                *spec.cmd, cwd=spec.cwd or None, env=self._child_env(spec),
                stdin=asyncio.subprocess.DEVNULL, stdout=asyncio.subprocess.PIPE,
                stderr=asyncio.subprocess.STDOUT, start_new_session=True,
            )
        except (OSError, ValueError) as exc:
            svc.log.add(f"[station] 启动失败：{exc}")
            self._set(svc, State.FAILED, f"启动失败：{exc}")
            svc.log.close_file()
            return
        svc.proc = proc
        svc.pid = proc.pid
        svc.sid = proc.pid
        svc.started_at = time.time()
        self._set(svc, State.STARTING, "等待就绪")
        self._save_run_file()
        svc.tasks = [
            asyncio.ensure_future(self._pump_output(svc, proc)),
            asyncio.ensure_future(self._watch_exit(svc, proc)),
        ]
        await self._wait_ready(svc, spec, proc)

    async def _pump_output(self, svc: Service, proc: asyncio.subprocess.Process) -> None:
        assert proc.stdout is not None
        pending = ""
        last_cr = 0.0
        while True:
            chunk = await proc.stdout.read(4096)
            if not chunk:
                break
            pending += chunk.decode(errors="replace")
            while True:
                m = re.search(r"[\r\n]", pending)
                if not m:
                    break
                line, sep, pending = pending[:m.start()], pending[m.start()], pending[m.end():]
                if sep == "\r" and pending.startswith("\n"):
                    pending = pending[1:]
                    sep = "\n"
                line = _ANSI.sub("", line).rstrip()
                if not line:
                    continue
                if sep == "\r":
                    now = time.monotonic()
                    if now - last_cr < CR_LINE_MIN_INTERVAL:
                        continue
                    last_cr = now
                svc.log.add(line)
            if len(pending) > 8192:
                svc.log.add(_ANSI.sub("", pending).rstrip())
                pending = ""
        if pending.strip():
            svc.log.add(_ANSI.sub("", pending).rstrip())

    async def _watch_exit(self, svc: Service, proc: asyncio.subprocess.Process) -> None:
        code = await proc.wait()
        svc.exit_code = code
        if svc.proc is not proc:
            return
        # 主进程退了，会话里剩下的进程（launch 的子节点等）一并清掉。
        if svc.sid and resources.session_pids(svc.sid):
            await self._kill_session(svc.sid, [3.0, 2.0, 1.0], svc, quiet=True)
        if svc.state == State.STOPPING:
            return
        svc.log.add(f"[station] 进程退出，返回码 {code}")
        svc.log.close_file()
        svc.proc = None
        self._set(svc, State.FAILED, f"进程意外退出（返回码 {code}）")
        self.bus.publish("service.exited", {"name": svc.name, "code": code}, source="supervisor")
        self._save_run_file()

    async def _wait_ready(self, svc: Service, spec: ServiceSpec, proc: asyncio.subprocess.Process) -> None:
        ready = spec.ready
        t0 = time.monotonic()
        deadline = t0 + max(ready.timeout_s, ready.delay_s)
        missing: list[str] = []
        while True:
            if proc.returncode is not None or svc.proc is not proc or svc.state != State.STARTING:
                return
            missing = []
            if time.monotonic() - t0 < ready.delay_s:
                missing.append(f"延时 {ready.delay_s:.0f} s")
            if ready.tcp and not await _tcp_open(ready.tcp):
                missing.append(f"TCP {ready.tcp} 不可连")
            for topic in ready.topics_fresh:
                age = self.topic_age(topic) if self.topic_age else None
                if age is None or age > 2.0:
                    missing.append(f"{topic} 无数据")
            if not missing:
                svc.ready_at = time.time()
                svc.log.add(f"[station] 就绪（{svc.ready_at - svc.started_at:.1f} s）")
                self._set(svc, State.RUNNING, "")
                return
            if time.monotonic() > deadline:
                svc.log.add(f"[station] 就绪超时：{'；'.join(missing)}")
                self._set(svc, State.UNREADY, f"就绪超时：{'；'.join(missing)}")
                asyncio.ensure_future(self._late_ready(svc, spec, proc))
                return
            await asyncio.sleep(0.3)

    async def _late_ready(self, svc: Service, spec: ServiceSpec, proc: asyncio.subprocess.Process) -> None:
        """就绪超时后继续观察，条件满足了就转成 running（例如机械臂晚上电）。"""
        while svc.proc is proc and svc.state == State.UNREADY and proc.returncode is None:
            await asyncio.sleep(1.0)
            if spec.ready.tcp and not await _tcp_open(spec.ready.tcp):
                continue
            if any((self.topic_age(t) if self.topic_age else None) is None or self.topic_age(t) > 2.0
                   for t in spec.ready.topics_fresh):
                continue
            if svc.state == State.UNREADY:
                svc.ready_at = time.time()
                svc.log.add("[station] 迟到就绪")
                self._set(svc, State.RUNNING, "")

    # ---------------------------------------------------------------- 停止
    async def stop(self, name: str) -> dict:
        svc = self.services[name]
        for dep in self.dependents(name):
            if self.services[dep].state in ALIVE:
                await self.stop(dep)
        async with svc.op_lock:
            await self._stop(svc)
        return svc.snapshot()

    async def _stop(self, svc: Service) -> None:
        if svc.state == State.EXTERNAL:
            self._set(svc, State.STOPPED, "外部运行的进程，station 未停止它")
            svc.conflicts = []
            return
        if svc.state in (State.BLOCKED, State.FAILED):
            self._set(svc, State.STOPPED, "")
            return
        if svc.state not in ALIVE or not svc.sid:
            return
        try:
            spec = self.config.service(svc.name)
            timeouts = spec.stop_timeouts
            before = spec.before_stop
        except ConfigError:
            timeouts, before = [5.0, 3.0, 2.0], None
        if before and self.call_action:
            try:
                await asyncio.wait_for(_maybe_await(self.call_action(before)), timeout=3.0)
                svc.log.add(f"[station] 停止前动作 {before} 完成")
            except Exception as exc:  # 停止前动作失败不阻止停止
                svc.log.add(f"[station] 停止前动作 {before} 失败：{exc}")
        self._set(svc, State.STOPPING, "")
        svc.log.add("[station] 停止：SIGINT → SIGTERM → SIGKILL")
        await self._kill_session(svc.sid, timeouts, svc)
        if svc.proc is not None:
            try:
                await asyncio.wait_for(svc.proc.wait(), timeout=2.0)
            except asyncio.TimeoutError:
                pass
        for t in svc.tasks:
            if not t.done():
                try:
                    await asyncio.wait_for(asyncio.shield(t), timeout=1.0)
                except (asyncio.TimeoutError, Exception):
                    t.cancel()
        left = resources.session_pids(svc.sid)
        svc.proc = None
        svc.log.add("[station] 已停止" if not left else f"[station] 仍有残留进程 {left}")
        svc.log.close_file()
        self._set(svc, State.STOPPED if not left else State.FAILED,
                  "" if not left else f"停止后仍有残留进程 {left}")
        if not left:
            svc.sid = None
            svc.pid = None
        self._save_run_file()

    async def _kill_session(self, sid: int, timeouts: list[float], svc: Service, quiet: bool = False) -> None:
        sigs = [signal.SIGINT, signal.SIGTERM, signal.SIGKILL]
        waits = list(timeouts) + [2.0] * (3 - len(timeouts))
        for sig, wait in zip(sigs, waits):
            if not resources.session_pids(sid):
                return
            n = resources.signal_session(sid, sig)
            if not quiet:
                svc.log.add(f"[station] 发送 {sig.name} 给 {n} 个进程")
            end = time.monotonic() + wait
            while time.monotonic() < end:
                await asyncio.sleep(0.1)
                if not resources.session_pids(sid):
                    return

    async def start_all(self) -> dict:
        names = [n for n in self.order() if self._autostart(n) and self.is_enabled(n)]
        await asyncio.gather(*(self.start(n) for n in names), return_exceptions=True)
        return self.snapshot()

    async def stop_all(self) -> dict:
        for name in reversed(self.order()):
            if self.services[name].state in ALIVE | {State.EXTERNAL, State.BLOCKED, State.FAILED}:
                await self.stop(name)
        return self.snapshot()


async def _tcp_open(addr: str, timeout: float = 0.5) -> bool:
    host, _, port = addr.rpartition(":")
    try:
        fut = asyncio.open_connection(host or "127.0.0.1", int(port))
        reader, writer = await asyncio.wait_for(fut, timeout=timeout)
    except (OSError, asyncio.TimeoutError, ValueError):
        return False
    writer.close()
    try:
        await writer.wait_closed()
    except OSError:
        pass
    return True


async def _maybe_await(value: Any) -> Any:
    if asyncio.iscoroutine(value) or isinstance(value, asyncio.Future):
        return await value
    return value


def tcp_open_sync(addr: str, timeout: float = 0.5) -> bool:
    host, _, port = addr.rpartition(":")
    try:
        with socket.create_connection((host or "127.0.0.1", int(port)), timeout=timeout):
            return True
    except (OSError, ValueError):
        return False
