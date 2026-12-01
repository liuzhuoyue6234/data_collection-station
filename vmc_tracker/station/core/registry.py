"""模块注册、按依赖排序启动、动作与能力查询（STATION_DESIGN.md 4.2）。

模块之间不直接 import：
- 要通知别人就发事件（bus）；
- 要用别人的能力就 registry.capability("名字")（例如 "ros.topic_age"）；
- 要触发别人的动作就 registry.call("动作名", ...)，动作先过互锁。
"""

from __future__ import annotations

import asyncio
import importlib
import inspect
import logging
from dataclasses import dataclass, field
from pathlib import Path
from typing import TYPE_CHECKING, Any, Callable

import yaml
from pydantic import BaseModel

if TYPE_CHECKING:
    from .bus import EventBus
    from .config import Config
    from .interlock import Interlock
    from .supervisor import Supervisor

log = logging.getLogger("station.registry")
MODULES_DIR = Path(__file__).resolve().parent.parent / "modules"


class ActionDenied(Exception):
    def __init__(self, action: str, failing: list[dict]):
        self.action = action
        self.failing = failing
        why = "；".join(f"{f['name']}（{f.get('reason') or f.get('description', '')}）" for f in failing)
        super().__init__(f"{action} 被互锁拒绝：{why}")


class UnknownAction(Exception):
    pass


@dataclass
class Context:
    config: "Config"
    bus: "EventBus"
    registry: "Registry"
    supervisor: "Supervisor"
    interlock: "Interlock"
    ros_env: dict[str, str] | None = None
    ros_env_warnings: list[str] = field(default_factory=list)


class Module:
    """模块接口。子类设置 name，按需实现下面的方法。"""

    name: str = ""

    async def start(self, ctx: Context) -> None:
        self.ctx = ctx

    async def stop(self) -> None:
        pass

    def status(self) -> BaseModel | dict:
        return {}

    def actions(self) -> dict[str, Callable]:
        return {}


@dataclass
class ModuleInfo:
    name: str
    depends_on: list[str] = field(default_factory=list)
    description: str = ""
    actions: dict[str, str] = field(default_factory=dict)
    instance: Module | None = None
    state: str = "loaded"
    error: str = ""


class Registry:
    def __init__(self):
        self.modules: dict[str, ModuleInfo] = {}
        self._actions: dict[str, tuple[str, Callable]] = {}
        self._caps: dict[str, list[Callable]] = {}
        self.ctx: Context | None = None

    # ---------------------------------------------------------------- 加载
    def discover(self, names: list[str] | None = None, modules_dir: Path = MODULES_DIR,
                 package: str = "station.modules") -> None:
        for meta_path in sorted(modules_dir.glob("*/module.yaml")):
            meta = yaml.safe_load(meta_path.read_text(encoding="utf-8")) or {}
            name = meta.get("name", meta_path.parent.name)
            if names is not None and name not in names:
                continue
            mod = importlib.import_module(f"{package}.{meta_path.parent.name}")
            cls = getattr(mod, meta.get("class", "Module"))
            self.add(cls(), depends_on=meta.get("depends_on", []),
                     description=meta.get("description", ""), actions=meta.get("actions", {}))

    def add(self, instance: Module, depends_on: list[str] | None = None, description: str = "",
            actions: dict[str, str] | None = None) -> None:
        name = instance.name
        if name in self.modules:
            raise ValueError(f"模块 {name} 重复注册")
        self.modules[name] = ModuleInfo(name, list(depends_on or []), description,
                                        dict(actions or {}), instance)

    def order(self) -> list[str]:
        seen: set[str] = set()
        out: list[str] = []

        def visit(n: str, stack: tuple[str, ...]) -> None:
            if n in seen:
                return
            if n in stack:
                raise ValueError(f"模块依赖成环：{' → '.join(stack + (n,))}")
            info = self.modules.get(n)
            if info is None:
                raise ValueError(f"模块 {stack[-1] if stack else '?'} 依赖未知模块 {n}")
            for dep in info.depends_on:
                visit(dep, stack + (n,))
            seen.add(n)
            out.append(n)

        for n in self.modules:
            visit(n, ())
        return out

    # ---------------------------------------------------------------- 生命周期
    async def start_all(self, ctx: Context) -> None:
        self.ctx = ctx
        for name in self.order():
            info = self.modules[name]
            assert info.instance is not None
            try:
                await info.instance.start(ctx)
                for action, fn in info.instance.actions().items():
                    if action in self._actions:
                        raise ValueError(f"动作 {action} 重复（{self._actions[action][0]} 和 {name}）")
                    self._actions[action] = (name, fn)
                info.state = "running"
            except Exception as exc:
                log.exception("模块 %s 启动失败", name)
                info.state = "failed"
                info.error = str(exc)
                ctx.bus.publish("module.failed", {"name": name, "error": str(exc)}, source="registry")

    async def stop_all(self) -> None:
        for name in reversed(self.order()):
            info = self.modules[name]
            if info.state != "running" or info.instance is None:
                continue
            try:
                await info.instance.stop()
            except Exception:
                log.exception("模块 %s 停止出错", name)
            info.state = "stopped"

    # ---------------------------------------------------------------- 能力
    def provide(self, capability: str, fn: Callable) -> None:
        self._caps.setdefault(capability, []).append(fn)

    def capability(self, capability: str) -> Callable | None:
        fns = self._caps.get(capability)
        return fns[0] if fns else None

    def capabilities(self, capability: str) -> list[Callable]:
        return list(self._caps.get(capability, []))

    # ---------------------------------------------------------------- 动作
    def action_names(self) -> list[str]:
        return sorted(self._actions)

    def check(self, action: str) -> tuple[bool, list[dict]]:
        assert self.ctx is not None
        return self.ctx.interlock.check(action)

    async def call(self, action: str, **kwargs: Any) -> Any:
        if action not in self._actions:
            raise UnknownAction(action)
        ok, failing = self.check(action)
        if not ok:
            raise ActionDenied(action, failing)
        _, fn = self._actions[action]
        result = fn(**kwargs)
        if inspect.isawaitable(result):
            result = await result
        if self.ctx is not None:
            self.ctx.bus.publish("action.done", {"action": action, "kwargs": _jsonable(kwargs)},
                                 source="registry")
        return result

    def status(self) -> dict[str, Any]:
        out = {}
        for name, info in self.modules.items():
            st: Any = {}
            if info.instance is not None and info.state == "running":
                try:
                    st = info.instance.status()
                    if isinstance(st, BaseModel):
                        st = st.model_dump()
                except Exception as exc:
                    st = {"error": str(exc)}
            out[name] = {"state": info.state, "error": info.error, "status": st}
        return out


def _jsonable(d: dict) -> dict:
    out = {}
    for k, v in d.items():
        out[k] = v if isinstance(v, (str, int, float, bool, type(None))) else str(v)
    return out


async def run_blocking(fn: Callable, *args: Any) -> Any:
    """在线程池里跑阻塞调用（自检里的串口、ping 等）。"""
    return await asyncio.get_running_loop().run_in_executor(None, fn, *args)
