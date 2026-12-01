"""后端组装：事件总线、互锁、supervisor、模块注册表，以及几个系统级动作。"""

from __future__ import annotations

import asyncio
import logging
import time
from typing import Any

from station.core.bus import EventBus
from station.core.config import Config
from station.core.interlock import Interlock
from station.core.registry import Context, Registry
from station.core.supervisor import Supervisor

log = logging.getLogger("station.backend")

QUIET_EVENTS = ("action.done",)


class Backend:
    def __init__(self, config: Config, ros_env: dict[str, str] | None = None,
                 ros_env_warnings: list[str] | None = None, modules: list[str] | None = None,
                 stop_services_on_exit: bool = True):
        self.config = config
        self.bus = EventBus()
        self.interlock = Interlock(config.get("interlock.rules", {}) or {}, self.bus)
        self.supervisor = Supervisor(config, self.bus, self.interlock, ros_env)
        self.registry = Registry()
        self.registry.discover(modules)
        self.ctx = Context(config=config, bus=self.bus, registry=self.registry, supervisor=self.supervisor,
                           interlock=self.interlock, ros_env=ros_env,
                           ros_env_warnings=list(ros_env_warnings or []))
        self.stop_services_on_exit = stop_services_on_exit
        self.busy: str | None = None
        self._busy_task: asyncio.Task | None = None
        self.config_errors = config.validate()
        hb = config.get("ui.heartbeat", {}) or {}
        self.hb_enabled = bool(hb.get("enabled", False))
        self.hb_timeout = float(hb.get("timeout_s", 3.0))
        self.hb_last: float | None = None
        self.hb_client = ""
        self._hb_task: asyncio.Task | None = None

    # ---------------------------------------------------------------- 生命周期
    async def startup(self) -> None:
        self.bus.bind_loop(asyncio.get_running_loop())
        self.interlock.register("ui.heartbeat", "api", "控制面板心跳正常",
                                initial=not self.hb_enabled,
                                reason="" if not self.hb_enabled else "还没收到控制面板心跳")
        self.supervisor.topic_age = self._topic_age
        self.supervisor.call_action = lambda action: self.registry.call(action)
        orphans = self.supervisor.recover_orphans()
        if orphans:
            log.warning("发现上次遗留的服务：%s", orphans)
        await self.registry.start_all(self.ctx)
        self._hb_task = asyncio.ensure_future(self._heartbeat_loop())
        for err in self.config_errors:
            log.error("配置错误：%s", err)

    async def shutdown(self) -> None:
        if self._hb_task:
            self._hb_task.cancel()
        if self.stop_services_on_exit:
            log.info("后端退出：停止全部服务")
            await self.supervisor.stop_all()
        await self.registry.stop_all()

    def _topic_age(self, topic: str) -> float | None:
        cap = self.registry.capability("ros.topic_age")
        return cap(topic) if cap else None

    # ---------------------------------------------------------------- 心跳
    def heartbeat(self, client: str = "") -> None:
        self.hb_last = time.monotonic()
        self.hb_client = client

    async def _heartbeat_loop(self) -> None:
        was_ok = None
        while True:
            await asyncio.sleep(0.5)
            if not self.hb_enabled:
                continue
            age = (time.monotonic() - self.hb_last) if self.hb_last else None
            ok = age is not None and age < self.hb_timeout
            reason = "" if ok else ("还没收到控制面板心跳" if age is None else f"控制面板 {age:.1f} s 没有心跳")
            self.interlock.set("ui.heartbeat", ok, reason)
            if was_ok and not ok:
                self.bus.publish("ui.heartbeat_lost", {"age_s": age}, source="api")
            was_ok = ok

    # ---------------------------------------------------------------- 系统动作
    def _run_busy(self, name: str, coro_fn) -> dict:
        if self.busy:
            return {"accepted": False, "busy": self.busy, "message": f"正在执行 {self.busy}，请稍候"}
        self.busy = name

        async def runner() -> None:
            try:
                await coro_fn()
            except Exception:
                log.exception("%s 出错", name)
                self.bus.publish("system.error", {"op": name}, source="backend")
            finally:
                self.busy = None
                self.bus.publish(f"system.{name}_done", {}, source="backend")

        self._busy_task = asyncio.ensure_future(runner())
        return {"accepted": True, "busy": name, "message": ""}

    def start_all(self) -> dict:
        async def go() -> None:
            self.bus.publish("system.start_all", {}, source="backend")
            if "health.precheck" in self.registry.action_names():
                await self.registry.call("health.precheck")
            await self.supervisor.start_all()
        return self._run_busy("start_all", go)

    def stop_all(self) -> dict:
        async def go() -> None:
            self.bus.publish("system.stop_all", {}, source="backend")
            await self.supervisor.stop_all()
        return self._run_busy("stop_all", go)

    async def cleanup_orphans(self) -> dict:
        names = [n for n, s in self.supervisor.services.items() if s.state.value == "orphan"]
        for n in reversed(self.supervisor.order(names)):
            await self.supervisor.stop(n)
        return {"stopped": names}

    # ---------------------------------------------------------------- 状态
    def status(self) -> dict[str, Any]:
        events = [e.as_dict() for e in list(self.bus.history)[-60:] if e.type not in QUIET_EVENTS]
        age = (time.monotonic() - self.hb_last) if self.hb_last else None
        return {
            "t": time.time(),
            "busy": self.busy,
            "services": self.supervisor.snapshot(),
            "modules": self.registry.status(),
            "interlock": self.interlock.snapshot(),
            "actions": self.registry.action_names(),
            "events": events[-40:],
            "heartbeat": {"enabled": self.hb_enabled, "timeout_s": self.hb_timeout,
                          "age_s": round(age, 2) if age is not None else None, "client": self.hb_client},
            "config_errors": self.config_errors,
        }
