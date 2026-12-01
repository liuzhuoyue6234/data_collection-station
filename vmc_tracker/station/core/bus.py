"""进程内事件总线（asyncio）。

事件带类型字符串，订阅按 fnmatch 模式匹配，例如 "service.*"、"interlock.changed"。
回调可以是普通函数或协程函数；回调里抛的异常只记日志，不影响发布方。
publish 可以从任意线程调用（ROS 回调线程里也行），事件会排进主事件循环。
"""

from __future__ import annotations

import asyncio
import fnmatch
import logging
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Any, Callable

log = logging.getLogger("station.bus")


@dataclass
class Event:
    type: str
    data: dict[str, Any] = field(default_factory=dict)
    source: str = ""
    ts: float = field(default_factory=time.time)

    def as_dict(self) -> dict:
        return {"type": self.type, "data": self.data, "source": self.source, "ts": self.ts}


class EventBus:
    def __init__(self, history: int = 500):
        self._subs: list[tuple[str, Callable]] = []
        self._lock = threading.Lock()
        self._loop: asyncio.AbstractEventLoop | None = None
        self.history: deque[Event] = deque(maxlen=history)

    def bind_loop(self, loop: asyncio.AbstractEventLoop) -> None:
        self._loop = loop

    def subscribe(self, pattern: str, callback: Callable) -> Callable[[], None]:
        entry = (pattern, callback)
        with self._lock:
            self._subs.append(entry)

        def unsubscribe() -> None:
            with self._lock:
                if entry in self._subs:
                    self._subs.remove(entry)

        return unsubscribe

    def publish(self, type_: str, data: dict | None = None, source: str = "") -> Event:
        ev = Event(type_, data or {}, source)
        loop = self._loop
        try:
            running = asyncio.get_running_loop()
        except RuntimeError:
            running = None
        if loop is not None and running is not loop:
            loop.call_soon_threadsafe(self._dispatch, ev)
        else:
            self._dispatch(ev)
        return ev

    def _dispatch(self, ev: Event) -> None:
        self.history.append(ev)
        with self._lock:
            subs = [cb for pat, cb in self._subs if fnmatch.fnmatchcase(ev.type, pat)]
        for cb in subs:
            try:
                res = cb(ev)
                if asyncio.iscoroutine(res):
                    task = asyncio.ensure_future(res)
                    task.add_done_callback(_log_task_error)
            except Exception:
                log.exception("事件回调出错：%s", ev.type)


def _log_task_error(task: asyncio.Future) -> None:
    if not task.cancelled() and task.exception() is not None:
        log.error("事件回调协程出错", exc_info=task.exception())
