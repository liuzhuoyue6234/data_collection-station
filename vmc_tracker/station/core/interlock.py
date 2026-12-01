"""互锁：一张条件表（STATION_DESIGN.md 4.4）。

各模块登记自己的条件并随时更新真假；动作发起方只问 check(动作)，拿到
(允许?, 不满足的条件列表)。动作需要哪些条件写在 station.yaml 的 interlock.rules。
规则里引用了没人登记的条件时按不满足处理（宁可拒绝，也不放过）。
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass, field

from .bus import EventBus


@dataclass
class Condition:
    name: str
    owner: str
    description: str
    value: bool = False
    reason: str = ""
    since: float = field(default_factory=time.time)

    def as_dict(self) -> dict:
        return {
            "name": self.name, "owner": self.owner, "description": self.description,
            "value": self.value, "reason": self.reason, "since": self.since,
        }


class Interlock:
    def __init__(self, rules: dict[str, list[str]] | None = None, bus: EventBus | None = None):
        self.rules: dict[str, list[str]] = {k: list(v) for k, v in (rules or {}).items()}
        self.bus = bus
        self._conds: dict[str, Condition] = {}
        self._lock = threading.Lock()

    def register(self, name: str, owner: str, description: str, initial: bool = False,
                 reason: str = "") -> None:
        with self._lock:
            if name in self._conds:
                raise ValueError(f"互锁条件 {name} 已由 {self._conds[name].owner} 登记")
            self._conds[name] = Condition(name, owner, description, initial, reason)

    def set(self, name: str, value: bool, reason: str = "") -> None:
        with self._lock:
            cond = self._conds.get(name)
            if cond is None:
                raise KeyError(f"互锁条件 {name} 未登记")
            changed = cond.value != bool(value)
            cond.value = bool(value)
            cond.reason = reason
            if changed:
                cond.since = time.time()
            snapshot = cond.as_dict()
        if changed and self.bus is not None:
            self.bus.publish("interlock.changed", snapshot, source="interlock")

    def get(self, name: str) -> bool:
        with self._lock:
            cond = self._conds.get(name)
            return bool(cond and cond.value)

    def check(self, action: str, extra: list[str] | None = None) -> tuple[bool, list[dict]]:
        needed = list(self.rules.get(action, [])) + list(extra or [])
        failing = []
        with self._lock:
            for name in needed:
                cond = self._conds.get(name)
                if cond is None:
                    failing.append({"name": name, "description": "未登记", "reason": "没有模块登记这个条件"})
                elif not cond.value:
                    failing.append({"name": name, "description": cond.description, "reason": cond.reason})
        return (not failing, failing)

    def snapshot(self) -> dict:
        with self._lock:
            conds = {n: c.as_dict() for n, c in self._conds.items()}
        actions = {}
        for action in self.rules:
            ok, failing = self.check(action)
            actions[action] = {"allowed": ok, "failing": failing}
        return {"conditions": conds, "actions": actions}
