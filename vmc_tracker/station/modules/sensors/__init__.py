"""传感器目录与「启用」开关（STATION_DESIGN.md 10.1、10.2）。

P0 里相机、雷达都随 arm_stack（bringup）一起起：启用开关变成 bringup 的 enable_* 参数，
改了要重启 arm_stack 才生效（状态里标 pending_restart）。
手套和两只手同组（group: hands），由 linker_driver / glove_teleop 带起，一起开关。
"""

from __future__ import annotations

from typing import Any

from station.core.registry import Context, Module


class SensorsModule(Module):
    name = "sensors"

    async def start(self, ctx: Context) -> None:
        self.ctx = ctx
        sup = ctx.supervisor
        for svc in {s.get("service") for s in self.catalog_raw().values() if s.get("launch_arg")}:
            sup.cmd_hooks.setdefault(svc, []).append(lambda svc=svc: self.launch_args(svc))
        sup.enabled_hook = self.service_enabled
        ctx.registry.provide("sensors.catalog", self.catalog)

    def catalog_raw(self) -> dict[str, dict]:
        return self.ctx.config.sensors

    def _enabled_map(self) -> dict[str, bool]:
        return dict(self.ctx.config.state.get("sensors_enabled", {}))

    def is_enabled(self, sensor_id: str) -> bool:
        sensor = self.catalog_raw().get(sensor_id, {})
        if sensor.get("required"):
            return True
        return bool(self._enabled_map().get(sensor_id, sensor.get("default_enabled", True)))

    def service_enabled(self, service: str) -> bool:
        """服务对应的传感器全被停用时，一键启动跳过它。没有传感器指向的服务总是启用。"""
        mine = [sid for sid, s in self.catalog_raw().items() if s.get("service") == service]
        if not mine:
            return True
        return any(self.is_enabled(sid) for sid in mine)

    def launch_args(self, service: str) -> list[str]:
        args = []
        for sid, s in self.catalog_raw().items():
            if s.get("service") == service and s.get("launch_arg"):
                args.append(f"{s['launch_arg']}:={'true' if self.is_enabled(sid) else 'false'}")
        return args

    def set_enabled(self, sensor: str, enabled: bool) -> dict:
        cat = self.catalog_raw()
        if sensor not in cat:
            raise ValueError(f"未知传感器 {sensor}")
        if cat[sensor].get("required") and not enabled:
            raise ValueError(f"{cat[sensor].get('label', sensor)} 是必选的，不能关")
        group = cat[sensor].get("group")
        targets = [sid for sid, s in cat.items() if group and s.get("group") == group] or [sensor]
        state = self._enabled_map()
        for sid in targets:
            state[sid] = bool(enabled)
        self.ctx.config.set_state("sensors_enabled", state)
        self.ctx.bus.publish("sensors.changed", {"sensors": targets, "enabled": bool(enabled)},
                             source=self.name)
        return {"changed": targets, "enabled": bool(enabled)}

    def _pending_restart(self, sid: str, sensor: dict) -> bool:
        arg = sensor.get("launch_arg")
        svc = self.ctx.supervisor.services.get(sensor.get("service", ""))
        if not arg or svc is None or svc.state.value not in ("starting", "running", "unready"):
            return False
        want = f"{arg}:={'true' if self.is_enabled(sid) else 'false'}"
        return want not in svc.cmd

    def catalog(self) -> dict[str, dict[str, Any]]:
        out = {}
        for sid, s in self.catalog_raw().items():
            out[sid] = {
                "id": sid,
                "label": s.get("label", sid),
                "service": s.get("service"),
                "launch_arg": s.get("launch_arg"),
                "required": bool(s.get("required")),
                "group": s.get("group"),
                "enabled": self.is_enabled(sid),
                "pending_restart": self._pending_restart(sid, s),
                "device": s.get("device", {}),
                "streams": s.get("streams", {}) or {},
            }
        return out

    def status(self) -> dict:
        return {"sensors": self.catalog()}

    def actions(self) -> dict:
        return {"sensors.set_enabled": self.set_enabled}