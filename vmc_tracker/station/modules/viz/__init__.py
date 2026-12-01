"""显示选择与 /viz 转发（STATION_DESIGN.md 10.2、13）。

勾选存在 data/state.json 的 sensors_display。viz_relay 子进程读 data/run/viz_relays.yaml，
关掉的流从配置里删掉 → 节点退订，不占带宽。Foxglove 布局绑 /viz/<传感器>/<流>。
"""

from __future__ import annotations

import logging
from pathlib import Path
from typing import Any

import yaml

from station.core.registry import Context, Module

log = logging.getLogger("station.viz")

# 默认打开的显示流（其余默认关）。腕部 RealSense 双路红外都开，Foxglove 里自选看哪路。
DEFAULT_ON = {
    "head_camera.color",
    "left_wrist_camera.infra1", "left_wrist_camera.infra2",
    "right_wrist_camera.infra1", "right_wrist_camera.infra2",
    "lidar.points",
}


def stream_max_hz(stream_id: str, stream: dict, cfg: dict) -> float:
    rates = cfg.get("rates") or {}
    name = stream_id.split(".", 1)[-1]
    if name in ("color", "depth") or name.startswith("infra"):
        return float(rates.get("image_hz", 10))
    if name in ("points",):
        return float(rates.get("points_hz", 5))
    hz = stream.get("hz")
    if hz:
        return min(float(hz), float(rates.get("other_hz", 30)))
    return float(rates.get("other_hz", 30))


def dst_topics(sensor: str, stream: str, topics: list[str]) -> list[dict[str, str]]:
    """主话题 → /viz/<sensor>/<stream>；其余 → /viz/<sensor>/<stream>/<末段>。"""
    out = []
    for i, src in enumerate(topics):
        if i == 0:
            dst = f"/viz/{sensor}/{stream}"
        else:
            suffix = src.rstrip("/").rsplit("/", 1)[-1]
            dst = f"/viz/{sensor}/{stream}/{suffix}"
        out.append({"src": src, "dst": dst})
    return out


class VizModule(Module):
    name = "viz"

    async def start(self, ctx: Context) -> None:
        self.ctx = ctx
        self.cfg = ctx.config.get("viz", {}) or {}
        run = Path(ctx.config.get("paths.data", "station/data")) / "run"
        run.mkdir(parents=True, exist_ok=True)
        self.config_path = run / "viz_relays.yaml"
        if "sensors_display" not in ctx.config.state:
            self._save_map({sid: True for sid in DEFAULT_ON})
        self._write_config()
        ctx.bus.subscribe("sensors.changed", lambda _e: self._write_config())
        ctx.registry.provide("viz.selection", self.selection)

    async def stop(self) -> None:
        pass

    def _map(self) -> dict[str, bool]:
        return dict(self.ctx.config.state.get("sensors_display", {}) or {})

    def _save_map(self, m: dict[str, bool]) -> None:
        self.ctx.config.set_state("sensors_display", m)

    def is_displayed(self, stream_id: str) -> bool:
        m = self._map()
        if stream_id in m:
            return bool(m[stream_id])
        return stream_id in DEFAULT_ON

    def catalog(self) -> dict[str, dict]:
        sens = self.ctx.registry.capability("sensors.catalog")
        cat = sens() if sens else {}
        out = {}
        for sid, s in cat.items():
            for name, info in (s.get("streams") or {}).items():
                stream_id = f"{sid}.{name}"
                topics = list(info.get("topics") or [])
                out[stream_id] = {
                    "id": stream_id, "sensor": sid, "stream": name,
                    "sensor_label": s.get("label", sid),
                    "enabled": bool(s.get("enabled", True)),
                    "display": self.is_displayed(stream_id) and bool(s.get("enabled", True)),
                    "topics": topics,
                    "max_hz": stream_max_hz(stream_id, info, self.cfg),
                    "dst": [t["dst"] for t in dst_topics(sid, name, topics)],
                }
        return out

    def selection(self) -> dict[str, bool]:
        return {k: v["display"] for k, v in self.catalog().items()}

    def set_stream(self, stream: str, display: bool) -> dict:
        cat = self.catalog()
        if stream not in cat:
            raise ValueError(f"未知数据流 {stream}")
        if display and not cat[stream]["enabled"]:
            raise ValueError(f"{stream} 对应传感器未启用，不能打开显示")
        m = self._map()
        m[stream] = bool(display)
        self._save_map(m)
        self._write_config()
        self.ctx.bus.publish("viz.changed", {"stream": stream, "display": bool(display)}, source=self.name)
        return {"stream": stream, "display": bool(display), "dst": cat[stream]["dst"]}

    def set_defaults(self) -> dict:
        self._save_map({sid: True for sid in DEFAULT_ON})
        self._write_config()
        return {"display": sorted(DEFAULT_ON)}

    def _write_config(self) -> None:
        relays = []
        for sid, info in self.catalog().items():
            if not info["display"] or not info["topics"]:
                continue
            relays.append({
                "id": sid,
                "max_hz": info["max_hz"],
                "topics": dst_topics(info["sensor"], info["stream"], info["topics"]),
            })
        payload = {"relays": relays}
        text = yaml.safe_dump(payload, allow_unicode=True, sort_keys=False)
        self.config_path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.config_path.with_suffix(".tmp")
        tmp.write_text(text, encoding="utf-8")
        tmp.replace(self.config_path)
        log.debug("viz 配置已写 %s（%d 路）", self.config_path, len(relays))

    def status(self) -> dict[str, Any]:
        streams = self.catalog()
        on = [s for s, v in streams.items() if v["display"]]
        svc = self.ctx.supervisor.services.get("viz_relay")
        return {
            "streams": list(streams.values()),
            "active": on,
            "config": str(self.config_path),
            "relay_state": svc.state.value if svc else "missing",
        }

    def actions(self) -> dict:
        return {"viz.set_stream": self.set_stream, "viz.set_defaults": self.set_defaults}