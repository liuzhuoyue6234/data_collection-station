"""外参 / 安装位姿编辑（P3 方案 A）。

默认值：相机 / 雷达在 config/extrinsics.yaml；灵巧手在 hands.yaml 的 mount_xyz_rpy。
界面修改写入 data/extrinsics_overrides.yaml，extrinsics_tf 节点热重载后重发 /tf_static。
"""

from __future__ import annotations

import sys
from pathlib import Path
from typing import Any

import yaml

from station.core.registry import Context, Module

_NODES = Path(__file__).resolve().parents[2] / "nodes"
if str(_NODES) not in sys.path:
    sys.path.insert(0, str(_NODES))
from hand_mapping import load_hands_yaml  # noqa: E402

CONFIG_NAME = "extrinsics.yaml"


class ExtrinsicsModule(Module):
    name = "extrinsics"

    async def start(self, ctx: Context) -> None:
        self.ctx = ctx
        root = Path(__file__).resolve().parents[2]
        self.config_path = root / "config" / CONFIG_NAME
        self.hands_path = root / "config" / "hands.yaml"
        self.overrides_path = Path(ctx.config.get("paths.data", "station/data")) / "extrinsics_overrides.yaml"
        if not self.overrides_path.is_file():
            self._write_overrides({"frames": {}, "hands": {}})

    def _load(self, path: Path) -> dict:
        if not path.is_file():
            return {}
        with path.open(encoding="utf-8") as f:
            return yaml.safe_load(f) or {}

    def _write_overrides(self, data: dict) -> None:
        self.overrides_path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.overrides_path.with_suffix(".tmp")
        tmp.write_text(yaml.safe_dump(data, allow_unicode=True, sort_keys=False), encoding="utf-8")
        tmp.replace(self.overrides_path)

    def _overrides(self) -> dict:
        return self._load(self.overrides_path)

    def catalog(self) -> list[dict[str, Any]]:
        base = self._load(self.config_path)
        over = self._overrides()
        out = []
        for fid, spec in (base.get("frames") or {}).items():
            o = (over.get("frames") or {}).get(fid) or {}
            xyz = list(o.get("xyz_rpy") or spec.get("xyz_rpy") or [0, 0, 0, 0, 0, 0])
            out.append({
                "id": fid, "kind": "sensor", "label": spec.get("label", fid),
                "parent": o.get("parent") or spec.get("parent"),
                "child": o.get("child") or spec.get("child"),
                "xyz_rpy": [float(v) for v in xyz],
                "overridden": bool(o.get("xyz_rpy")),
                "default_xyz_rpy": [float(v) for v in (spec.get("xyz_rpy") or [])],
            })
        hands = load_hands_yaml(str(self.hands_path)).get("hands", {}) or {}
        for hid in base.get("hands") or []:
            h = hands.get(hid) or {}
            if not h:
                continue
            o = (over.get("hands") or {}).get(hid) or {}
            default = [float(v) for v in (h.get("mount_xyz_rpy") or [0, 0, 0, 0, 0, 0])]
            xyz = [float(v) for v in (o.get("xyz_rpy") or default)]
            out.append({
                "id": f"hand_{hid}", "kind": "hand", "hand": hid,
                "label": h.get("label", hid),
                "parent": o.get("parent") or h.get("mount_parent"),
                "child": o.get("child") or (h.get("urdf") or {}).get("root_link"),
                "xyz_rpy": xyz, "overridden": bool(o.get("xyz_rpy")),
                "default_xyz_rpy": default,
            })
        return out

    def set_frame(self, id: str, xyz_rpy: list[float]) -> dict:
        if len(xyz_rpy) != 6:
            raise ValueError("xyz_rpy 需要 6 个数：[x, y, z, roll, pitch, yaw]")
        vals = [float(v) for v in xyz_rpy]
        over = self._overrides()
        over.setdefault("frames", {})
        over.setdefault("hands", {})
        if id.startswith("hand_"):
            hid = id[len("hand_"):]
            over["hands"][hid] = {**(over["hands"].get(hid) or {}), "xyz_rpy": vals}
        else:
            over["frames"][id] = {**(over["frames"].get(id) or {}), "xyz_rpy": vals}
        self._write_overrides(over)
        self.ctx.bus.publish("extrinsics.changed", {"id": id}, source=self.name)
        return {"id": id, "xyz_rpy": vals}

    def reset_frame(self, id: str) -> dict:
        over = self._overrides()
        if id.startswith("hand_"):
            (over.get("hands") or {}).pop(id[len("hand_"):], None)
        else:
            (over.get("frames") or {}).pop(id, None)
        self._write_overrides(over)
        self.ctx.bus.publish("extrinsics.changed", {"id": id, "reset": True}, source=self.name)
        return {"id": id, "reset": True}

    def reset_all(self) -> dict:
        self._write_overrides({"frames": {}, "hands": {}})
        self.ctx.bus.publish("extrinsics.changed", {"reset_all": True}, source=self.name)
        return {"reset_all": True}

    def status(self) -> dict:
        svc = self.ctx.supervisor.services.get("extrinsics_tf")
        return {"frames": self.catalog(), "overrides": str(self.overrides_path),
                "service_state": svc.state.value if svc else "missing"}

    def actions(self) -> dict:
        return {"extrinsics.set_frame": self.set_frame, "extrinsics.reset_frame": self.reset_frame,
                "extrinsics.reset_all": self.reset_all}