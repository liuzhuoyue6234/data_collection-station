"""SlimeVR 适配（STATION_DESIGN.md 第 6 节）：启动、配置检查、reset 动作、Server 进程身份。

实际生效的配置是 server/desktop/vrconfig.yml（gradlew 的工作目录），不是 ~/.config 下那份。

reset 走 21110 的 WebSocket JSON 文本帧（WebSocketVRBridge.parseAction），立即执行、不走
GUI 的倒计时、没有回执；Mounting reset 在有追踪器 needReset 时会被静默拒绝（6.2）。
是否生效由 calibration 模块看骨骼判断。
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import yaml

from station.core import resources
from station.core.registry import Context, Module, run_blocking

RESET_ACTIONS = {"full": "full_calibrate", "mounting": "mounting_calibrate", "yaw": "calibrate",
                 "mounting_clear": "mounting_clear"}


def check_vrconfig(path: str | Path, expect: dict[str, Any]) -> dict:
    """返回 {path, ok, items: [{name, ok, actual, expected, hint}]}。"""
    path = Path(path)
    items: list[dict] = []
    if not path.is_file():
        return {"path": str(path), "ok": False,
                "items": [{"name": "配置文件", "ok": False, "actual": "不存在", "expected": str(path),
                           "hint": "SlimeVR Server 至少运行过一次才会生成"}]}
    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    except yaml.YAMLError as exc:
        return {"path": str(path), "ok": False,
                "items": [{"name": "配置文件", "ok": False, "actual": f"YAML 解析失败：{exc}",
                           "expected": "合法 YAML", "hint": ""}]}

    def add(name: str, actual: Any, expected: Any, hint: str = "") -> None:
        items.append({"name": name, "ok": actual == expected, "actual": actual,
                      "expected": expected, "hint": hint if actual != expected else ""})

    resets = data.get("resetsConfig") or {}
    add("resetsConfig.mode", resets.get("mode"), expect.get("reset_mode", "TPOSE_UP"),
        "Full reset 用 I 姿、Mounting reset 用 T 姿的前提；改了要同步改标定向导姿势")
    toggles = ((data.get("skeleton") or {}).get("toggles") or {})
    add("skeleton.toggles.enforceConstraints", toggles.get("enforceConstraints"),
        expect.get("enforce_constraints", False), "在 SlimeVR GUI 的骨骼设置里关掉 Enforce Constraints")
    vmc = data.get("vmc") or {}
    add("vmc.enabled", vmc.get("enabled"), expect.get("vmc_enabled", True), "在 SlimeVR GUI 里打开 VMC 输出")
    add("vmc.portOut", vmc.get("portOut"), expect.get("vmc_port_out", 39539), "vmc_receiver 监听 39539")
    add("vmc.address", vmc.get("address"), expect.get("vmc_address", "127.0.0.1"))

    trackers = data.get("trackers") or {}
    assigned: dict[str, list[str]] = {}
    for tid, t in trackers.items():
        des = (t or {}).get("designation")
        if des:
            assigned.setdefault(des, []).append(str(tid))
    want = list(expect.get("designations", []))
    missing = [d for d in want if d not in assigned]
    dup = sorted(d for d, ids in assigned.items() if d in want and len(ids) > 1)
    items.append({
        "name": "追踪器部位分配", "ok": not missing and not dup,
        "actual": f"已分配 {len([d for d in want if d in assigned])}/{len(want)}"
                  + (f"，缺 {', '.join(m.split(':')[-1] for m in missing)}" if missing else "")
                  + (f"，重复 {', '.join(d.split(':')[-1] for d in dup)}" if dup else ""),
        "expected": f"{len(want)} 个部位各一个",
        "hint": "在 SlimeVR GUI 里给追踪器分配部位" if missing or dup else "",
    })
    return {"path": str(path), "ok": all(i["ok"] for i in items), "items": items}


class SlimeVRModule(Module):
    name = "slimevr"

    async def start(self, ctx: Context) -> None:
        self.ctx = ctx
        self.last_check = self.check_config()
        ctx.registry.provide("slimevr.server_session", self.server_session_async)

    def check_config(self) -> dict:
        cfg = self.ctx.config
        self.last_check = check_vrconfig(cfg.get("paths.slimevr_vrconfig", ""),
                                         cfg.get("slimevr.expect", {}) or {})
        return self.last_check

    async def open_gui(self) -> dict:
        return await self.ctx.supervisor.start("slimevr_gui")

    def _ws_url(self) -> str:
        return str(self.ctx.config.get("skeleton.url", "ws://127.0.0.1:21110"))

    async def reset(self, kind: str) -> dict:
        """发 reset 动作。kind：full / mounting / yaw / mounting_clear。互锁要求机械臂在 STOP。"""
        import websockets

        if kind not in RESET_ACTIONS:
            raise ValueError(f"未知的 reset：{kind}（可选 {', '.join(RESET_ACTIONS)}）")
        name = RESET_ACTIONS[kind]
        try:
            async with websockets.connect(self._ws_url(), proxy=None, open_timeout=3) as ws:
                await ws.send(json.dumps({"type": "action", "name": name}))
        except OSError as exc:
            raise RuntimeError(f"连不上 SlimeVR（{self._ws_url()}）：{exc}") from exc
        self.ctx.bus.publish("slimevr.reset_sent", {"kind": kind, "action": name}, source=self.name)
        return {"sent": name}

    def server_session(self) -> dict | None:
        """当前监听 21110 的进程 {pid, start}。Server 重启后 start 会变，标定结果随之失效。"""
        port = int(self._ws_url().rsplit(":", 1)[-1].split("/")[0])
        pids = resources.listeners("tcp", port)
        if not pids:
            return None
        pid = min(pids)
        return {"pid": pid, "start": resources.start_ticks(pid)}

    async def server_session_async(self) -> dict | None:
        return await run_blocking(self.server_session)

    def status(self) -> dict:
        svc = self.ctx.supervisor.services.get("slimevr_server")
        gui = self.ctx.supervisor.services.get("slimevr_gui")
        return {
            "server_state": svc.state.value if svc else "unknown",
            "gui_state": gui.state.value if gui else "unknown",
            "config": self.last_check,
        }

    def actions(self) -> dict:
        return {"slimevr.check_config": self.check_config, "slimevr.open_gui": self.open_gui,
                "slimevr.reset": self.reset}