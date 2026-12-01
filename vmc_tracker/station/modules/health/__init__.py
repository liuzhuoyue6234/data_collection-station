"""自检与运行监测（STATION_DESIGN.md 4.3 health、5 节独占资源、10 节传感器）。

自检结果每项：{id, group, label, level, detail, services, fix, action}
    level: ok / info / warn / error
    services: 这项问题会影响哪些服务
    action: 界面上可以一键执行的修复动作（例如清理上次遗留的进程）
自检只报告；真正拦住启动的是 supervisor 启动前的资源检查和互锁。

运行中每秒按 sensors.yaml 的期望频率检查各数据流（相机优先看 camera_info，体积小）。
"""

from __future__ import annotations

import asyncio
import json
import os
import time
from typing import Any

from station.core.env import find_package
from station.core.registry import Context, Module, run_blocking

from . import checks

ALIVE = {"starting", "running", "unready", "orphan", "external"}
OK, INFO, WARN, ERROR = "ok", "info", "warn", "error"


def _item(id_: str, group: str, label: str, level: str, detail: str = "",
          services: list[str] | None = None, fix: str = "", action: str = "") -> dict:
    return {"id": id_, "group": group, "label": label, "level": level, "detail": detail,
            "services": services or [], "fix": fix, "action": action}


def monitor_topic(stream: dict) -> str | None:
    topics = stream.get("topics") or []
    if stream.get("monitor") is False:
        return None
    if stream.get("monitor"):
        return stream["monitor"]
    for t in topics:
        if t.endswith("camera_info"):
            return t
    return topics[0] if topics else None


class HealthModule(Module):
    name = "health"

    def __init__(self) -> None:
        self.last_precheck: dict | None = None
        self.streams: dict[str, dict[str, dict]] = {}
        self._running_check: asyncio.Task | None = None
        self._task: asyncio.Task | None = None
        self._cancel = None
        self._mocap: dict | None = None
        self._mocap_t = 0.0

    async def start(self, ctx: Context) -> None:
        self.ctx = ctx
        ctx.interlock.register("mocap.ok", self.name, "动捕无 STALE", reason="还没收到 teleop_status")
        sub = ctx.registry.capability("ros.subscribe")
        if sub is not None:
            try:
                self._cancel = sub("/slimevr/teleop_status", "std_msgs/msg/String", self._on_status)
            except Exception:
                self._cancel = None
        self._task = asyncio.ensure_future(self._monitor_loop())

    async def stop(self) -> None:
        if self._task:
            self._task.cancel()
        if self._cancel:
            try:
                self._cancel()
            except Exception:
                pass

    def _on_status(self, msg: Any) -> None:
        try:
            self._mocap = (json.loads(msg.data) or {}).get("mocap")
            self._mocap_t = time.monotonic()
        except (ValueError, TypeError):
            pass

    # ================================================================ 自检
    async def precheck(self) -> dict:
        if self._running_check and not self._running_check.done():
            return await asyncio.shield(self._running_check)
        self._running_check = asyncio.ensure_future(self._precheck())
        return await asyncio.shield(self._running_check)

    async def _precheck(self) -> dict:
        t0 = time.time()
        self.ctx.bus.publish("health.precheck_started", {}, source=self.name)
        parts = await asyncio.gather(
            self._check_env(),
            self._check_processes(),
            self._check_devices(),
            self._check_slimevr(),
            self._check_gloves(),
            self._check_topics(),
            return_exceptions=True,
        )
        items: list[dict] = []
        for p in parts:
            if isinstance(p, BaseException):
                items.append(_item("internal", "自检", "自检内部错误", ERROR, repr(p)))
            else:
                items.extend(p)
        summary = {lvl: sum(1 for i in items if i["level"] == lvl) for lvl in (OK, INFO, WARN, ERROR)}
        self.last_precheck = {"t": t0, "duration_s": round(time.time() - t0, 1), "items": items,
                              "summary": summary}
        self.ctx.bus.publish("health.precheck_done", {"summary": summary}, source=self.name)
        return self.last_precheck

    def _service_alive(self, name: str) -> bool:
        svc = self.ctx.supervisor.services.get(name)
        return bool(svc and svc.state.value in ALIVE)

    # ---------------------------------------------------------------- 环境
    async def _check_env(self) -> list[dict]:
        cfg = self.ctx.config
        out = []
        errors = cfg.validate()
        out.append(_item("config", "环境", "配置文件", ERROR if errors else OK,
                         "；".join(errors) if errors else "station.yaml / sensors.yaml / hands.yaml 校验通过"))
        env = self.ctx.ros_env
        if env is None:
            out.append(_item("ros_env", "环境", "ROS 环境", ERROR, "没有组装出 ROS 环境，ROS 服务都起不来",
                             services=[n for n in self.ctx.supervisor.services]))
        else:
            warns = getattr(self.ctx, "ros_env_warnings", []) or []
            out.append(_item("ros_env", "环境", "ROS 环境", WARN if warns else OK,
                             "；".join(warns) if warns else
                             f"ROS_DISTRO={env.get('ROS_DISTRO', '?')}，ROS_DOMAIN_ID={env.get('ROS_DOMAIN_ID', '0')}"))
            missing = []
            for pkg, svc in (cfg.get("ros.required_packages", {}) or {}).items():
                if find_package(env, pkg) is None:
                    missing.append((pkg, svc))
            out.append(_item("ros_packages", "环境", "ROS 包", ERROR if missing else OK,
                             "缺少：" + "，".join(f"{p}（{s}）" for p, s in missing) if missing else "需要的包都找到了",
                             services=sorted({s for _, s in missing})))
        gw = self.ctx.registry.capability("ros.topics")
        out.append(_item("ros_gateway", "环境", "后端 ROS 节点", OK if gw else ERROR,
                         "已连接" if gw else "ros_gateway 不可用：就绪判断、话题监测、机械臂命令都用不了"))
        free = await run_blocking(checks.disk_free_gb, cfg.get("paths.data", "."))
        need = float(cfg.get("health.min_free_disk_gb", 20))
        out.append(_item("disk", "环境", "磁盘剩余", WARN if free < need else OK,
                         f"数据目录所在分区剩余 {free:.0f} GB" + (f"，低于 {need:.0f} GB" if free < need else "")))
        return out

    # ---------------------------------------------------------------- 进程与端口
    async def _check_processes(self) -> list[dict]:
        sup = self.ctx.supervisor
        out = []
        orphans = [n for n, s in sup.services.items() if s.state.value == "orphan"]
        if orphans:
            out.append(_item("orphans", "进程与端口", "上次遗留的服务", WARN,
                             "仍在运行：" + "，".join(orphans) + "。可以直接用，也可以先清理再重新启动",
                             services=orphans, fix="清理遗留进程", action="system.cleanup_orphans"))
        for name, svc in sup.services.items():
            if not sup.is_enabled(name):
                continue
            if svc.state.value in ALIVE:
                continue
            try:
                spec = sup.resolve(name)
            except Exception as exc:
                out.append(_item(f"conflict.{name}", "进程与端口", svc.label, ERROR, str(exc), [name]))
                continue
            conflicts = await run_blocking(sup.check_conflicts, name)
            if not conflicts:
                if spec.exclusive:
                    out.append(_item(f"conflict.{name}", "进程与端口", svc.label, OK,
                                     f"{len(spec.exclusive)} 项独占资源都空闲", [name]))
                continue
            busy = [c for c in conflicts if c["kind"] == "busy"]
            missing = [c for c in conflicts if c["kind"] == "missing"]
            other = [c for c in conflicts if c["kind"] == "error"]
            if spec.adopt_external and busy and not missing and not other:
                out.append(_item(f"conflict.{name}", "进程与端口", svc.label, INFO,
                                 f"外部已运行，将沿用：{busy[0]['detail']}", [name]))
                continue
            details = []
            for c in conflicts:
                d = c["detail"]
                if c["cmdlines"]:
                    d += "（" + "；".join(f"pid {p}: {cl[:90]}" for p, cl in zip(c["pids"], c["cmdlines"])) + "）"
                details.append(d)
            out.append(_item(f"conflict.{name}", "进程与端口", svc.label, ERROR, "；".join(details), [name],
                             fix="关掉占用的进程（手套旧 Web UI、单独开的 run_vmc_devices.sh 等）"
                             if busy else "检查设备连接和 hands.yaml 里的串口路径"))
        return out

    # ---------------------------------------------------------------- 设备
    async def _check_devices(self) -> list[dict]:
        catalog_fn = self.ctx.registry.capability("sensors.catalog")
        catalog = catalog_fn() if catalog_fn else {}
        usb = await run_blocking(checks.usb_devices)
        out: list[dict] = []
        rs_cache: dict[str, Any] = {}

        async def rs_serials() -> tuple[list[str] | None, str]:
            if "v" not in rs_cache:
                rs_cache["v"] = await run_blocking(checks.realsense_serials)
            return rs_cache["v"]

        async def one(sid: str, s: dict) -> dict | None:
            dev = s.get("device") or {}
            kind = dev.get("kind")
            label = s["label"]
            svc = s.get("service") or ""
            if not s["enabled"]:
                return _item(f"device.{sid}", "设备", label, INFO, "未启用，跳过", [svc])
            running = self._service_alive(svc)
            if kind == "ping":
                ok = await run_blocking(checks.ping, dev["host"])
                return _item(f"device.{sid}", "设备", label, OK if ok else ERROR,
                             f"{dev['host']} {'可以 ping 通' if ok else 'ping 不通'}", [svc],
                             "" if ok else "检查控制器电源和网线")
            if kind == "usb":
                hits = checks.find_usb(dev["vid"], dev.get("pid"), dev.get("serial"), usb)
                name = dev.get("label", f"USB {dev['vid']}")
                if hits:
                    h = hits[0]
                    slow = h["speed_mbps"] and float(h["speed_mbps"]) < 5000 and dev.get("expect_usb3")
                    return _item(f"device.{sid}", "设备", label, WARN if slow else OK,
                                 f"{name} 在 USB 口 {h['port']}（{h['speed_mbps']} Mbps）", [svc])
                level = dev.get("missing_level", ERROR)
                return _item(f"device.{sid}", "设备", label, level, f"没找到 {name}", [svc],
                             "检查 USB 连接")
            if kind == "realsense":
                if running:
                    return _item(f"device.{sid}", "设备", label, INFO, "驱动运行中，按话题频率判断", [svc])
                serials, why = await rs_serials()
                if serials is None:
                    n = len(checks.find_usb("8086", devices=usb))
                    return _item(f"device.{sid}", "设备", label, WARN,
                                 f"{why}；USB 上有 {n} 台 Intel 设备，无法按序列号确认", [svc])
                ok = dev["serial"] in serials
                return _item(f"device.{sid}", "设备", label, OK if ok else ERROR,
                             f"序列号 {dev['serial']} {'在线' if ok else '没找到'}（在线：{', '.join(serials) or '无'}）",
                             [svc], "" if ok else "相机拔掉了？不用的话在传感器里关掉")
            if kind == "udp_listen":
                if running:
                    return _item(f"device.{sid}", "设备", label, INFO, "驱动运行中，按话题频率判断", [svc])
                res = await run_blocking(checks.udp_listen, dev["host"], int(dev["port"]),
                                         float(dev.get("timeout_s", 1.5)))
                level = OK if res["ok"] else (WARN if res["ok"] is None else ERROR)
                return _item(f"device.{sid}", "设备", label, level, res["reason"], [svc],
                             "" if res["ok"] else "检查雷达电源、网线和本机 IP")
            if kind == "serial":
                path = dev.get("path", "")
                real = os.path.realpath(path) if path and os.path.exists(path) else ""
                where = f"{path} → {real}" if real and real != path else path
                if running:
                    return _item(f"device.{sid}", "设备", label, INFO, f"{where} 正被驱动使用", [svc])
                res = await run_blocking(checks.serial_openable, path)
                if res["ok"]:
                    return _item(f"device.{sid}", "设备", label, OK, f"{where} 可以打开", [svc])
                level = dev.get("missing_level", ERROR)
                fix = ("udev 固定名不存在：没装规则就执行 sudo station/config/udev/install.sh；"
                       "装了还没有，说明换了 USB 口，对照「串口清单」改规则里的 ID_PATH"
                       if path.startswith("/dev/hand_") or path.startswith("/dev/glove_")
                       else "插拔顺序变了？对照「串口清单」改 hands.yaml")
                if level == WARN and not os.path.exists(path):
                    fix = "未接入时可单侧遥操另一只手；需要因时手时再插上并确认 udev 固定名"
                return _item(f"device.{sid}", "设备", label, level, res["reason"], [svc], fix)
            if kind == "glove":
                return None  # 在 _check_gloves 里做
            return _item(f"device.{sid}", "设备", label, WARN, f"不认识的设备检查类型 {kind}", [svc])

        results = await asyncio.gather(*(one(sid, s) for sid, s in catalog.items()))
        out.extend(r for r in results if r is not None)

        rs_usb = checks.find_usb("8086", "0b3a", devices=usb)
        slow = [d for d in rs_usb if d["speed_mbps"] and float(d["speed_mbps"]) < 5000]
        if slow:
            out.append(_item("usb.realsense_speed", "设备", "RealSense USB 速率", WARN,
                             f"{len(slow)}/{len(rs_usb)} 台 RealSense 跑在 USB 2.0（"
                             + "，".join(f"{d['port']} {d['speed_mbps']} Mbps" for d in slow)
                             + "），彩色 + 深度同时出图带宽可能不够", fix="换到主板 USB 3 口或 USB 3 Hub"))

        inv = await run_blocking(checks.serial_inventory)
        hands = self.ctx.config.hands
        used = {}
        for k, h in hands.items():
            for key, what in (("serial", ""), ("glove_serial", " 的手套")):
                p = h.get(key)
                if p and os.path.exists(p):
                    used[os.path.realpath(p)] = f"{h.get('label', k)}{what}（{p}）"
        lines = []
        for d in inv:
            who = used.get(d["device"], "")
            lines.append(f"{d['device']}  USB 口 {d['usb_port'] or '?'}  {d['id'] or ''}" + (f"  ← {who}" if who else ""))
        out.append(_item("serial.inventory", "设备", "串口清单", INFO,
                         "\n".join(lines) if lines else "没有 USB 串口"))
        paths = [h.get("serial") for h in hands.values()]
        if len(paths) != len(set(paths)):
            out.append(_item("serial.duplicate", "设备", "灵巧手串口配置", ERROR,
                             "两只手配置成了同一个串口", ["linker_driver", "glove_teleop"],
                             "改 hands.yaml"))
        return out

    # ---------------------------------------------------------------- SlimeVR
    async def _check_slimevr(self) -> list[dict]:
        try:
            res = await self.ctx.registry.call("slimevr.check_config")
        except Exception as exc:
            return [_item("slimevr.config", "SlimeVR", "SlimeVR 配置", ERROR, str(exc), ["slimevr_server"])]
        out = []
        for it in res["items"]:
            hard = it["name"].startswith("vmc.") or it["name"] in ("追踪器部位分配", "配置文件")
            level = OK if it["ok"] else (ERROR if hard else WARN)
            detail = f"{it['actual']}" if it["ok"] else f"当前 {it['actual']}，应为 {it['expected']}"
            out.append(_item(f"slimevr.{it['name']}", "SlimeVR", it["name"], level, detail,
                             ["slimevr_server"], it.get("hint", "")))
        return out

    # ---------------------------------------------------------------- 手套
    async def _check_gloves(self) -> list[dict]:
        catalog_fn = self.ctx.registry.capability("sensors.catalog")
        catalog = catalog_fn() if catalog_fn else {}
        if catalog and not catalog.get("gloves", {}).get("enabled", True):
            return [_item("glove", "手套", "手套", INFO, "未启用，跳过")]
        out = []
        reg = self.ctx.registry
        calib = await reg.call("glove.check_calib")
        for hand, c in calib.items():
            level = {"ok": OK, "warn": WARN, "error": ERROR}[c["level"]]
            spans = "，".join(f"{s['channel']}:{abs(s['span']):.0f}" for s in c["spans"])
            detail = "；".join(c["problems"]) if c["problems"] else f"行程（通道:ADC）{spans}"
            out.append(_item(f"glove.calib.{hand}", "手套", f"标定文件 {c['label']}", level,
                             f"{c['file']}：{detail}", ["glove_teleop"],
                             "" if level == OK else "用手套标定重新生成（P1 向导；现在用旧 Web UI 或脚本菜单）"))
        probe = await reg.call("glove.probe")
        if probe.get("skipped"):
            out.append(_item("glove.probe", "手套", "手套在线", INFO, probe["skipped"], ["glove_teleop"]))
        elif probe.get("error"):
            out.append(_item("glove.probe", "手套", "手套在线", ERROR, probe["error"], ["glove_teleop"],
                             "8080 被占：关掉手套旧 Web UI 或单独开的 teleop-udp.py"))
        else:
            for hand, g in probe["gloves"].items():
                label = self.ctx.config.hands.get(hand, {}).get("label", hand)
                if probe["transport"] == "udp":
                    detail = (f"dev_id {g['dev_id']}：{g['rate_hz']} 帧/s，来自 {g['source']}" if g["online"]
                              else f"dev_id {g['dev_id']} 没有数据")
                else:
                    detail = (f"{g['port']}：{g['rate_hz']} 帧/s" if g["online"]
                              else g.get("error") or f"{g['port']} 没有合法帧")
                out.append(_item(f"glove.probe.{hand}", "手套", f"手套（{label}）", OK if g["online"] else WARN,
                                 detail, ["glove_teleop"], "" if g["online"] else "手套没电、没开或 dev_id 配错"))
            if probe.get("unknown_dev_ids"):
                out.append(_item("glove.unknown_ids", "手套", "未绑定的手套", WARN,
                                 f"收到 dev_id {probe['unknown_dev_ids']}，hands.yaml 里没有对应", ["glove_teleop"]))
        return out

    # ---------------------------------------------------------------- 话题核对
    async def _check_topics(self) -> list[dict]:
        topics_fn = self.ctx.registry.capability("ros.topics")
        catalog_fn = self.ctx.registry.capability("sensors.catalog")
        if not topics_fn or not catalog_fn:
            return []
        graph = topics_fn()
        out = []
        for sid, s in catalog_fn().items():
            if not s["enabled"] or not self._service_alive(s.get("service") or ""):
                continue
            want = [t for st in s["streams"].values() for t in st.get("topics", [])]
            missing = [t for t in want if t not in graph]
            out.append(_item(f"topics.{sid}", "话题", s["label"], WARN if missing else OK,
                             ("ROS 图里没有：" + "，".join(missing)) if missing else f"{len(want)} 个话题都在",
                             [s.get("service") or ""]))
        return out

    # ================================================================ 运行监测
    async def _monitor_loop(self) -> None:
        while True:
            try:
                self._monitor_once()
            except Exception:
                pass
            await asyncio.sleep(1.0)

    def _monitor_once(self) -> None:
        il = self.ctx.interlock
        if self._mocap is not None and time.monotonic() - self._mocap_t < 2.0:
            bad = [f"{side} {state}" for side, state in self._mocap.items() if state not in ("ok", "wrist-hold")]
            il.set("mocap.ok", not bad, "；".join(bad))
        else:
            il.set("mocap.ok", False, "没有 /slimevr/teleop_status")

        rate_fn = self.ctx.registry.capability("ros.topic_rate")
        catalog_fn = self.ctx.registry.capability("sensors.catalog")
        if not rate_fn or not catalog_fn:
            return
        ratio = float(self.ctx.config.get("health.rate_low_ratio", 0.6))
        new: dict[str, dict[str, dict]] = {}
        for sid, s in catalog_fn().items():
            if not s["enabled"] or not self._service_alive(s.get("service") or ""):
                continue
            for stream_name, stream in s["streams"].items():
                topic = monitor_topic(stream)
                if not topic:
                    continue
                rate = rate_fn(topic)
                hz = stream.get("hz")
                if rate is None:
                    state = "absent"
                elif rate <= 0.0:
                    state = "none"
                elif hz and rate < hz * ratio:
                    state = "low"
                else:
                    state = "ok"
                new.setdefault(sid, {})[stream_name] = {
                    "topic": topic, "rate": round(rate, 1) if rate is not None else None,
                    "expected": hz, "state": state}
                old = self.streams.get(sid, {}).get(stream_name, {}).get("state")
                if old is not None and old != state and state in ("low", "none"):
                    self.ctx.bus.publish("sensor.rate_low", {"sensor": sid, "stream": stream_name,
                                                             "topic": topic, "rate": rate, "expected": hz},
                                         source=self.name)
        self.streams = new

    def status(self) -> dict:
        return {"precheck": self.last_precheck, "streams": self.streams,
                "precheck_running": bool(self._running_check and not self._running_check.done())}

    def actions(self) -> dict:
        return {"health.precheck": self.precheck}
