"""火柴人：SlimeVR 自己的骨架进 ROS（STATION_DESIGN.md 7.1、7.2）。

连 SlimeVR 的 SolarXR WebSocket（21110），开只含骨骼的数据流（约 30 Hz），换到 base_link 后发：
  /slimevr/skeleton/markers   MarkerArray：骨骼 LINE_LIST + 关节 SPHERE_LIST（左蓝、右红、躯干灰，
                              数据断了变黄）
  /tf                         base_link → slimevr_world（摆放）、slimevr_world → slimevr_skel/<部位>
  /station/compare/markers    在机械臂两肩画两层方向箭头：①SlimeVR 骨架（相对胸口）和
                              ②vmc_receiver 的 /slimevr/human_dirs，两者应重合（7.2）
别的模块经能力 skeleton.snapshot 取最新骨骼（base_link 方向），经事件 slimevr.reset_seen
得知 GUI / 快捷键 / 敲击做的 reset（WebSocket JSON 动作触发的 reset 没有通知）。
"""

from __future__ import annotations

import asyncio
import json
import logging
import time
from collections import deque
from typing import Any

import numpy as np

from station.core.registry import Context, Module

from . import geometry as geo
from .solarxr import parse_bundle, start_feed_message

log = logging.getLogger("station.skeleton")

COLORS = {"left": (0.2, 0.45, 1.0), "right": (1.0, 0.25, 0.2), "center": (0.6, 0.6, 0.6)}
STALE_COLOR = (1.0, 0.85, 0.1)
ARM_PARTS = {"left": ("LEFT_UPPER_ARM", "LEFT_LOWER_ARM"), "right": ("RIGHT_UPPER_ARM", "RIGHT_LOWER_ARM")}


class SkeletonModule(Module):
    name = "skeleton"

    def __init__(self) -> None:
        self.bones: dict[str, dict] = {}
        self.bones_t: float | None = None
        self.raw: list[dict] = []
        self.connected = False
        self.error = ""
        self.rx_times: deque[float] = deque(maxlen=200)
        self.resets_seen: deque[dict] = deque(maxlen=20)
        self.human_dirs: dict | None = None
        self.human_dirs_t: float | None = None
        self.frame: geo.SlimeFrame | None = None
        self._task: asyncio.Task | None = None
        self._pub_task: asyncio.Task | None = None
        self._cancel = None
        self._marker_cls: dict[str, Any] = {}

    # ------------------------------------------------------------ 生命周期
    async def start(self, ctx: Context) -> None:
        self.ctx = ctx
        self.cfg = ctx.config.get("skeleton", {}) or {}
        self.frame = geo.SlimeFrame(self.cfg.get("slimevr_to_base"), self.yaw_deg())
        ctx.registry.provide("skeleton.snapshot", self.snapshot)
        ctx.registry.provide("skeleton.ui_bones", self.ui_bones)
        ctx.registry.provide("skeleton.frame", lambda: self.frame)
        sub = ctx.registry.capability("ros.subscribe")
        if sub is not None:
            try:
                self._cancel = sub("/slimevr/human_dirs", "std_msgs/msg/String", self._on_human_dirs)
            except Exception as exc:
                log.warning("订阅 /slimevr/human_dirs 失败：%s", exc)
        self._task = asyncio.ensure_future(self._client_loop())
        self._pub_task = asyncio.ensure_future(self._publish_loop())

    async def stop(self) -> None:
        for t in (self._task, self._pub_task):
            if t:
                t.cancel()
        if self._cancel:
            try:
                self._cancel()
            except Exception:
                pass

    # ------------------------------------------------------------ 配置与状态
    def yaw_deg(self) -> float:
        st = self.ctx.config.state.get("skeleton", {}) or {}
        return float(st.get("yaw_deg", self.cfg.get("yaw_deg", 0.0)))

    def set_yaw(self, yaw_deg: float, why: str = "") -> dict:
        st = dict(self.ctx.config.state.get("skeleton", {}) or {})
        st["yaw_deg"] = round(float(yaw_deg), 2)
        self.ctx.config.set_state("skeleton", st)
        assert self.frame is not None
        self.frame.yaw_deg = st["yaw_deg"]
        self.ctx.bus.publish("skeleton.yaw", {"yaw_deg": st["yaw_deg"], "why": why}, source=self.name)
        return {"yaw_deg": st["yaw_deg"]}

    def mode(self) -> str:
        st = self.ctx.config.state.get("skeleton", {}) or {}
        return str(st.get("placement", self.cfg.get("placement", "side")))

    def set_placement(self, placement: str) -> dict:
        if placement not in ("side", "overlay"):
            raise ValueError("placement 只能是 side（并排）或 overlay（叠加）")
        st = dict(self.ctx.config.state.get("skeleton", {}) or {})
        st["placement"] = placement
        self.ctx.config.set_state("skeleton", st)
        return {"placement": placement}

    def rate_hz(self) -> float:
        now = time.monotonic()
        n = sum(1 for t in self.rx_times if now - t < 2.0)
        return n / 2.0

    def fresh(self, max_age_s: float = 0.5) -> bool:
        return self.bones_t is not None and time.monotonic() - self.bones_t < max_age_s

    def snapshot(self) -> dict:
        """{t: monotonic, bones: {部位: {...}}, fresh}。bones 是 base_link 方向（未摆放）。"""
        return {"t": self.bones_t, "bones": self.bones, "fresh": self.fresh(),
                "human_dirs": self.human_dirs if self._human_dirs_fresh() else None}

    def ui_bones(self) -> dict:
        """上位机 3D 火柴人用：已摆放的 head/tail（米），可 JSON 序列化。"""
        show = set(self.cfg.get("parts") or [])
        bones = {k: v for k, v in self.bones.items() if not show or k in show}
        out: list[dict] = []
        if bones:
            ref, scale, _origin = geo.placement(
                self.bones, self.mode(), self.cfg["robot_shoulders"],
                self.cfg.get("side_offset", [0.0, 1.0, 0.0]))
            for part, b in bones.items():
                head = scale * (np.asarray(b["head"], dtype=float) - ref)
                tail = scale * (np.asarray(b["tail"], dtype=float) - ref)
                out.append({
                    "part": part, "side": b["side"],
                    "head": [round(float(v), 4) for v in head],
                    "tail": [round(float(v), 4) for v in tail],
                    "length": round(float(b["length"]) * float(scale), 4),
                })
        age = (time.monotonic() - self.bones_t) if self.bones_t else None
        return {
            "connected": self.connected, "fresh": self.fresh(), "stale": not self.fresh(),
            "rate_hz": round(self.rate_hz(), 1),
            "age_s": round(age, 2) if age is not None else None,
            "placement": self.mode(), "bones": out,
        }

    def _human_dirs_fresh(self) -> bool:
        return self.human_dirs_t is not None and time.monotonic() - self.human_dirs_t < 0.5

    def _on_human_dirs(self, msg: Any) -> None:
        try:
            self.human_dirs = json.loads(msg.data)
            self.human_dirs_t = time.monotonic()
        except (ValueError, TypeError):
            pass

    # ------------------------------------------------------------ SolarXR 客户端
    def _url(self) -> str:
        return str(self.cfg.get("url", "ws://127.0.0.1:21110"))

    async def _client_loop(self) -> None:
        import websockets

        interval = int(self.cfg.get("min_interval_ms", 33))
        while True:
            try:
                async with websockets.connect(self._url(), proxy=None, max_size=None,
                                              open_timeout=3, ping_interval=None) as ws:
                    await ws.send(start_feed_message(interval))
                    self.connected = True
                    self.error = ""
                    self.ctx.bus.publish("skeleton.connected", {"url": self._url()}, source=self.name)
                    async for data in ws:
                        if isinstance(data, str):
                            continue
                        self._on_bundle(data)
            except asyncio.CancelledError:
                raise
            except Exception as exc:
                if self.connected:
                    self.ctx.bus.publish("skeleton.disconnected", {"error": str(exc)}, source=self.name)
                self.error = f"{type(exc).__name__}: {exc}"
            self.connected = False
            await asyncio.sleep(2.0)

    def _on_bundle(self, data: bytes) -> None:
        try:
            bones, resets = parse_bundle(data)
        except Exception as exc:
            self.error = f"解析 SolarXR 失败：{exc}"
            return
        for r in resets:
            r["t"] = time.time()
            self.resets_seen.appendleft(r)
            self.ctx.bus.publish("slimevr.reset_seen", r, source=self.name)
        if bones:
            assert self.frame is not None
            self.raw = bones
            self.bones = self.frame.convert(bones)
            self.bones_t = time.monotonic()
            self.rx_times.append(self.bones_t)

    # ------------------------------------------------------------ ROS 发布
    async def _publish_loop(self) -> None:
        hz = float(self.cfg.get("publish_hz", 30.0))
        while True:
            await asyncio.sleep(1.0 / hz)
            if not self.bones:
                continue
            try:
                self._publish()
            except Exception as exc:
                self.error = f"发布出错：{exc}"

    def _cls(self, type_name: str) -> Any:
        if type_name not in self._marker_cls:
            fn = self.ctx.registry.capability("ros.message")
            if fn is None:
                raise RuntimeError("ROS 不可用")
            self._marker_cls[type_name] = fn(type_name)
        return self._marker_cls[type_name]

    def _publish(self) -> None:
        reg = self.ctx.registry
        pub, now_fn = reg.capability("ros.publish"), reg.capability("ros.now")
        if pub is None or now_fn is None:
            return
        stamp = now_fn()
        Marker = self._cls("visualization_msgs/msg/Marker")
        MarkerArray = self._cls("visualization_msgs/msg/MarkerArray")
        Point = self._cls("geometry_msgs/msg/Point")
        ColorRGBA = self._cls("std_msgs/msg/ColorRGBA")
        TransformStamped = self._cls("geometry_msgs/msg/TransformStamped")
        TFMessage = self._cls("tf2_msgs/msg/TFMessage")

        show = set(self.cfg.get("parts") or [])
        bones = {k: v for k, v in self.bones.items() if not show or k in show}
        ref, scale, origin = geo.placement(self.bones, self.mode(), self.cfg["robot_shoulders"],
                                           self.cfg.get("side_offset", [0.0, 1.0, 0.0]))
        stale = not self.fresh()

        def place(p: np.ndarray) -> np.ndarray:
            return scale * (np.asarray(p) - ref)

        def point(p: np.ndarray) -> Any:
            return Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))

        def color(side: str, alpha: float = 1.0) -> Any:
            r, g, b = STALE_COLOR if stale else COLORS[side]
            return ColorRGBA(r=r, g=g, b=b, a=alpha)

        lines = Marker(ns="skeleton", id=0, type=Marker.LINE_LIST, action=Marker.ADD)
        lines.header.frame_id = "slimevr_world"
        lines.header.stamp = stamp
        lines.scale.x = 0.025 * scale
        lines.pose.orientation.w = 1.0
        joints = Marker(ns="skeleton", id=1, type=Marker.SPHERE_LIST, action=Marker.ADD)
        joints.header = lines.header
        joints.scale.x = joints.scale.y = joints.scale.z = 0.045 * scale
        joints.pose.orientation.w = 1.0
        for part, b in bones.items():
            head, tail = place(b["head"]), place(b["tail"])
            joints.points.append(point(head))
            joints.colors.append(color(b["side"]))
            if b["length"] > 1e-3:
                lines.points.extend([point(head), point(tail)])
                lines.colors.extend([color(b["side"]), color(b["side"])])
        pub("/slimevr/skeleton/markers", "visualization_msgs/msg/MarkerArray", MarkerArray(markers=[lines, joints]))

        tfs = []
        world = TransformStamped()
        world.header.stamp = stamp
        world.header.frame_id = "base_link"
        world.child_frame_id = "slimevr_world"
        world.transform.translation.x, world.transform.translation.y, world.transform.translation.z = (
            float(v) for v in origin)
        world.transform.rotation.w = 1.0
        tfs.append(world)
        for part, b in bones.items():
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = "slimevr_world"
            t.child_frame_id = f"slimevr_skel/{part.lower()}"
            p = place(b["head"])
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (float(v) for v in p)
            q = geo.mat_to_quat(b["rot"])
            t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q
            tfs.append(t)
        pub("/tf", "tf2_msgs/msg/TFMessage", TFMessage(transforms=tfs))

        pub("/station/compare/markers", "visualization_msgs/msg/MarkerArray",
            MarkerArray(markers=self._compare_markers(Marker, Point, ColorRGBA, stamp)))

    def _compare_markers(self, Marker: Any, Point: Any, ColorRGBA: Any, stamp: Any) -> list:
        """机械臂两肩处：①SlimeVR 相对胸口的大臂 / 小臂方向（细、实色），②human_dirs（粗、半透明绿）。"""
        assert self.frame is not None
        out = []
        hd = (self.human_dirs or {}).get("sides", {}) if self._human_dirs_fresh() else {}
        shoulders = self.cfg["robot_shoulders"]
        for i, (side, (upper, lower)) in enumerate(ARM_PARTS.items()):
            s = np.asarray(shoulders[side], dtype=float)
            layers = []
            u1 = self.frame.chest_relative(self.bones, upper)
            f1 = self.frame.chest_relative(self.bones, lower)
            if u1 is not None and f1 is not None:
                r, g, b = COLORS[side]
                layers.append(("slimevr", u1, f1, ColorRGBA(r=r, g=g, b=b, a=1.0), 0.012))
            d2 = hd.get(side.capitalize())
            if d2:
                layers.append(("receiver", np.asarray(d2["u"]), np.asarray(d2["f"]),
                               ColorRGBA(r=0.1, g=0.9, b=0.3, a=0.45), 0.03))
            for j, (ns, u, f, col, width) in enumerate(layers):
                e = s + 0.28 * geo.unit(u)
                w = e + 0.31 * geo.unit(f)
                m = Marker(ns=f"compare_{ns}", id=i, type=Marker.LINE_STRIP, action=Marker.ADD)
                m.header.frame_id = "base_link"
                m.header.stamp = stamp
                m.scale.x = width
                m.pose.orientation.w = 1.0
                m.color = col
                m.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in (s, e, w)]
                m.lifetime.nanosec = 500_000_000
                out.append(m)
        return out

    # ------------------------------------------------------------ 状态与动作
    def status(self) -> dict:
        age = (time.monotonic() - self.bones_t) if self.bones_t else None
        return {
            "connected": self.connected, "url": self._url(), "error": self.error,
            "rate_hz": self.rate_hz(), "age_s": round(age, 2) if age is not None else None,
            "bones": len(self.bones), "placement": self.mode(),
            "yaw_deg": self.frame.yaw_deg if self.frame else None,
            "human_dirs_fresh": self._human_dirs_fresh(),
            "resets_seen": list(self.resets_seen)[:5],
        }

    def actions(self) -> dict:
        return {"skeleton.set_placement": self.set_placement,
                "skeleton.set_yaw": lambda yaw_deg: self.set_yaw(yaw_deg, "手动")}
