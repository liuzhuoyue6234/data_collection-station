"""NiceGUI 控制面板（STATION_DESIGN.md 3.1）：python -m station.ui

只调用 station API、显示 API 给的状态。不在这里写业务判断：按钮能不能点、为什么不能点，
都来自 API 返回的互锁结果。
"""

from __future__ import annotations

import argparse
import hashlib
import json
import time
import uuid
from typing import Any, Callable

import httpx
from nicegui import ui

API = "http://127.0.0.1:8790"

APP_NAME = "数据采集系统"

STATE_STYLE = {
    "running": ("positive", "运行"),
    "starting": ("info", "启动中"),
    "stopping": ("info", "停止中"),
    "unready": ("warning", "未就绪"),
    "failed": ("negative", "失败"),
    "blocked": ("negative", "受阻"),
    "external": ("teal", "外部运行"),
    "orphan": ("purple", "遗留"),
    "stopped": ("grey", "已停止"),
}
LEVEL_STYLE = {"ok": ("positive", "check_circle"), "info": ("grey", "info"),
               "warn": ("warning", "warning"), "error": ("negative", "error")}
STREAM_STYLE = {"ok": "positive", "low": "warning", "none": "negative", "absent": "negative"}
MODE_STYLE = {"run": ("positive", "RUN 跟随中"), "stop": ("grey", "STOP 原地保持"),
              "home": ("info", "HOME 回停靠"), None: ("grey", "未知")}

# 火柴人侧别颜色（与 ROS Marker 左蓝右红一致）；ROS Z-up → Three.js Y-up。
SKEL_SIDE_COLOR = {"left": "#3b9eff", "right": "#ff5a4a", "center": "#9aa4b2", "stale": "#eab308"}
TECH_CSS = """
:root {
  --ds-bg: #070b14;
  --ds-panel: rgba(12, 22, 40, 0.92);
  --ds-panel-2: rgba(16, 28, 48, 0.95);
  --ds-border: rgba(56, 189, 248, 0.22);
  --ds-cyan: #38bdf8;
  --ds-cyan-dim: rgba(56, 189, 248, 0.14);
  --ds-text: #e8eef8;
  --ds-muted: #8b9bb8;
  --ds-grid: rgba(56, 189, 248, 0.06);
}
body, .q-page, .nicegui-content {
  background:
    radial-gradient(1200px 600px at 10% -10%, rgba(14, 165, 233, 0.16), transparent 55%),
    radial-gradient(900px 500px at 90% 0%, rgba(99, 102, 241, 0.12), transparent 50%),
    linear-gradient(180deg, #0a1220 0%, var(--ds-bg) 40%, #05080f 100%) !important;
  color: var(--ds-text);
  font-family: "Segoe UI", "PingFang SC", "Noto Sans SC", sans-serif;
}
body::before {
  content: "";
  pointer-events: none;
  position: fixed; inset: 0; z-index: 0;
  background-image:
    linear-gradient(var(--ds-grid) 1px, transparent 1px),
    linear-gradient(90deg, var(--ds-grid) 1px, transparent 1px);
  background-size: 48px 48px;
  mask-image: radial-gradient(ellipse at center, black 30%, transparent 75%);
}
.nicegui-content { position: relative; z-index: 1; }
.q-header.ds-header {
  background: linear-gradient(90deg, rgba(8,14,28,0.96), rgba(12,28,52,0.92), rgba(8,14,28,0.96)) !important;
  border-bottom: 1px solid var(--ds-border);
  box-shadow: 0 0 24px rgba(56, 189, 248, 0.08);
  backdrop-filter: blur(10px);
}
.ds-brand {
  letter-spacing: 0.12em;
  text-transform: none;
  background: linear-gradient(90deg, #e8eef8, var(--ds-cyan));
  -webkit-background-clip: text; background-clip: text; color: transparent;
  text-shadow: 0 0 18px rgba(56, 189, 248, 0.25);
}
.ds-card, .q-card {
  background: var(--ds-panel) !important;
  border: 1px solid var(--ds-border) !important;
  border-radius: 10px !important;
  box-shadow: 0 0 0 1px rgba(56,189,248,0.04), 0 12px 40px rgba(0,0,0,0.35) !important;
  color: var(--ds-text);
}
.ds-card .text-lg, .q-card .text-lg { color: var(--ds-cyan); letter-spacing: 0.04em; }
.q-tab-panels, .q-tab-panel { background: transparent !important; }
.q-tabs {
  background: var(--ds-panel-2);
  border: 1px solid var(--ds-border);
  border-radius: 10px;
}
.q-tab { color: var(--ds-muted) !important; }
.q-tab--active { color: var(--ds-cyan) !important; }
.q-tab__indicator { background: var(--ds-cyan) !important; }
.q-field__native, .q-field__input, .q-field__label, .q-placeholder { color: var(--ds-text) !important; }
.q-field--outlined .q-field__control:before { border-color: var(--ds-border) !important; }
.q-badge { font-size: 12px; letter-spacing: 0.03em; }
.ds-skel-meta { color: var(--ds-muted); font-size: 12px; }
.ds-skel-frame {
  border: 1px solid var(--ds-border);
  border-radius: 8px;
  overflow: hidden;
  box-shadow: inset 0 0 40px rgba(56, 189, 248, 0.06);
}
.q-log { background: rgba(4, 8, 16, 0.85) !important; color: #b7c5db !important;
  border: 1px solid var(--ds-border); border-radius: 8px; }
a { color: var(--ds-cyan); }
"""


class Api:
    def __init__(self, base: str):
        # trust_env=False：本机常设 http_proxy，访问 127.0.0.1 不能走代理。
        self.client = httpx.AsyncClient(base_url=base, timeout=httpx.Timeout(10.0, read=60.0), trust_env=False)

    async def get(self, path: str, **params: Any) -> Any:
        r = await self.client.get(path, params=params or None)
        r.raise_for_status()
        return r.json()

    async def post(self, path: str, body: dict | None = None, timeout: float | None = None) -> httpx.Response:
        return await self.client.post(path, json=body or {}, timeout=timeout or 60.0)


api: Api | None = None
UI_PREFS: dict[str, Any] = {"thumb": False}
BEEP_JS = """(() => { try { const c = new (window.AudioContext || window.webkitAudioContext)();
  const o = c.createOscillator(); const g = c.createGain(); o.frequency.value = %d; o.connect(g); g.connect(c.destination);
  g.gain.value = 0.15; o.start(); o.stop(c.currentTime + %f); } catch (e) {} })()"""


def _digest(obj: Any) -> str:
    return hashlib.md5(json.dumps(obj, sort_keys=True, default=str).encode()).hexdigest()


def _mod(status: dict, name: str) -> dict:
    """某个模块的 status 字典（模块没起来时为空）。"""
    return ((status.get("modules") or {}).get(name) or {}).get("status") or {}


def _fmt_age(s: float | None) -> str:
    if s is None:
        return "—"
    if s < 60:
        return f"{s:.0f} s"
    if s < 3600:
        return f"{s / 60:.0f} min"
    return f"{s / 3600:.1f} h"


async def call(action: str, args: dict | None = None, ok_msg: str = "") -> dict | None:
    """执行动作，结果用通知显示。互锁拒绝时列出原因。"""
    assert api is not None
    try:
        r = await api.post(f"/api/actions/{action}", {"args": args or {}})
    except httpx.HTTPError as exc:
        ui.notify(f"{action} 失败：{exc}", type="negative")
        return None
    data = r.json()
    if r.status_code == 200 and data.get("ok"):
        if ok_msg:
            ui.notify(ok_msg, type="positive")
        return data.get("result")
    reasons = "；".join(f"{f['name']}：{f.get('reason') or f.get('description', '')}" for f in data.get("failing", []))
    ui.notify(f"{action} 未执行：{reasons or data.get('error') or data.get('detail')}", type="warning",
              multi_line=True, close_button="关闭")
    return None


async def post(path: str, ok_msg: str = "", body: dict | None = None) -> Any:
    assert api is not None
    try:
        r = await api.post(path, body)
    except httpx.HTTPError as exc:
        ui.notify(f"请求失败：{exc}", type="negative")
        return None
    data = r.json() if r.content else {}
    if r.status_code >= 400:
        ui.notify(f"失败：{data.get('detail', r.text)}", type="negative")
        return None
    if isinstance(data, dict) and data.get("accepted") is False:
        ui.notify(data.get("message", "后端忙"), type="warning")
        return data
    if ok_msg:
        ui.notify(ok_msg, type="positive")
    return data


class Section:
    """只在对应数据变化时重绘的一块界面。"""

    def __init__(self, render: Callable[[dict], None], select: Callable[[dict], Any]):
        self.select = select
        self.digest = None
        self.refreshable = ui.refreshable(render)

    def build(self, status: dict) -> None:
        self.digest = _digest(self.select(status))
        self.refreshable(status)

    def update(self, status: dict) -> None:
        d = _digest(self.select(status))
        if d != self.digest:
            self.digest = d
            self.refreshable.refresh(status)


# ====================================================================== 各区块
def render_services(st: dict) -> None:
    services = st.get("services", {})
    busy = st.get("busy")
    with ui.column().classes("w-full gap-1"):
        for name, s in services.items():
            color, text = STATE_STYLE.get(s["state"], ("grey", s["state"]))
            with ui.row().classes("w-full items-center gap-2 no-wrap"):
                ui.badge(text, color=color).classes("w-16 justify-center")
                with ui.column().classes("gap-0 grow"):
                    label = s["label"] + (f"（{s['variant']}）" if s.get("variant") else "")
                    if not s.get("enabled", True):
                        label += " · 传感器全部未启用，一键启动跳过"
                    elif not s.get("autostart", True):
                        label += " · 手动启动"
                    ui.label(label).classes("font-medium")
                    extra = []
                    if s.get("uptime_s") is not None:
                        extra.append(f"运行 {_fmt_age(s['uptime_s'])}")
                    if s.get("pid"):
                        extra.append(f"pid {s['pid']}")
                    if s.get("message"):
                        extra.append(s["message"])
                    if extra:
                        ui.label(" · ".join(extra)).classes("text-xs text-gray-600 break-all")
                alive = s["state"] in ("starting", "running", "unready", "orphan", "stopping")
                ui.button(icon="play_arrow", on_click=lambda n=name: post(f"/api/services/{n}/start")) \
                    .props("flat dense round").tooltip("启动").set_enabled(not alive and not busy)
                ui.button(icon="stop", on_click=lambda n=name: post(f"/api/services/{n}/stop")) \
                    .props("flat dense round color=negative").tooltip("停止") \
                    .set_enabled((alive or s["state"] in ("external", "blocked", "failed")) and not busy)
                ui.button(icon="restart_alt", on_click=lambda n=name: post(f"/api/services/{n}/restart")) \
                    .props("flat dense round").tooltip("重启").set_enabled(alive and not busy)
            for c in s.get("conflicts", []):
                who = "；".join(f"pid {p}: {cl[:80]}" for p, cl in zip(c.get("pids", []), c.get("cmdlines", [])))
                ui.label(f"⚠ {c['detail']}" + (f"（{who}）" if who else "")) \
                    .classes("text-xs text-orange-700 ml-20 break-all")


def _failing_text(actions: dict, action: str) -> str:
    failing = actions.get(action, {}).get("failing", [])
    return "；".join(f.get("reason") or f.get("description", "") for f in failing)


STEP_ICON = {True: ("check_circle", "positive"), False: ("cancel", "negative"), None: ("hourglass_top", "info")}


def render_arm(st: dict) -> None:
    mod = st.get("modules", {}).get("teleop", {})
    tel = mod.get("status", {}) or {}
    actions = st.get("interlock", {}).get("actions", {})
    conds = st.get("interlock", {}).get("conditions", {})
    color, text = MODE_STYLE.get(tel.get("mode"), ("grey", str(tel.get("mode"))))
    status = tel.get("status") or {}
    lost = tel.get("lost")
    rec = tel.get("recover") or {}
    if lost:
        with ui.card().classes("w-full bg-red-700 text-white"):
            ui.label("机械臂断电 / 失联").classes("text-xl font-bold")
            ui.label(f"{time.strftime('%H:%M:%S', time.localtime(lost['t']))}：{lost['reason']}").classes("text-sm")
            ui.label("已自动发 stop。恢复上电（或接好网线）后点「恢复」：等实测稳定 → reseed → 两臂对齐 → "
                     "两臂上使能 → 停在 STOP。不会自动进 RUN。").classes("text-xs")
            with ui.row().classes("gap-2"):
                ui.button("恢复", icon="healing", on_click=lambda: call("arm.recover", ok_msg="开始恢复")) \
                    .props("color=white text-color=red-9").set_enabled(rec.get("state") != "running")
                ui.button("误报，直接清除", on_click=lambda: call("arm.clear_lost", ok_msg="已清除")) \
                    .props("flat color=white dense")
    if rec.get("steps") and (lost or rec.get("state") in ("running", "failed", "done")):
        with ui.column().classes("gap-0 text-sm"):
            for s in rec["steps"]:
                icon, col = STEP_ICON.get(s["ok"], ("help", "grey"))
                with ui.row().classes("items-center gap-1 no-wrap"):
                    ui.icon(icon, color=col)
                    ui.label(s["text"])
            if rec.get("state") == "failed":
                ui.label(rec.get("message", "")).classes("text-red-700")
    with ui.row().classes("items-center gap-3"):
        ui.badge(text, color=color).classes("text-base px-3 py-1")
        if status.get("waiting"):
            ui.badge("等待对齐", color="warning")
        if status.get("stale"):
            ui.badge("动捕整包超时", color="negative")
        en = tel.get("enabled") or {}
        for side, name in (("left", "左臂"), ("right", "右臂")):
            v = en.get(side)
            ui.badge(f"{name}{'已使能' if v else ('未使能' if v is False else '使能?')}",
                     color="positive" if v else ("negative" if v is False else "grey")).props("outline")
    with ui.row().classes("gap-2 mt-2"):
        run_ok = actions.get("arm.run", {}).get("allowed", False)
        home_ok = actions.get("arm.home", {}).get("allowed", False)
        ui.button("RUN", icon="play_arrow", color="positive",
                  on_click=lambda: call("arm.run", ok_msg="已发 start")).set_enabled(run_ok)
        ui.button("STOP", icon="pan_tool", color="negative",
                  on_click=lambda: call("arm.stop", ok_msg="已发 stop")).classes("px-6")
        ui.button("HOME", icon="home", on_click=lambda: call("arm.home", ok_msg="已发 home")).set_enabled(home_ok)
        ui.button("重新对齐", icon="sync", on_click=lambda: call("arm.reseed", ok_msg="已发 reseed")) \
            .props("outline").tooltip("vmc_receiver 用两臂实测角重新对齐（先停）") \
            .set_enabled(actions.get("arm.reseed", {}).get("allowed", False))
    for action, label in (("arm.run", "RUN"), ("arm.home", "HOME")):
        why = _failing_text(actions, action)
        if why:
            ui.label(f"{label} 不可用：{why}").classes("text-xs text-orange-700")
    ages = tel.get("link_age_s") or {}
    frozen = tel.get("frozen_s") or {}
    lost_s = float(tel.get("lost_s") or 0.5)
    freeze_detect = bool(tel.get("freeze_detect"))
    freeze_s = float(tel.get("freeze_s") or 1.0)
    with ui.row().classes("gap-4 text-sm mt-1"):
        for side, name in (("left", "左臂"), ("right", "右臂")):
            a = ages.get(side)
            fz = frozen.get(side)
            ok = a is not None and a < lost_s and (
                not freeze_detect or fz is None or fz < freeze_s)
            extra = (f"，数值 {fz:.1f} s 没变"
                     if freeze_detect and fz is not None and fz >= freeze_s else "")
            ui.label(f"{name}反馈 {'—' if a is None else f'{a * 1000:.0f} ms 前'}{extra}") \
                .classes("text-green-700" if ok else "text-red-700")
        p = tel.get("ping_ok")
        ui.label(f"控制器 ping {'通' if p else ('不通 ×' + str(tel.get('ping_fails')) if p is False else '—')}") \
            .classes("text-green-700" if p else ("text-red-700" if p is False else "text-gray-500"))
        seeded = status.get("seeded") or {}
        if seeded:
            ui.label("对齐 " + " ".join(f"{k}{'✓' if v else '✗'}" for k, v in seeded.items()))
        mocap = status.get("mocap") or {}
        if mocap:
            ui.label("动捕 " + " ".join(f"{k}:{v}" for k, v in mocap.items()))
        if not conds.get("mocap.ok", {}).get("value", True):
            ui.label("（动捕异常）").classes("text-orange-700")
    if tel.get("ros_error"):
        ui.label(f"ROS：{tel['ros_error']}").classes("text-red-700 text-sm")
    alarms = tel.get("alarms") or []
    if alarms:
        with ui.expansion(f"报警（最近 {len(alarms)} 条）").classes("w-full text-sm"):
            for a in alarms:
                ui.label(f"{time.strftime('%H:%M:%S', time.localtime(a['t']))} [{a['kind']}] {a['text']}") \
                    .classes("text-xs")
    with ui.expansion("机械臂参数（改了重启 arm_stack）", value=False).classes("w-full text-sm mt-1"):
        render_arm_params(st)


def render_glove(st: dict) -> None:
    g = (st.get("modules", {}).get("glove", {}) or {}).get("status", {}) or {}
    actions = st.get("interlock", {}).get("actions", {})
    services = g.get("services", {})
    alive = any(v in ("starting", "running", "unready", "orphan") for v in services.values())
    with ui.row().classes("items-center gap-2"):
        ui.label("连接方式")
        t = ui.toggle({"udp": "UDP（无线）", "uart": "UART（有线）"}, value=g.get("transport", "udp"),
                      on_change=lambda e: call("glove.set_transport", {"transport": e.value},
                                               ok_msg=f"已切到 {e.value}"))
        t.set_enabled(not alive)
    with ui.row().classes("gap-2 mt-1"):
        ui.button("启动手套遥操", icon="back_hand", on_click=lambda: call("glove.start", ok_msg="手套遥操启动流程完成")) \
            .set_enabled(actions.get("glove.start", {}).get("allowed", True) and not alive)
        ui.button("停止", icon="stop", color="negative", on_click=lambda: call("glove.stop", ok_msg="已停止")) \
            .set_enabled(alive)
        ui.button("探测手套", icon="sensors", on_click=lambda: call("glove.probe")).props("outline")
    ui.label("连上哪只手套哪只手跟；不必两只都连上。").classes("text-xs text-gray-600")
    failing = actions.get("glove.start", {}).get("failing", [])
    if failing:
        ui.label("不能启动：" + "；".join(f.get("reason") or "" for f in failing)).classes("text-xs text-red-700")
    rates = g.get("topic_rates") or {}
    labels = {"inspire_cmd": "因时命令", "linker_cmd": "Linker 命令", "linker_state": "Linker 实测"}
    with ui.row().classes("gap-3 text-sm mt-1"):
        for k, label in labels.items():
            r = rates.get(k)
            ui.label(f"{label} {'—' if r is None else f'{r:.0f} Hz'}") \
                .classes("text-green-700" if r else "text-gray-500")
    for hand, h in (g.get("hands") or {}).items():
        c = (g.get("calib") or {}).get(hand, {})
        color, icon = LEVEL_STYLE.get({"ok": "ok", "warn": "warn", "error": "error"}.get(c.get("level"), "info"))
        with ui.row().classes("items-start gap-1 text-sm no-wrap"):
            ui.icon(icon, color=color).classes("mt-0.5")
            dev = f"dev_id {h.get('glove_dev_id')}" if g.get("transport") == "udp" else f"手套 {h.get('glove_serial')}"
            ui.label(f"{h.get('label')}：手 {h.get('serial')}，{dev}；标定 "
                     + ("；".join(c.get("problems", [])) if c.get("problems") else "正常")).classes("break-all")
    probe = g.get("probe")
    if probe:
        if probe.get("skipped") or probe.get("error"):
            ui.label(f"探测：{probe.get('skipped') or probe.get('error')}").classes("text-xs text-gray-600")
        else:
            parts = [f"{k}:{'在线' if v.get('online') else '无数据'}({v.get('rate_hz', 0)} 帧/s)"
                     for k, v in probe.get("gloves", {}).items()]
            ts = time.strftime("%H:%M:%S", time.localtime(probe.get("t", time.time())))
            ui.label(f"探测（{ts}）：" + "，".join(parts)).classes("text-xs text-gray-600")
    gloves = g.get("gloves") or {}
    if any(v.get("frames") is not None for v in gloves.values()):
        with ui.row().classes("gap-3 text-sm mt-1"):
            for hand, v in gloves.items():
                label = (g.get("hands") or {}).get(hand, {}).get("label", hand)
                if v.get("frames") is None:
                    continue
                on = v.get("online") if v.get("watching") else v.get("online", None)
                ui.label(f"手套（{label}）{'在线' if on else '掉线'} {v.get('rate_hz', 0):.0f} 帧/s，"
                         f"延迟 {v.get('latency_ms', 0):+.0f} ms，CRC 错 {v.get('crc_errors', 0)}") \
                    .classes("text-green-700" if on else "text-red-700")
    drops = g.get("dropouts") or []
    if drops:
        with ui.expansion(f"手套掉线记录（{len(drops)}）").classes("w-full text-sm"):
            for d in drops:
                dur = f"，{d['duration_s']:.1f} s 后恢复" if d.get("duration_s") is not None else "，未恢复"
                ui.label(f"{time.strftime('%H:%M:%S', time.localtime(d['t']))} {d['label']}{dur}").classes("text-xs")


# ---------------------------------------------------------------- 火柴人 3D
def _ros_to_three(p: list[float]) -> list[float]:
    """ROS base_link（X 前 Y 左 Z 上）→ Three.js（Y 上）。"""
    x, y, z = float(p[0]), float(p[1]), float(p[2])
    return [-y, z, -x]


def mount_skeleton_view() -> Callable[[], Any]:
    """建一块可旋转的火柴人场景，返回异步刷新函数（约 10 Hz 拉 /api/skeleton/bones）。"""
    meta = ui.label("火柴人：等待骨骼…").classes("ds-skel-meta")
    with ui.element("div").classes("ds-skel-frame w-full"):
        scene = ui.scene(width=720, height=360, grid=True,
                         background_color="#071018", control_type="orbit") \
            .classes("w-full").style("width:100%;max-width:100%;height:360px")
    scene.move_camera(x=1.6, y=1.1, z=1.6)

    async def refresh_skel() -> None:
        assert api is not None
        try:
            data = await api.get("/api/skeleton/bones")
        except httpx.HTTPError:
            meta.set_text("火柴人：后端未连接")
            return
        bones = data.get("bones") or []
        conn = data.get("connected")
        fresh = data.get("fresh")
        hz = data.get("rate_hz") or 0
        n = len(bones)
        if not conn:
            meta.set_text("火柴人：SlimeVR 骨骼未连接")
        elif not bones:
            meta.set_text(f"火柴人：已连接 {hz:.0f} Hz，暂无骨骼")
        else:
            age = data.get("age_s")
            age_s = f"，延迟 {age:.2f} s" if age is not None else ""
            flag = "" if fresh else " · 数据陈旧"
            meta.set_text(f"火柴人：{n} 根 · {hz:.0f} Hz{age_s}{flag} · 拖拽旋转 / 滚轮缩放")
        try:
            scene.delete_objects()
        except Exception:
            pass
        stale = bool(data.get("stale", not fresh))
        for b in bones:
            color = SKEL_SIDE_COLOR["stale"] if stale else SKEL_SIDE_COLOR.get(b.get("side"), SKEL_SIDE_COLOR["center"])
            head, tail = _ros_to_three(b["head"]), _ros_to_three(b["tail"])
            if float(b.get("length") or 0) > 1e-3:
                scene.line(head, tail).material(color, opacity=0.95)
            scene.sphere(0.028).move(*head).material(color, opacity=0.95)

    return refresh_skel


# ---------------------------------------------------------------- SlimeVR 标定页
def _big_prompt(w: dict) -> None:
    if not w.get("title"):
        return
    with ui.card().classes("w-full ds-card"):
        with ui.row().classes("items-center gap-4 no-wrap w-full"):
            with ui.column().classes("gap-1 grow"):
                ui.label(w["title"]).classes("text-2xl font-bold")
                if w.get("instructions"):
                    ui.label(w["instructions"]).classes("text-lg")
                if w.get("message"):
                    paused = w.get("state") in ("paused", "failed", "aborted")
                    ui.label(w["message"]).classes("text-base " + ("text-red-400" if paused else "text-sky-300"))
            cd = w.get("countdown")
            phase = w.get("phase")
            if cd:
                with ui.column().classes("items-center gap-0 w-40"):
                    ui.label({"prepare": "摆好姿势", "hold": "保持不动", "countdown": "倒计时"}.get(phase, "")) \
                        .classes("text-base font-bold " + ("text-green-700" if phase == "hold" else "text-blue-800"))
                    ui.label(str(cd)).classes("text-7xl font-bold text-orange-600 text-center")
                    if phase == "hold" and w.get("drift_deg") is not None:
                        ui.label(f"晃动 {w['drift_deg']:.0f}° / {w.get('max_drift_deg') or 0:.0f}°").classes("text-sm")
            elif phase == "confirm":
                with ui.column().classes("items-center gap-0 w-40"):
                    ui.label("继续保持").classes("text-2xl font-bold text-red-700")
                    ui.spinner(size="xl", color="red")
            elif phase == "capture":
                ui.spinner(size="xl")


def render_calib(st: dict) -> None:
    c = _mod(st, "calibration")
    sk = _mod(st, "skeleton")
    actions = st.get("interlock", {}).get("actions", {})
    w = c.get("wizard") or {}
    running = w.get("state") in ("running", "paused")
    with ui.row().classes("items-center gap-3"):
        if c.get("validated"):
            ui.badge(f"已标定 {c.get('calib_id') or ''}", color="positive").classes("text-base px-3 py-1")
        else:
            ui.badge("未标定", color="negative").classes("text-base px-3 py-1")
            if c.get("invalid_reason"):
                ui.label(c["invalid_reason"]).classes("text-sm text-red-700")
    with ui.row().classes("items-center gap-3 text-sm mt-1"):
        conn = sk.get("connected")
        ui.label(f"SlimeVR 骨骼 {'已连接' if conn else '未连接'} {sk.get('rate_hz', 0):.0f} Hz，"
                 f"{sk.get('bones', 0)} 根").classes("text-green-700" if conn else "text-red-700")
        if sk.get("error") and not conn:
            ui.label(sk["error"]).classes("text-xs text-gray-600")
        ui.label(f"朝向修正 {sk.get('yaw_deg', 0):+.1f}°")
        ui.label("vmc_receiver 方向 " + ("有" if sk.get("human_dirs_fresh") else "无")) \
            .classes("text-green-700" if sk.get("human_dirs_fresh") else "text-orange-700")
        ui.toggle({"side": "火柴人并排", "overlay": "火柴人叠加"}, value=sk.get("placement", "side"),
                  on_change=lambda e: call("skeleton.set_placement", {"placement": e.value})).props("dense")
    with ui.row().classes("gap-2 mt-2"):
        start_ok = actions.get("calib.start", {}).get("allowed", True) and not running
        ui.button("开始标定（两步 reset）", icon="accessibility_new", color="primary",
                  on_click=lambda: call("calib.start", {"mode": "full"})).set_enabled(start_ok)
        ui.button("仅验证", icon="rule", on_click=lambda: call("calib.start", {"mode": "verify_only"})) \
            .props("outline").tooltip("可选：跑动态检查项，不发 reset").set_enabled(start_ok)
        ui.button("只校 yaw", icon="explore", on_click=lambda: call("calib.reset_yaw", ok_msg="已发 yaw reset")) \
            .props("outline").tooltip("面朝前站好。不清除标定结果") \
            .set_enabled(actions.get("calib.reset_yaw", {}).get("allowed", True) and not running)
        ui.button("重做这一步", icon="replay", on_click=lambda: call("calib.retry")) \
            .set_enabled(w.get("state") == "paused")
        ui.button("中止", icon="close", color="negative", on_click=lambda: call("calib.abort", ok_msg="已中止")) \
            .props("outline").set_enabled(running)
    why = _failing_text(actions, "calib.start")
    if why and not running:
        ui.label(f"不能开始：{why}").classes("text-xs text-orange-700")
    if w.get("state") not in (None, "idle"):
        steps = w.get("steps") or []
        cur_step = w.get("step")
        cur_idx = steps.index(cur_step) if cur_step in steps else -1
        done_state = w.get("state") == "done"
        with ui.row().classes("gap-1 mt-2 items-center"):
            for i, s in enumerate(steps):
                cur = s == cur_step and not done_state
                res = [r for r in w.get("results", []) if r.get("step") == s]
                if cur:
                    color = "primary"
                elif res:
                    color = "positive" if all(r["pass"] for r in res) else "negative"
                elif done_state or (cur_idx >= 0 and i < cur_idx):
                    # reset 步骤不写 results，按向导进度标为已完成
                    color = "positive"
                else:
                    color = "grey"
                ui.badge(s, color=color).props("" if color != "grey" else "outline")
        _big_prompt(w)
        results = w.get("results") or []
        if results:
            rows = [{"step": r.get("step"), "id": r["id"], "err": "—" if r["err_deg"] is None else f"{r['err_deg']:.1f}°",
                     "limit": f"< {r['max_err_deg']:.0f}°", "pass": "✓" if r["pass"] else "✗", "detail": r.get("detail", "")}
                    for r in results]
            ui.table(columns=[{"name": k, "label": lbl, "field": k, "align": "left"} for k, lbl in
                              (("step", "步骤"), ("id", "检查"), ("err", "误差"), ("limit", "要求"),
                               ("pass", "结果"), ("detail", "说明"))],
                     rows=rows).props("dense flat").classes("w-full text-xs")
    if c.get("last_record"):
        ui.label(f"标定记录：{c['last_record']}").classes("text-xs text-gray-600")


# ---------------------------------------------------------------- 手套标定页
def render_glove_calib(st: dict) -> None:
    g = _mod(st, "glove")
    actions = st.get("interlock", {}).get("actions", {})
    w = g.get("wizard") or {}
    state = w.get("state", "idle")
    busy = state in ("running", "paused", "preview", "saving")
    hands = g.get("hands") or {}
    with ui.row().classes("items-center gap-2"):
        allowed = actions.get("glove.calibrate", {}).get("allowed", True) and not busy
        ui.checkbox("加拇指精细四步", value=UI_PREFS["thumb"],
                    on_change=lambda e: UI_PREFS.update(thumb=bool(e.value)))
        ui.button("标定两只手套", icon="back_hand", color="primary",
                  on_click=lambda: call("glove.calibrate", {"thumb": UI_PREFS["thumb"]})).set_enabled(allowed)
        for hand, h in hands.items():
            ui.button(f"只标 {h.get('label', hand)}", on_click=lambda hand=hand: call(
                "glove.calibrate", {"hands": [hand], "thumb": UI_PREFS["thumb"]})).props("outline").set_enabled(allowed)
    why = _failing_text(actions, "glove.calibrate")
    if why and not busy:
        ui.label(f"不能开始：{why}").classes("text-xs text-orange-700")
    ui.label("标定时先停手套遥操（两只手保持当前姿态），结束后自动恢复。").classes("text-xs text-gray-600")
    if state == "idle":
        return
    steps = w.get("steps") or []
    with ui.row().classes("gap-1 mt-2"):
        for s in steps:
            cur = s["id"] == w.get("step")
            ok = (w.get("steps_done") or {}).get(s["id"])
            ui.badge(s["title"], color="primary" if cur else ("positive" if ok else ("negative" if ok is False else "grey"))) \
                .props("" if cur else "outline")
        ui.badge("预览", color="primary" if state == "preview" else "grey").props("" if state == "preview" else "outline")
    _big_prompt(w)
    with ui.row().classes("gap-2"):
        ui.button("重做这一步", icon="replay", on_click=lambda: call("glove.calib_retry")).set_enabled(state == "paused")
        ui.button("从头重采", icon="restart_alt", on_click=lambda: call("glove.calib_redo")) \
            .set_enabled(state in ("preview", "paused"))
        errors = [c for cs in (w.get("checks") or {}).values() for c in cs if c["level"] == "error"]
        ui.button("确认保存", icon="save", color="positive", on_click=lambda: call("glove.calib_confirm", ok_msg="开始保存")) \
            .set_enabled(state == "preview" and not errors)
        ui.button("中止", icon="close", color="negative", on_click=lambda: call("glove.calib_abort", ok_msg="已中止")) \
            .props("outline").set_enabled(busy)
    if state == "preview":
        with ui.row().classes("w-full gap-6 items-start no-wrap"):
            for hand, p in (w.get("preview") or {}).items():
                lo, hi = (p.get("range") or [0, 255])[:2]
                with ui.column().classes("gap-1 grow"):
                    ui.label(hands.get(hand, {}).get("label", hand)).classes("font-bold")
                    for label, v in zip(p.get("labels") or [], p.get("values") or []):
                        with ui.row().classes("items-center gap-2 no-wrap w-full"):
                            ui.label(label).classes("w-16 text-sm")
                            ui.linear_progress(value=(v - lo) / (hi - lo) if hi != lo else 0, show_value=False) \
                                .classes("grow").props("size=14px")
                            ui.label(f"{v:.0f}").classes("w-12 text-right text-sm")
        ui.label("验证手势（看数值条和 Foxglove 里的手模型；真手不会动）").classes("font-medium mt-2")
        for gst in g.get("gesture_list") or []:
            v = (w.get("gestures") or {}).get(gst["id"])
            with ui.row().classes("items-center gap-2"):
                ui.icon("check_circle" if v else ("cancel" if v is False else "radio_button_unchecked"),
                        color="positive" if v else ("negative" if v is False else "grey"))
                ui.label(gst["title"]).classes("text-sm grow")
                ui.button("对", on_click=lambda gid=gst["id"]: call("glove.calib_gesture", {"gesture": gid, "ok": True})) \
                    .props("dense flat color=positive")
                ui.button("不对", on_click=lambda gid=gst["id"]: call("glove.calib_gesture", {"gesture": gid, "ok": False})) \
                    .props("dense flat color=negative")
    checks = w.get("checks") or {}
    if checks:
        with ui.expansion("检查结果", value=bool([c for cs in checks.values() for c in cs if c["level"] != "ok"])) \
                .classes("w-full"):
            for hand, cs in checks.items():
                ui.label(hands.get(hand, {}).get("label", hand)).classes("font-medium text-sm")
                for c in sorted(cs, key=lambda c: {"error": 0, "warn": 1, "ok": 2}[c["level"]]):
                    color, icon = LEVEL_STYLE[c["level"]]
                    with ui.row().classes("items-center gap-1 no-wrap"):
                        ui.icon(icon, color=color)
                        ui.label(c["text"]).classes("text-xs")
    res = w.get("result") or {}
    if res.get("files"):
        for hand, f in res["files"].items():
            ui.label(f"{hand}：写入 {f['file']}（旧文件备份 {f['backup']}）").classes("text-xs text-gray-700 break-all")


# ---------------------------------------------------------------- 录制页
REC_STATE = {"idle": ("grey", "空闲"), "starting": ("info", "开始中"), "recording": ("red", "● 录制中"),
             "stopping": ("info", "结束中"), "labeling": ("warning", "等标注")}
TOPIC_STATE = {"ok": ("positive", "正常"), "low": ("warning", "偏低"), "quiet": ("grey", "无消息"),
               "missing": ("negative", "无发布者"), "stale": ("negative", "断档")}
TOPIC_ORDER = {"missing": 0, "stale": 1, "low": 2, "quiet": 3, "ok": 4}


def _fmt_bytes(n: float | None) -> str:
    if n is None:
        return "—"
    for unit in ("B", "KB", "MB", "GB"):
        if abs(n) < 1000:
            return f"{n:.0f} {unit}" if unit == "B" else f"{n:.1f} {unit}"
        n /= 1000.0
    return f"{n:.1f} TB"


def _fmt_dur(s: float | None) -> str:
    if s is None:
        return "—"
    m, sec = divmod(int(s), 60)
    return f"{m}:{sec:02d}"


def render_rec_live(st: dict) -> None:
    r = _mod(st, "recorder")
    live = r.get("live") or {}
    if r.get("state") not in ("recording", "stopping") or not live:
        return
    rows = sorted(live.items(), key=lambda kv: (TOPIC_ORDER.get(kv[1]["state"], 9), kv[0]))
    bad = sum(1 for _, v in rows if v["state"] in ("stale", "low"))
    ui.label(f"录制中各话题（{len(rows)} 个，异常 {bad} 个；最大间隔只统计有期望频率的话题）").classes("text-sm font-medium")
    ui.table(columns=[{"name": k, "label": lbl, "field": k, "align": "left"} for k, lbl in
                      (("topic", "话题"), ("rate", "频率"), ("max_gap", "最大间隔"), ("state", "状态"))],
             rows=[{"topic": t, "rate": "—" if v["rate"] is None else
                    f"{v['rate']:.0f}" + (f"/{v['expected_hz']:g}" if v.get("expected_hz") else "") + " Hz",
                    "max_gap": "—" if v.get("max_gap_s") is None else f"{v['max_gap_s']:.2f} s",
                    "state": TOPIC_STATE.get(v["state"], ("grey", v["state"]))[1]} for t, v in rows]) \
        .props("dense flat virtual-scroll").classes("w-full text-xs max-h-96")


def render_rec_precheck(st: dict) -> None:
    r = _mod(st, "recorder")
    pc = r.get("precheck")
    if not pc:
        ui.label("还没有预检。开始录制前会自动做一次，也可以先点「预检」看码率和磁盘。").classes("text-sm text-gray-600")
        return
    ts = time.strftime("%H:%M:%S", time.localtime(pc["t"]))
    disk = pc.get("disk") or {}
    s = pc.get("summary") or {}
    with ui.row().classes("items-center gap-3 text-sm"):
        ui.badge("可以录制" if pc["ok"] else "不能录制", color="positive" if pc["ok"] else "negative")
        ui.label(f"{ts} 预设 {pc.get('profile')}：正常 {s.get('ok', 0)}、偏低 {s.get('low', 0)}、"
                 f"无消息 {s.get('quiet', 0)}、无发布者 {s.get('missing', 0)}")
        ui.label(f"码率约 {disk.get('mb_per_min', 0)} MB/min，剩余 {disk.get('free_gb', '—')} GB，"
                 f"够录 {disk.get('minutes_left') if disk.get('minutes_left') is not None else '—'} 分钟"
                 "（按序列化大小估算，未计压缩）")
    if pc.get("block_reason"):
        ui.label(pc["block_reason"]).classes("text-red-700 font-medium")
    for w in pc.get("warnings") or []:
        ui.label(f"⚠ {w}").classes("text-xs text-orange-700")
    rows = sorted(pc.get("topics") or [], key=lambda x: (TOPIC_ORDER.get(x["state"], 9), x["topic"]))
    with ui.expansion(f"话题明细（{len(rows)}）").classes("w-full text-sm"):
        ui.table(columns=[{"name": k, "label": lbl, "field": k, "align": "left"} for k, lbl in
                          (("topic", "话题"), ("rate", "频率"), ("bw", "码率"), ("pubs", "发布者"), ("state", "状态"))],
                 rows=[{"topic": x["topic"],
                        "rate": "—" if x["rate"] is None else f"{x['rate']:.0f}" +
                        (f"/{x['expected_hz']:g}" if x.get("expected_hz") else "") + " Hz",
                        "bw": "—" if x["bw_kbs"] is None else _fmt_bytes(x["bw_kbs"] * 1e3) + "/s",
                        "pubs": x["publishers"], "state": TOPIC_STATE.get(x["state"], ("grey", x["state"]))[1]}
                       for x in rows]).props("dense flat").classes("w-full text-xs")


def render_rec_selection(st: dict) -> None:
    r = _mod(st, "recorder")
    idle = r.get("state") == "idle"
    profiles = r.get("profiles") or {}
    with ui.row().classes("items-center gap-3"):
        ui.select({k: v["label"] for k, v in profiles.items()}, value=r.get("profile"), label="录制预设",
                  on_change=lambda e: call("rec.set_profile", {"profile": e.value})).classes("w-48").set_enabled(idle)
        desc = (profiles.get(r.get("profile")) or {}).get("description", "")
        ui.label(desc).classes("text-xs text-gray-600 grow")
    res = r.get("resolved") or {}
    ui.label(f"实际录 {res.get('count', 0)} 个话题。改勾选只影响下一段；选预设会把勾选重置为预设内容。") \
        .classes("text-xs text-gray-600")
    groups: dict[str, list[dict]] = {}
    for s in r.get("streams") or []:
        groups.setdefault(s["sensor"], []).append(s)
    with ui.grid(columns=2).classes("w-full gap-x-6 gap-y-1"):
        for sid, items in groups.items():
            with ui.column().classes("gap-0"):
                en = items[0]["enabled"]
                ui.label(items[0]["sensor_label"] + ("" if en else "（未启用，不录）")) \
                    .classes("text-sm font-medium " + ("" if en else "text-gray-400"))
                with ui.row().classes("gap-2"):
                    for s in items:
                        ui.checkbox(f"{s['stream']}（{len(s['topics'])}）", value=s["selected"],
                                    on_change=lambda e, sid=s["id"]: call("rec.set_stream", {"stream": sid, "record": e.value})) \
                            .props("dense").tooltip("\n".join(s["topics"])).set_enabled(idle and en)
    ui.label("其他话题（TF、模型、可视化、系统）").classes("text-sm font-medium mt-2")
    with ui.row().classes("gap-x-3 gap-y-0"):
        for t in r.get("topics") or []:
            ui.checkbox(t["topic"], value=t["selected"],
                        on_change=lambda e, tp=t["topic"]: call("rec.set_topic", {"topic": tp, "record": e.value})) \
                .props("dense").classes("text-xs").set_enabled(idle)
    with ui.row().classes("items-center gap-2"):
        new = ui.input("加一个话题", placeholder="/xxx").props("dense").classes("w-72")
        ui.button("加入", on_click=lambda: call("rec.set_topic", {"topic": new.value, "record": True})) \
            .props("dense outline").set_enabled(idle)


def render_rec_episodes(st: dict) -> None:
    r = _mod(st, "recorder")
    last = r.get("last_episode")
    analyze_jobs = r.get("analyze_jobs") or {}
    if last:
        qa_txt = {True: "质检通过", False: "质检有问题", None: "质检中…"}.get(last.get("qa_ok"), "")
        if last.get("label") == "discard":
            qa_txt = "已丢弃（移到 _discarded/）"
        if last.get("qa_error"):
            qa_txt = f"质检出错：{last['qa_error'][-200:]}"
        ui.label(f"上一段：{last.get('episode_id')}，{(r.get('labels') or {}).get(last.get('label'), last.get('label'))}，"
                 f"{_fmt_dur(last.get('duration_s'))}，{_fmt_bytes(last.get('size_bytes'))}"
                 + ("，中断" if last.get("interrupted") else "") + f"。{qa_txt}").classes("text-sm")
        for p in last.get("qa_problems") or []:
            ui.label(f"⚠ {p}").classes("text-xs text-orange-700")
        if last.get("dir"):
            job = analyze_jobs.get(last["dir"]) or {}
            with ui.row().classes("items-center gap-2"):
                busy = job.get("state") == "running"
                ui.button("分析上一段", icon="analytics",
                          on_click=lambda d=last["dir"]: call("rec.analyze", {"directory": d},
                                                              ok_msg="分析已开始 / 完成")) \
                    .props("dense outline").set_enabled(not busy)
                if job.get("state"):
                    ui.label(f"分析 {job['state']}" + (f"：{job.get('out', '')}" if job.get("out") else "")) \
                        .classes("text-xs " + ("text-orange-700" if job["state"] == "running" else
                                               ("text-green-700" if job.get("ok") else "text-red-700")))
    eps = r.get("episodes") or []
    if not eps:
        ui.label(f"{r.get('root', '')} 下还没有演示").classes("text-xs text-gray-600")
        return
    labels = r.get("labels") or {}
    ui.table(columns=[{"name": k, "label": lbl, "field": k, "align": "left"} for k, lbl in
                      (("id", "演示"), ("label", "标注"), ("dur", "时长"), ("size", "大小"), ("ev", "事件"), ("qa", "质检"))],
             rows=[{"id": e["episode_id"], "label": labels.get(e["label"], e["label"] or "未标注"),
                    "dur": _fmt_dur(e.get("duration_s")), "size": _fmt_bytes(e.get("size_bytes")),
                    "ev": f"{e.get('events', 0)}" + ("，中断" if e.get("interrupted") else ""),
                    "qa": {True: "✓", False: "✗ " + "；".join(e.get("qa_problems") or [])[:120], None: "—"}
                    .get(e.get("qa_ok"), "—")} for e in eps]).props("dense flat").classes("w-full text-xs")
    ui.label("对列表中某段分析：填目录后点按钮（或先点「分析上一段」）。结果在 <演示>/analysis/。") \
        .classes("text-xs text-gray-600 mt-1")
    with ui.row().classes("items-center gap-2"):
        path_in = ui.input("演示目录", placeholder="/media/.../task/YYYYmmdd_HHMMSS").props("dense").classes("w-96")
        ui.button("分析", icon="analytics",
                  on_click=lambda: call("rec.analyze", {"directory": path_in.value},
                                        ok_msg="分析完成")).props("dense")


def render_slimevr(st: dict) -> None:
    s = (st.get("modules", {}).get("slimevr", {}) or {}).get("status", {}) or {}
    cfg = s.get("config") or {}
    bad = [i for i in cfg.get("items", []) if not i.get("ok")]
    with ui.row().classes("items-center gap-2"):
        color, text = STATE_STYLE.get(s.get("server_state"), ("grey", s.get("server_state")))
        ui.label("Server")
        ui.badge(text, color=color)
        color, text = STATE_STYLE.get(s.get("gui_state"), ("grey", s.get("gui_state")))
        ui.label("GUI")
        ui.badge(text, color=color)
        ui.button("打开 SlimeVR GUI", icon="open_in_new", on_click=lambda: call("slimevr.open_gui")) \
            .props("outline dense")
        ui.button("重新检查配置", icon="refresh", on_click=lambda: call("slimevr.check_config")).props("flat dense")
    if not cfg:
        return
    if bad:
        for i in bad:
            ui.label(f"✗ {i['name']}：当前 {i['actual']}，应为 {i['expected']}" + (f"。{i['hint']}" if i.get("hint") else "")) \
                .classes("text-sm text-red-700")
    else:
        ui.label("vrconfig.yml 检查通过（reset 模式、约束、VMC 39539、8 个部位）").classes("text-sm text-green-700")


def render_precheck(st: dict) -> None:
    h = (st.get("modules", {}).get("health", {}) or {}).get("status", {}) or {}
    pc = h.get("precheck")
    if h.get("precheck_running"):
        with ui.row().classes("items-center gap-2"):
            ui.spinner(size="sm")
            ui.label("自检中…")
    if not pc:
        ui.label("还没有自检。点上面的「自检」或「一键启动」。").classes("text-gray-600")
        return
    s = pc.get("summary", {})
    ts = time.strftime("%H:%M:%S", time.localtime(pc["t"]))
    ui.label(f"{ts} 完成，用时 {pc['duration_s']} s：错误 {s.get('error', 0)}、警告 {s.get('warn', 0)}、"
             f"通过 {s.get('ok', 0)}").classes("text-sm")
    groups: dict[str, list[dict]] = {}
    for it in pc["items"]:
        groups.setdefault(it["group"], []).append(it)
    order = {"error": 0, "warn": 1, "info": 2, "ok": 3}
    for group, items in groups.items():
        worst = min(items, key=lambda i: order.get(i["level"], 9))["level"]
        color, icon = LEVEL_STYLE.get(worst, ("grey", "info"))
        with ui.expansion(f"{group}（{len(items)}）", icon=icon, value=worst in ("error", "warn")) \
                .classes("w-full").props(f"header-class=text-{color}"):
            for it in sorted(items, key=lambda i: order.get(i["level"], 9)):
                color, icon = LEVEL_STYLE.get(it["level"], ("grey", "info"))
                with ui.row().classes("items-start gap-2 no-wrap w-full"):
                    ui.icon(icon, color=color).classes("mt-0.5")
                    with ui.column().classes("gap-0 grow"):
                        ui.label(it["label"]).classes("font-medium text-sm")
                        ui.label(it["detail"]).classes("text-xs text-gray-700 whitespace-pre-wrap break-all")
                        if it.get("fix"):
                            ui.label(f"→ {it['fix']}").classes("text-xs text-blue-700")
                    if it.get("action"):
                        ui.button("执行", on_click=lambda a=it["action"]: call(a, ok_msg="已执行")).props("dense outline")


def render_sensors(st: dict) -> None:
    sens = ((st.get("modules", {}).get("sensors", {}) or {}).get("status", {}) or {}).get("sensors", {})
    streams = ((st.get("modules", {}).get("health", {}) or {}).get("status", {}) or {}).get("streams", {})
    viz_streams = {v["id"]: v for v in (_mod(st, "viz").get("streams") or [])}
    for sid, s in sens.items():
        with ui.row().classes("items-center gap-2 w-full no-wrap"):
            sw = ui.switch(value=s["enabled"],
                           on_change=lambda e, sid=sid: call("sensors.set_enabled",
                                                             {"sensor": sid, "enabled": e.value}))
            sw.set_enabled(not s["required"])
            with ui.column().classes("gap-0 grow"):
                tag = "必选" if s["required"] else (f"组 {s['group']}" if s.get("group") else "")
                ui.label(s["label"] + (f" · {tag}" if tag else "")).classes("text-sm font-medium")
                bits = []
                for name, info in (streams.get(sid) or {}).items():
                    rate = info.get("rate")
                    exp = info.get("expected")
                    txt = f"{name} {'—' if rate is None else f'{rate:.0f}'}" + (f"/{exp} Hz" if exp else " Hz")
                    bits.append((txt, STREAM_STYLE.get(info.get("state"), "grey")))
                if bits:
                    with ui.row().classes("gap-1"):
                        for txt, color in bits:
                            ui.badge(txt, color=color).props("outline")
                with ui.row().classes("gap-2 items-center"):
                    ui.label("显示").classes("text-xs text-gray-600")
                    for name in (s.get("streams") or {}):
                        vid = f"{sid}.{name}"
                        v = viz_streams.get(vid) or {}
                        ui.checkbox(name, value=bool(v.get("display")),
                                    on_change=lambda e, vid=vid: call("viz.set_stream",
                                                                      {"stream": vid, "display": e.value})) \
                            .props("dense").set_enabled(bool(s["enabled"])) \
                            .tooltip("\n".join(v.get("dst") or []) or vid)
                if s.get("pending_restart"):
                    ui.label(f"已改，重启 {s['service']} 后生效").classes("text-xs text-orange-700")
    with ui.row().classes("gap-2 mt-1"):
        ui.button("显示恢复默认", icon="restart_alt",
                  on_click=lambda: call("viz.set_defaults", ok_msg="已恢复默认显示")) \
            .props("dense outline")
        relay = _mod(st, "viz").get("relay_state")
        if relay:
            ui.label(f"viz_relay：{relay}").classes("text-xs text-gray-600")


def render_arm_params(st: dict) -> None:
    tel = _mod(st, "teleop")
    params = tel.get("params") or {}
    if not params:
        ui.label("没有可改的机械臂参数").classes("text-sm text-gray-600")
        return
    ui.label("改了需重启 arm_stack 才生效（launch 参数）。").classes("text-xs text-gray-600")
    if tel.get("params_pending_restart"):
        ui.label("已改，重启 arm_stack 后生效").classes("text-xs text-orange-700")
    labels = {"hw_speed_ratio": "速度比", "hw_acc_ratio": "加速度比",
              "impedance_kp": "阻抗 Kp", "impedance_kd": "阻抗 Kd", "cmd_hz": "命令频率 Hz"}
    vals: dict[str, Any] = {}
    with ui.row().classes("gap-3 flex-wrap items-end"):
        for k, v in params.items():
            vals[k] = ui.input(labels.get(k, k), value=str(v)).props("dense").classes("w-28")
        ui.button("应用", icon="save",
                  on_click=lambda: call("arm.set_params", {k: vals[k].value for k in params},
                                        ok_msg="已保存，重启 arm_stack 生效")).props("dense")


def render_extrinsics(st: dict) -> None:
    ex = _mod(st, "extrinsics")
    frames = ex.get("frames") or []
    ui.label("xyz 米、rpy 弧度。改完写入覆盖文件，extrinsics_tf 约 0.5 s 内重发 /tf_static。"
             "相机 / 雷达初值是占位，对照实物再调；child 须与驱动坐标系名一致。") \
        .classes("text-xs text-gray-600")
    ui.label(f"覆盖文件：{ex.get('overrides', '')}；服务 {ex.get('service_state', '—')}") \
        .classes("text-xs text-gray-500")
    if not frames:
        ui.label("没有外参条目（检查 config/extrinsics.yaml）").classes("text-sm text-orange-700")
        return
    for f in frames:
        with ui.card().classes("w-full p-2"):
            with ui.row().classes("items-center gap-2"):
                ui.label(f["label"]).classes("text-sm font-medium")
                if f.get("overridden"):
                    ui.badge("已覆盖", color="orange").props("outline")
                ui.label(f"{f.get('parent')} → {f.get('child')}").classes("text-xs text-gray-600")
            xyz = list(f.get("xyz_rpy") or [0] * 6)
            fields = []
            with ui.row().classes("gap-2 flex-wrap items-end"):
                for i, name in enumerate(("x", "y", "z", "roll", "pitch", "yaw")):
                    fields.append(ui.number(name, value=float(xyz[i]), format="%.4f", step=0.01)
                                  .props("dense").classes("w-24"))
                fid = f["id"]
                ui.button("保存", icon="save",
                          on_click=lambda fid=fid, fields=fields: call(
                              "extrinsics.set_frame",
                              {"id": fid, "xyz_rpy": [float(x.value or 0) for x in fields]},
                              ok_msg="已保存")).props("dense")
                ui.button("恢复默认",
                          on_click=lambda fid=fid: call("extrinsics.reset_frame", {"id": fid},
                                                        ok_msg="已恢复默认")).props("dense flat")
    ui.button("全部恢复默认", icon="restart_alt", color="warning",
              on_click=lambda: call("extrinsics.reset_all", ok_msg="已清空覆盖")) \
        .props("outline dense")


def render_banner(st: dict) -> None:
    errs = st.get("config_errors") or []
    for e in errs:
        ui.label(f"配置错误：{e}").classes("text-red-700")
    gw = (st.get("modules", {}).get("ros_gateway", {}) or {})
    if gw.get("state") != "running" or not (gw.get("status") or {}).get("available"):
        err = gw.get("error") or (gw.get("status") or {}).get("error") or "未知原因"
        ui.label(f"后端 ROS 节点不可用：{err}").classes("text-red-700")


# ====================================================================== 页面
@ui.page("/")
async def index() -> None:
    assert api is not None
    client_id = uuid.uuid4().hex[:8]
    ui.page_title(APP_NAME)
    ui.dark_mode().enable()
    ui.add_css(TECH_CSS)
    status: dict = {}
    try:
        status = await api.get("/api/status")
    except httpx.HTTPError:
        status = {}

    with ui.header().classes("items-center gap-3 ds-header"):
        ui.label(APP_NAME).classes("text-lg font-bold ds-brand")
        ui.label("MOTION · CAPTURE").classes("text-xs opacity-50 tracking-widest")
        rec_badge = ui.badge("● 录制中", color="red")
        busy_badge = ui.badge("", color="orange")
        conn = ui.badge("后端已连接", color="green")
        ui.space()
        ui.button("自检", icon="fact_check", on_click=lambda: post("/api/precheck", "自检完成")).props("flat color=cyan-3")
        ui.button("一键启动", icon="play_circle", on_click=lambda: post("/api/system/start_all", "开始启动（先自检）")) \
            .props("color=positive")
        ui.button("一键关闭", icon="power_settings_new", on_click=lambda: post("/api/system/stop_all", "开始关闭")) \
            .props("color=negative")
        ui.link("API 文档", f"{API}/docs", new_tab=True).classes("text-cyan-300 text-sm")

    banner = Section(render_banner, lambda s: (s.get("config_errors"), s.get("modules", {}).get("ros_gateway")))
    banner.build(status)

    sections: list[Section] = [banner]

    with ui.card().classes("w-full ds-card"):
        with ui.row().classes("w-full items-center justify-between no-wrap"):
            ui.label("火柴人预览").classes("text-lg font-bold")
            ui.label("不在 Foxglove 显示 · 拖拽旋转").classes("text-xs opacity-60")
        refresh_skel = mount_skeleton_view()

    with ui.tabs().classes("w-full") as page_tabs:
        tab_main = ui.tab("总览", icon="dashboard")
        tab_calib = ui.tab("SlimeVR 标定", icon="accessibility_new")
        tab_glove = ui.tab("手套标定", icon="back_hand")
        tab_rec = ui.tab("录制", icon="fiber_manual_record")
        tab_ext = ui.tab("外参", icon="tune")
    with ui.tab_panels(page_tabs, value=tab_main).classes("w-full"):
        with ui.tab_panel(tab_rec):
            rec_meta = _mod(status, "recorder").get("meta") or {}
            hk = _mod(status, "recorder").get("hotkeys") or {"toggle": "F9", "success": "1", "fail": "2", "discard": "3"}
            with ui.card().classes("w-full ds-card"):
                ui.label("按演示录制").classes("text-lg font-bold")
                # 输入框只建一次，不放进会重绘的区块，否则打字时会被刷新打断。
                with ui.row().classes("w-full gap-3 items-end"):
                    f_task = ui.input("任务名（必填）", value=rec_meta.get("task", "")).classes("w-56")
                    f_op = ui.input("操作员", value=rec_meta.get("operator", "")).classes("w-32")
                    f_scene = ui.input("场景", value=rec_meta.get("scene", "")).classes("w-48")
                    f_notes = ui.input("备注（开始或标注时带上）").classes("grow")

                async def rec_start() -> None:
                    await call("rec.start", {"task": f_task.value or "", "operator": f_op.value or "",
                                             "scene": f_scene.value or "", "notes": f_notes.value or ""},
                               ok_msg="开始录制")

                async def rec_stop() -> None:
                    await call("rec.stop", ok_msg="已结束，请标注")

                async def rec_label(lbl: str) -> None:
                    if await call("rec.label", {"label": lbl, "notes": f_notes.value or None}) is not None:
                        f_notes.set_value("")

                def render_rec_control(st: dict) -> None:
                    r = _mod(st, "recorder")
                    state = r.get("state", "idle")
                    color, text = REC_STATE.get(state, ("grey", state))
                    rec = r.get("recording") or {}
                    with ui.row().classes("items-center gap-3"):
                        ui.badge(text, color=color).classes("text-base px-3 py-1")
                        if rec:
                            ui.label(f"{rec['task']}  {_fmt_dur(rec['elapsed_s'])}").classes("text-2xl font-bold")
                            ui.label(f"{_fmt_bytes(rec.get('size_bytes'))}，{rec['topics']} 个话题，"
                                     f"磁盘剩余 {_fmt_bytes(rec.get('free_bytes'))}").classes("text-sm")
                        if r.get("message"):
                            ui.label(r["message"]).classes("text-sm " + ("text-red-700" if state == "idle" and
                                                                          "不能" in r["message"] else "text-blue-800"))
                    with ui.row().classes("gap-2 mt-2"):
                        if state in ("idle", "starting"):
                            ui.button(f"开始录制（{hk['toggle']}）", icon="fiber_manual_record", color="red",
                                      on_click=rec_start).set_enabled(state == "idle")
                            ui.button("预检", icon="fact_check", on_click=lambda: call("rec.precheck")) \
                                .props("outline").set_enabled(state == "idle")
                        elif state in ("recording", "stopping"):
                            ui.button(f"结束录制（{hk['toggle']}）", icon="stop", color="grey-9",
                                      on_click=rec_stop).classes("px-8").set_enabled(state == "recording")
                        elif state == "labeling":
                            if rec.get("interrupted"):
                                ui.label(f"自动中断：{rec.get('interrupt_reason')}").classes("text-red-700 font-medium")
                            for lbl, col in (("success", "positive"), ("fail", "negative"), ("discard", "grey")):
                                ui.button(f"{(r.get('labels') or {}).get(lbl, lbl)}（{hk.get(lbl, '')}）", color=col,
                                          on_click=lambda lbl=lbl: rec_label(lbl)).classes("px-6")
                    ui.label(f"保存到 {r.get('root', '')}/<任务>/<时间>/；丢弃的移到 _discarded/。"
                             f"快捷键：{hk['toggle']} 开始 / 结束，{hk.get('success')} / {hk.get('fail')} / "
                             f"{hk.get('discard')} 标成功 / 失败 / 丢弃（输入框里不响应）。录制和机械臂 RUN / STOP 不联动。") \
                        .classes("text-xs text-gray-600")
                    evs = rec.get("events") or []
                    if evs:
                        with ui.expansion(f"本段事件（{len(evs)}）", value=True).classes("w-full text-sm"):
                            for e in evs:
                                extra = {k: v for k, v in e.items() if k not in ("t", "type")}
                                ui.label(f"{time.strftime('%H:%M:%S', time.localtime(e['t']))} {e['type']} "
                                         f"{json.dumps(extra, ensure_ascii=False)}").classes("text-xs")
                    if r.get("log") and state != "idle":
                        with ui.expansion("ros2 bag record 输出").classes("w-full text-xs"):
                            for line in r["log"]:
                                ui.label(line).classes("text-xs font-mono break-all")

                sec = Section(render_rec_control, lambda s: {k: _mod(s, "recorder").get(k) for k in
                                                             ("state", "message", "recording", "labels", "root", "log")})
                sec.build(status)
                sections.append(sec)
                sec = Section(render_rec_live, lambda s: (_mod(s, "recorder").get("state"), _mod(s, "recorder").get("live")))
                sec.build(status)
                sections.append(sec)

            async def on_key(e: Any) -> None:
                if not e.action.keydown or e.action.repeat:
                    return
                key = e.key.name
                state = _mod(status, "recorder").get("state")
                if key == hk.get("toggle"):
                    if state == "idle":
                        await rec_start()
                    elif state == "recording":
                        await rec_stop()
                elif state == "labeling":
                    for lbl in ("success", "fail", "discard"):
                        if key == str(hk.get(lbl)):
                            await rec_label(lbl)

            # 按钮获得焦点后也要响应快捷键，所以不忽略 button。
            ui.keyboard(on_key=on_key, ignore=["input", "textarea", "select"])
            with ui.card().classes("w-full ds-card"):
                ui.label("预检").classes("text-lg font-bold")
                sec = Section(render_rec_precheck, lambda s: _mod(s, "recorder").get("precheck"))
                sec.build(status)
                sections.append(sec)
            with ui.card().classes("w-full ds-card"):
                ui.label("录哪些（勾选）").classes("text-lg font-bold")
                sec = Section(render_rec_selection, lambda s: {k: _mod(s, "recorder").get(k) for k in
                                                               ("state", "profile", "streams", "topics", "resolved")})
                sec.build(status)
                sections.append(sec)
            with ui.card().classes("w-full ds-card"):
                ui.label("最近的演示").classes("text-lg font-bold")
                sec = Section(render_rec_episodes, lambda s: {k: _mod(s, "recorder").get(k) for k in
                                                              ("last_episode", "episodes", "root", "labels")})
                sec.build(status)
                sections.append(sec)
        with ui.tab_panel(tab_calib):
            with ui.card().classes("w-full ds-card"):
                ui.label("SlimeVR 标定").classes("text-lg font-bold")
                ui.label("与官方一致：Full reset（I 姿）→ Mounting reset（T 姿）。做完即算已标定；"
                         "「仅验证」可选跑动态检查。对照上方火柴人预览；Foxglove 3D 仍可看两肩方向箭头。") \
                    .classes("text-xs text-gray-400")
                sec = Section(render_calib, lambda s: (
                    _mod(s, "calibration"),
                    {k: _mod(s, "skeleton").get(k) for k in ("connected", "placement", "yaw_deg", "human_dirs_fresh",
                                                             "bones", "error")},
                    round((_mod(s, "skeleton").get("rate_hz") or 0) / 5),
                    s.get("interlock", {}).get("actions", {}).get("calib.start")))
                sec.build(status)
                sections.append(sec)
        with ui.tab_panel(tab_glove):
            with ui.card().classes("w-full ds-card"):
                ui.label("手套标定").classes("text-lg font-bold")
                sec = Section(render_glove_calib, lambda s: (_mod(s, "glove").get("wizard"), _mod(s, "glove").get("hands"),
                                                             s.get("interlock", {}).get("actions", {}).get("glove.calibrate")))
                sec.build(status)
                sections.append(sec)
        with ui.tab_panel(tab_ext):
            with ui.card().classes("w-full ds-card"):
                ui.label("外参与安装位姿").classes("text-lg font-bold")
                sec = Section(render_extrinsics, lambda s: _mod(s, "extrinsics"))
                sec.build(status)
                sections.append(sec)
        main_panel = ui.tab_panel(tab_main)
    with main_panel, ui.row().classes("w-full items-start gap-4 no-wrap"):
        with ui.column().classes("w-1/2 gap-4"):
            with ui.card().classes("w-full ds-card"):
                ui.label("服务").classes("text-lg font-bold")
                sec = Section(render_services, lambda s: (s.get("services"), s.get("busy")))
                sec.build(status)
                sections.append(sec)
            with ui.card().classes("w-full ds-card"):
                ui.label("自检结果").classes("text-lg font-bold")
                sec = Section(render_precheck, lambda s: (
                    (_mod(s, "health").get("precheck") or {}).get("t"), _mod(s, "health").get("precheck_running")))
                sec.build(status)
                sections.append(sec)
        with ui.column().classes("w-1/2 gap-4"):
            with ui.card().classes("w-full ds-card"):
                ui.label("机械臂").classes("text-lg font-bold")
                sec = Section(render_arm, lambda s: (s.get("modules", {}).get("teleop"),
                                                     s.get("interlock", {}).get("actions"),
                                                     (s.get("interlock", {}).get("conditions", {}) or {}).get("mocap.ok")))
                sec.build(status)
                sections.append(sec)
            with ui.card().classes("w-full ds-card"):
                ui.label("手套与灵巧手").classes("text-lg font-bold")
                sec = Section(render_glove, lambda s: (s.get("modules", {}).get("glove"),
                                                       s.get("interlock", {}).get("actions", {}).get("glove.start")))
                sec.build(status)
                sections.append(sec)
            with ui.card().classes("w-full ds-card"):
                ui.label("SlimeVR").classes("text-lg font-bold")
                sec = Section(render_slimevr, lambda s: s.get("modules", {}).get("slimevr"))
                sec.build(status)
                sections.append(sec)
            with ui.card().classes("w-full ds-card"):
                ui.label("传感器（启用 / 显示）").classes("text-lg font-bold")
                sec = Section(render_sensors, lambda s: (s.get("modules", {}).get("sensors"),
                                                         s.get("modules", {}).get("viz"),
                                                         (s.get("modules", {}).get("health", {}).get("status", {}) or {})
                                                         .get("streams")))
                sec.build(status)
                sections.append(sec)

    # ------------------------------------------------------------ 日志
    with ui.card().classes("w-full ds-card"):
        ui.label("日志").classes("text-lg font-bold")
        names = list((status.get("services") or {}).keys())
        log_state = {"service": names[0] if names else "", "after": 0}
        with ui.tabs() as tabs:
            for n in names:
                ui.tab(n, label=status["services"][n]["label"])
            ui.tab("__events__", label="事件")
        log_view = ui.log(max_lines=2000).classes("w-full h-96 text-xs")

        async def switch_tab(e: Any) -> None:
            value = e.value if isinstance(e.value, str) else e.value.props["name"]
            log_state["service"] = value
            log_state["after"] = 0
            log_view.clear()
            await pull_logs()

        tabs.on_value_change(switch_tab)
        if names:
            tabs.set_value(names[0])

        async def pull_logs() -> None:
            svc = log_state["service"]
            if not svc:
                return
            if svc == "__events__":
                evs = status.get("events", [])
                last = log_state.get("after", 0)
                for ev in evs:
                    if ev["ts"] > last:
                        stamp = time.strftime("%H:%M:%S", time.localtime(ev["ts"]))
                        log_view.push(f"{stamp} {ev['type']} {json.dumps(ev['data'], ensure_ascii=False)}")
                        log_state["after"] = ev["ts"]
                return
            try:
                data = await api.get(f"/api/services/{svc}/logs", after=log_state["after"], limit=1000)
            except httpx.HTTPError:
                return
            for line in data["lines"]:
                stamp = time.strftime("%H:%M:%S", time.localtime(line["ts"]))
                log_view.push(f"{stamp} {line['text']}")
            log_state["after"] = data["last_seq"]

    # ------------------------------------------------------------ 刷新与心跳
    last_cd: dict[str, Any] = {}

    def wizard_active(s: dict) -> bool:
        cw = (_mod(s, "calibration").get("wizard") or {}).get("state")
        gw = (_mod(s, "glove").get("wizard") or {}).get("state")
        return cw in ("running", "paused") or gw in ("running", "paused", "preview", "saving")

    def beep_on_countdown(s: dict) -> None:
        for key, w in (("calib", _mod(s, "calibration").get("wizard") or {}),
                       ("glove", _mod(s, "glove").get("wizard") or {})):
            cd, phase = w.get("countdown"), w.get("phase")
            prev = last_cd.get(key)
            prev_phase = (prev or {}).get("phase")
            if cd and cd != (prev or {}).get("cd"):
                ui.run_javascript(BEEP_JS % (660, 0.08))
            elif phase == "capture" and prev_phase != "capture":
                ui.run_javascript(BEEP_JS % (990, 0.3))
            elif prev_phase in ("confirm", "capture") and phase not in ("confirm", "capture"):
                ui.run_javascript(BEEP_JS % (440, 0.8))   # 长音：可以放下 / 采集结束
            last_cd[key] = {"cd": cd, "phase": phase}

    async def refresh(full: bool) -> None:
        nonlocal status
        try:
            status = await api.get("/api/status")
            conn.set_text("后端已连接")
            conn.props("color=green")
        except httpx.HTTPError:
            conn.set_text("后端未连接")
            conn.props("color=red")
            return
        busy = status.get("busy")
        busy_badge.set_text({"start_all": "启动中…", "stop_all": "关闭中…"}.get(busy, busy or ""))
        busy_badge.set_visibility(bool(busy))
        rec_badge.set_visibility(_mod(status, "recorder").get("state") == "recording")
        for sec in sections:
            sec.update(status)
        beep_on_countdown(status)
        if full:
            await pull_logs()

    async def tick() -> None:
        await refresh(True)

    async def fast_tick() -> None:
        # 向导进行中（倒计时、预览数值条）每 0.25 s 刷新一次，平时只靠 1 s 的 tick。
        if wizard_active(status):
            await refresh(False)

    async def heartbeat() -> None:
        try:
            await api.post("/api/ui/heartbeat", {"client": client_id}, timeout=2.0)
        except httpx.HTTPError:
            pass

    busy_badge.set_visibility(bool(status.get("busy")))
    rec_badge.set_visibility(_mod(status, "recorder").get("state") == "recording")
    ui.timer(1.0, tick)
    ui.timer(0.25, fast_tick)
    ui.timer(1.0, heartbeat)
    ui.timer(0.1, refresh_skel)


def main() -> None:
    global api, API
    parser = argparse.ArgumentParser(prog="python -m station.ui")
    parser.add_argument("--api", default=None, help="后端地址，默认读 station.yaml 的 api")
    parser.add_argument("--host", default=None)
    parser.add_argument("--port", type=int, default=None)
    args = parser.parse_args()
    from station.core.config import Config  # 只读端口配置，不涉及业务

    cfg = Config()
    API = args.api or f"http://{cfg.get('api.host', '127.0.0.1')}:{cfg.get('api.port', 8790)}"
    api = Api(API)
    ui.run(host=args.host or cfg.get("ui.host", "127.0.0.1"), port=args.port or int(cfg.get("ui.port", 8791)),
           title=APP_NAME, reload=False, show=False, language="zh-CN", show_welcome_message=False,
           favicon="📡")


if __name__ in {"__main__", "__mp_main__"}:
    main()
