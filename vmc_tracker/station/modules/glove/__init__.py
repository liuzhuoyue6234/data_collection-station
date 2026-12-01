"""遥操手套与灵巧手（STATION_DESIGN.md 第 8 节）：启停、标定文件检查、手套标定向导、掉线监测。

因时手装左臂、走脚本 left 通道，由手套遥操脚本直接开串口驱动；
Linker L6 装右臂、走 right 通道，由 linker_driver 节点驱动。对应关系全部来自 hands.yaml。
bringup 里的因时手节点在 station 下已关闭（station.yaml 的 arm_stack 参数），不会重复打开串口。

标定向导（8.5）：停 glove_teleop（两只手保持当前姿态）→ 自己接收手套数据 → 逐步倒计时采集 →
算标定、检查 → 预览（手套映射成手的原始量发到 /station/hand_preview/<手>，hand_state_adapter
拿来驱动 Foxglove 里的手模型，不驱动真手）→ 操作员确认 → 旧文件备份、写新文件 → 恢复 glove_teleop。
掉线（8.7）：glove_teleop 运行中看 /glove/<通道>/status，掉线 / 恢复发 glove.dropout / glove.recovered。
"""

from __future__ import annotations

import asyncio
import errno
import json
import os
import shutil
import socket
import time
from datetime import datetime
from pathlib import Path
from typing import Any

from station.core.registry import Context, Module, run_blocking

from . import calib as gcalib
from .frames import ADC_COUNT, FrameParser
from .source import GloveSource

ALIVE = ("starting", "running", "unready", "orphan", "stopping")

# 新版 teleop 禁止「缺串口自动回退仿真」，未插因时手时会直接退码 1。
# 上位机在启动前把缺失的 --left-hand-port 改成显式 sim，仍可单侧遥操 Linker。
_LEFT_HAND_PORT_FLAG = "--left-hand-port"
_SIM_PORTS = frozenset({"sim", "virtual", "none"})


def apply_inspire_port_fallback(cmd: list[str],
                                exists: Any = os.path.exists) -> list[str]:
    """若 --left-hand-port 指向不存在的设备节点，改成 sim；已是 sim/virtual 则不动。"""
    out = list(cmd)
    try:
        i = out.index(_LEFT_HAND_PORT_FLAG)
    except ValueError:
        return out
    if i + 1 >= len(out):
        return out
    port = str(out[i + 1])
    if port.lower() in _SIM_PORTS or not port.startswith("/"):
        return out
    if exists(port):
        return out
    out[i + 1] = "sim"
    return out


def check_calib_file(path: str, channels: list[int], warn_span: dict[str, float],
                     script_min: float) -> dict:
    """检查一份标定文件。level: ok / warn / error。"""
    res: dict[str, Any] = {"file": path, "exists": False, "level": "error", "problems": [],
                           "spans": [], "mtime": None}
    p = Path(path) if path else None
    if p is None or not p.is_file():
        res["problems"].append(f"标定文件不存在：{path}")
        return res
    res["exists"] = True
    res["mtime"] = p.stat().st_mtime
    try:
        data = json.loads(p.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        res["problems"].append(f"读不了 JSON：{exc}")
        return res
    mn, mx = data.get("calib_min"), data.get("calib_max")
    if not (isinstance(mn, list) and isinstance(mx, list) and len(mn) == ADC_COUNT and len(mx) == ADC_COUNT):
        res["problems"].append(f"calib_min / calib_max 必须各有 {ADC_COUNT} 个数")
        return res
    errors, warns = [], []
    st = data.get("calib_straight")
    if not (isinstance(st, list) and len(st) == ADC_COUNT):
        warns.append("缺少 calib_straight（脚本仍可运行，屈伸方向按 min→max 处理）")
    for ch in channels:
        span = float(mx[ch]) - float(mn[ch])
        kind = "lateral" if ch % 4 == 0 else "flex"
        res["spans"].append({"channel": ch, "kind": kind, "min": mn[ch], "max": mx[ch], "span": round(span, 1)})
        if abs(span) < script_min:
            errors.append(f"通道 {ch} 行程 {abs(span):.0f} ADC 低于脚本下限 {script_min:.0f}，这根手指不会动")
        elif abs(span) < float(warn_span.get(kind, 0)):
            warns.append(f"通道 {ch}（{'侧摆' if kind == 'lateral' else '屈伸'}）行程只有 {abs(span):.0f} ADC")
    res["problems"] = errors + warns
    res["level"] = "error" if errors else ("warn" if warns else "ok")
    return res


def probe_udp(port: int, seconds: float, dev_ids: dict[str, int]) -> dict:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind(("0.0.0.0", port))
    except OSError as exc:
        sock.close()
        busy = exc.errno == errno.EADDRINUSE
        return {"transport": "udp", "ok": False, "error": f"UDP {port} {'已被占用' if busy else '绑定失败'}：{exc}",
                "gloves": {}}
    sock.settimeout(0.1)
    parsers: dict[Any, FrameParser] = {}
    counts: dict[int, int] = {}
    addrs: dict[int, str] = {}
    end = time.monotonic() + seconds
    try:
        while time.monotonic() < end:
            try:
                data, addr = sock.recvfrom(2048)
            except socket.timeout:
                continue
            parser = parsers.setdefault(addr, FrameParser())
            for fr in parser.feed(data):
                counts[fr.dev_id] = counts.get(fr.dev_id, 0) + 1
                addrs[fr.dev_id] = f"{addr[0]}:{addr[1]}"
    finally:
        sock.close()
    gloves = {}
    for hand, dev_id in dev_ids.items():
        n = counts.get(dev_id, 0)
        gloves[hand] = {"dev_id": dev_id, "frames": n, "rate_hz": round(n / seconds, 1),
                        "online": n > 0, "source": addrs.get(dev_id, "")}
    unknown = sorted(d for d in counts if d not in dev_ids.values())
    return {"transport": "udp", "ok": all(g["online"] for g in gloves.values()), "gloves": gloves,
            "unknown_dev_ids": unknown, "crc_errors": sum(p.crc_errors for p in parsers.values())}


def probe_uart(ports: dict[str, str], seconds: float, baud: int = 115200) -> dict:
    import serial  # pyserial；只在 UART 模式需要

    gloves = {}
    for hand, path in ports.items():
        info: dict[str, Any] = {"port": path, "frames": 0, "online": False, "dev_ids": []}
        if not path or not os.path.exists(path):
            info["error"] = f"{path} 不存在"
            gloves[hand] = info
            continue
        parser = FrameParser()
        try:
            with serial.Serial(path, baud, timeout=0.1) as ser:
                end = time.monotonic() + seconds
                ids = set()
                while time.monotonic() < end:
                    for fr in parser.feed(ser.read(512)):
                        info["frames"] += 1
                        ids.add(fr.dev_id)
                info["dev_ids"] = sorted(ids)
        except (OSError, serial.SerialException) as exc:
            info["error"] = f"打不开 {path}：{exc}"
        info["crc_errors"] = parser.crc_errors
        info["rate_hz"] = round(info["frames"] / seconds, 1)
        info["online"] = info["frames"] > 0
        gloves[hand] = info
    return {"transport": "uart", "ok": all(g["online"] for g in gloves.values()), "gloves": gloves}


class GloveModule(Module):
    name = "glove"

    def __init__(self) -> None:
        self.calib: dict[str, dict] = {}
        self.last_probe: dict | None = None
        self.last_start: dict | None = None
        self.inspire_port_fallback: str | None = None
        self._task: asyncio.Task | None = None
        self._mon_task: asyncio.Task | None = None
        self._wiz_task: asyncio.Task | None = None
        self._cmds: asyncio.Queue = asyncio.Queue()
        self._cancels: list = []
        self.glove_status: dict[str, dict] = {}
        self.glove_status_t: dict[str, float] = {}
        self.online: dict[str, bool] = {}
        self.offline_since: dict[str, float] = {}
        self.dropouts: list[dict] = []
        self.wizard: dict[str, Any] = self._wiz_idle()
        self.source: GloveSource | None = None

    async def start(self, ctx: Context) -> None:
        self.ctx = ctx
        rewriters = getattr(ctx.supervisor, "cmd_rewriters", None)
        if rewriters is not None:
            rewriters.setdefault("glove_teleop", []).append(self._rewrite_teleop_cmd)
        il = ctx.interlock
        il.register("glove.calib_files_ok", self.name, "两只手的标定文件存在且通过检查")
        il.register("glove.not_calibrating", self.name, "当前不在手套标定流程中", initial=True)
        self.check_calib()
        sub = ctx.registry.capability("ros.subscribe")
        if sub is not None:
            for hand, h in self._hands().items():
                ch = h.get("teleop_channel", hand)
                try:
                    self._cancels.append(sub(f"/glove/{ch}/status", "std_msgs/msg/String",
                                             lambda m, hand=hand: self._on_glove_status(hand, m)))
                except Exception:
                    pass
        self._task = asyncio.ensure_future(self._loop())
        self._mon_task = asyncio.ensure_future(self._monitor_loop())

    async def stop(self) -> None:
        for t in (self._task, self._mon_task, self._wiz_task):
            if t:
                t.cancel()
        if self.source:
            self.source.stop()
        for c in self._cancels:
            try:
                c()
            except Exception:
                pass

    async def _loop(self) -> None:
        while True:
            await asyncio.sleep(5.0)
            try:
                self.check_calib()
            except Exception:
                pass

    # ------------------------------------------------------------ 掉线监测（8.7）
    def _on_glove_status(self, hand: str, msg: Any) -> None:
        try:
            self.glove_status[hand] = json.loads(msg.data)
            self.glove_status_t[hand] = time.monotonic()
        except (ValueError, TypeError):
            pass

    def _teleop_running(self) -> bool:
        svc = self.ctx.supervisor.services.get("glove_teleop")
        return bool(svc and svc.state.value == "running")

    async def _monitor_loop(self) -> None:
        while True:
            await asyncio.sleep(0.5)
            try:
                self._monitor_once()
            except Exception:
                pass

    def _monitor_once(self) -> None:
        offline_s = float(self._gloves().get("offline_s", 2.5))
        now = time.monotonic()
        watching = self._teleop_running() and self.wizard["state"] == "idle"
        for hand, h in self._hands().items():
            t = self.glove_status_t.get(hand)
            st = self.glove_status.get(hand) or {}
            ok = t is not None and now - t < offline_s and bool(st.get("online"))
            was = self.online.get(hand)
            if not watching:
                self.online.pop(hand, None)
                self.offline_since.pop(hand, None)
                continue
            if was is None:
                if ok:
                    self.online[hand] = True
                continue
            if was and not ok:
                self.online[hand] = False
                self.offline_since[hand] = time.time()
                ev = {"hand": hand, "label": h.get("label", hand), "side": h.get("arm_side"),
                      "channel": h.get("teleop_channel"), "t": time.time()}
                self.dropouts.insert(0, dict(ev))
                del self.dropouts[20:]
                self.ctx.bus.publish("glove.dropout", ev, source=self.name)
            elif not was and ok:
                self.online[hand] = True
                t0 = self.offline_since.pop(hand, time.time())
                dur = round(time.time() - t0, 2)
                if self.dropouts and self.dropouts[0]["hand"] == hand and "duration_s" not in self.dropouts[0]:
                    self.dropouts[0]["duration_s"] = dur
                self.ctx.bus.publish("glove.recovered", {"hand": hand, "side": h.get("arm_side"),
                                                         "duration_s": dur}, source=self.name)

    # ------------------------------------------------------------ 配置
    def _hands(self) -> dict[str, dict]:
        return self.ctx.config.hands

    def _gloves(self) -> dict:
        return self.ctx.config.gloves

    def transport(self) -> str:
        return str(self._gloves().get("transport", "udp"))

    def _rewrite_teleop_cmd(self, cmd: list[str]) -> list[str]:
        """启动 glove_teleop 时：因时手串口不存在则 --left-hand-port:=sim。"""
        new = apply_inspire_port_fallback(cmd)
        if new != cmd:
            try:
                i = new.index(_LEFT_HAND_PORT_FLAG)
                self.inspire_port_fallback = new[i + 1] if i + 1 < len(new) else "sim"
            except ValueError:
                self.inspire_port_fallback = "sim"
        else:
            self.inspire_port_fallback = None
        return new

    # ------------------------------------------------------------ 动作
    def check_calib(self) -> dict:
        cc = self._gloves().get("calib_check", {}) or {}
        warn_span = cc.get("warn_span", {"flex": 100, "lateral": 50})
        script_min = cc.get("script_min_span", {})
        out = {}
        for hand, h in self._hands().items():
            out[hand] = check_calib_file(h.get("calib_file", ""), list(h.get("channels", [])),
                                         warn_span, float(script_min.get(hand, 10)))
            out[hand]["label"] = h.get("label", hand)
        self.calib = out
        bad = [f"{v['label']}：{v['problems'][0]}" for v in out.values() if v["level"] == "error"]
        self.ctx.interlock.set("glove.calib_files_ok", not bad, "；".join(bad))
        return out

    async def probe(self, seconds: float | None = None) -> dict:
        sup = self.ctx.supervisor
        seconds = float(seconds or self._gloves().get("probe_s", 1.0))
        tele = sup.services.get("glove_teleop")
        if tele is not None and tele.state.value in ALIVE:
            self.last_probe = {"transport": self.transport(), "ok": None, "gloves": {},
                               "skipped": "手套遥操正在运行，接收端被它占用，未探测"}
            return self.last_probe
        if self.source is not None:
            self.last_probe = {"transport": self.transport(), "ok": None, "gloves": {},
                               "skipped": "手套标定正在接收手套数据，未探测"}
            return self.last_probe
        hands = self._hands()
        if self.transport() == "udp":
            ids = {hand: int(h.get("glove_dev_id")) for hand, h in hands.items()}
            res = await run_blocking(probe_udp, int(self._gloves().get("udp_port", 8080)), seconds, ids)
        else:
            ports = {hand: str(h.get("glove_serial", "")) for hand, h in hands.items()}
            res = await run_blocking(probe_uart, ports, seconds)
        res["t"] = time.time()
        self.last_probe = res
        return res

    def set_transport(self, transport: str) -> dict:
        if transport not in ("udp", "uart"):
            raise ValueError("transport 只能是 udp 或 uart")
        tele = self.ctx.supervisor.services.get("glove_teleop")
        if tele is not None and tele.state.value in ALIVE:
            raise ValueError("手套遥操正在运行，先停止再切换连接方式")
        self.ctx.config.set_state("glove_transport", transport)
        self.ctx.bus.publish("glove.transport", {"transport": transport}, source=self.name)
        return {"transport": transport}

    async def start_teleop(self) -> dict:
        """8.3 的启动顺序：Linker 驱动就绪 → 探测手套 → 手套遥操。"""
        sup = self.ctx.supervisor
        steps: list[dict] = []
        self.check_calib()
        drv = await sup.start("linker_driver")
        steps.append({"step": "linker_driver", "state": drv["state"], "message": drv["message"]})
        if drv["state"] not in ("running", "external", "orphan"):
            self.last_start = {"ok": False, "steps": steps, "t": time.time()}
            return self.last_start
        probe = await self.probe()
        offline = [h for h, g in probe.get("gloves", {}).items() if not g.get("online")]
        online = [h for h, g in probe.get("gloves", {}).items() if g.get("online")]
        if probe.get("error") or probe.get("skipped"):
            probe_msg = probe.get("error") or probe.get("skipped")
        elif not online and not offline:
            probe_msg = "未探测到手套状态"
        elif offline and online:
            probe_msg = f"已在线：{', '.join(online)}；未在线：{', '.join(offline)}（可单只遥操，连上即跟）"
        elif offline:
            probe_msg = f"暂未收到手套数据：{', '.join(offline)}（仍启动；连上哪只哪只跟）"
        else:
            probe_msg = "两只手套都在"
        # 单只在线也算探测通过；完全没有手套也不挡启动（脚本侧按手独立跟）
        steps.append({"step": "probe", "ok": bool(online) or probe.get("ok") is None,
                      "message": probe_msg})
        tele = await sup.start("glove_teleop")
        step = {"step": "glove_teleop", "state": tele["state"], "message": tele["message"]}
        if self.inspire_port_fallback:
            step["inspire_port"] = self.inspire_port_fallback
            step["message"] = (tele["message"] or "") + (
                f"；因时手串口未插入，左手已用 {self.inspire_port_fallback}"
            )
        steps.append(step)
        if "hands_viz" in sup.services:
            viz = await sup.start("hands_viz")
            steps.append({"step": "hands_viz", "state": viz["state"], "message": viz["message"]})
        self.last_start = {"ok": tele["state"] == "running", "steps": steps, "t": time.time()}
        return self.last_start

    async def stop_teleop(self) -> dict:
        sup = self.ctx.supervisor
        await sup.stop("glove_teleop")
        await sup.stop("linker_driver")
        return {"glove_teleop": sup.services["glove_teleop"].state.value,
                "linker_driver": sup.services["linker_driver"].state.value}

    # ------------------------------------------------------------ 标定向导（8.5）
    @staticmethod
    def _wiz_idle() -> dict:
        return {"state": "idle", "hands": [], "thumb": False, "step": None, "step_index": None,
                "steps": [], "phase": None, "countdown": None, "title": "", "instructions": "",
                "message": "", "steps_done": {}, "checks": {}, "preview": {}, "gestures": {},
                "result": None, "rates": {}}

    def _wiz_cfg(self) -> dict:
        return self._gloves().get("calib_wizard", {}) or {}

    def calib_start(self, hands: list[str] | None = None, thumb: bool = False) -> dict:
        all_hands = list(self._hands())
        hands = list(hands or all_hands)
        unknown = [h for h in hands if h not in all_hands]
        if unknown:
            raise ValueError(f"未知的手：{unknown}（可选 {all_hands}）")
        if self._wiz_task and not self._wiz_task.done():
            raise RuntimeError("手套标定已经在进行")
        self._cmds = asyncio.Queue()
        self._wiz_task = asyncio.ensure_future(self._calib_run(hands, bool(thumb)))
        return {"started": hands, "thumb": bool(thumb)}

    def _cmd(self, cmd: str, allowed: tuple[str, ...]) -> dict:
        if self.wizard["state"] not in allowed:
            raise RuntimeError(f"手套标定当前状态 {self.wizard['state']}，不能 {cmd}")
        self._cmds.put_nowait(cmd)
        return {"ok": True}

    def calib_retry(self) -> dict:
        return self._cmd("retry", ("paused",))

    def calib_redo(self) -> dict:
        return self._cmd("redo", ("preview", "paused"))

    def calib_confirm(self) -> dict:
        errors = [c["text"] for hand in self.wizard["checks"].values() for c in hand if c["level"] == "error"]
        if errors:
            raise RuntimeError("检查有错误，不能保存：" + "；".join(errors[:3]))
        return self._cmd("confirm", ("preview",))

    def calib_abort(self) -> dict:
        if self._wiz_task and not self._wiz_task.done():
            self._cmds.put_nowait("abort")
            if self.wizard["state"] not in ("paused", "preview"):
                self._wiz_task.cancel()
        return {"ok": True}

    def calib_gesture(self, gesture: str, ok: bool) -> dict:
        if self.wizard["state"] != "preview":
            raise RuntimeError("只有预览阶段才能确认手势")
        if gesture not in {g["id"] for g in gcalib.GESTURES}:
            raise ValueError(f"未知手势 {gesture}")
        self.wizard["gestures"][gesture] = bool(ok)
        return {"gestures": self.wizard["gestures"]}

    async def _calib_run(self, hands: list[str], thumb: bool) -> None:
        sup = self.ctx.supervisor
        il = self.ctx.interlock
        cfg = self._wiz_cfg()
        steps = list(gcalib.STEPS) + (list(gcalib.THUMB_STEPS) if thumb else [])
        self.wizard = self._wiz_idle()
        self.wizard.update(state="running", hands=hands, thumb=thumb,
                           steps=[{"id": s["id"], "title": s["title"]} for s in steps])
        il.set("glove.not_calibrating", False, "手套标定进行中")
        self.ctx.bus.publish("glove.calib_started", {"hands": hands, "thumb": thumb}, source=self.name)
        tele = sup.services.get("glove_teleop")
        was_running = bool(tele and tele.state.value in ALIVE)
        record: dict[str, Any] = {"calib_id": "glove_" + datetime.now().strftime("%Y%m%d_%H%M%S"),
                                  "transport": self.transport(), "hands": {}, "saved": False}
        saved = False
        try:
            if was_running:
                self.wizard["message"] = "停止手套遥操（两只手保持当前姿态）"
                await sup.stop("glove_teleop")
            all_hands = self._hands()
            sel = {h: all_hands[h] for h in hands}
            self.source = GloveSource(self.transport(), sel, int(self._gloves().get("udp_port", 8080)))
            await run_blocking(self.source.start)
            await self._wait_gloves(hands)
            while True:
                means, stds = await self._capture_steps(steps, hands, cfg)
                result = self._compute(hands, means, stds, cfg, record)
                cmd = await self._preview(hands, result)
                if cmd == "redo":
                    continue
                if cmd == "abort":
                    raise asyncio.CancelledError()
                break
            self.wizard.update(state="saving", phase=None, message="备份旧文件、写新标定")
            paths = await run_blocking(self._save_files, hands, result)
            record["saved"] = saved = True
            record["files"] = paths
        except asyncio.CancelledError:
            self.wizard["message"] = "已中止，标定文件没有改动"
        except Exception as exc:
            self.wizard["message"] = f"出错：{exc}"
        finally:
            if self.source:
                await run_blocking(self.source.stop)
                self.source = None
            record["t_end"] = time.time()
            record["gestures"] = dict(self.wizard.get("gestures", {}))
            rec_path = await run_blocking(self._write_record, record)
            self.check_calib()
            il.set("glove.not_calibrating", True, "")
            restart = ""
            if was_running:
                res = await sup.start("glove_teleop")
                restart = f"；手套遥操已恢复（{res['state']}）"
            self.wizard.update(state="done" if saved else "aborted", phase=None, countdown=None, step=None,
                               title="手套标定已保存" if saved else "手套标定没有保存", instructions="",
                               result={"saved": saved, "record": rec_path, "files": record.get("files")},
                               message=(f"已保存，记录 {rec_path}" if saved else self.wizard["message"]) + restart)
            self.ctx.bus.publish("glove.calibrated" if saved else "glove.calib_aborted",
                                 {"hands": hands, "record": rec_path}, source=self.name)

    async def _wait_gloves(self, hands: list[str]) -> None:
        assert self.source is not None
        while True:
            self.wizard.update(phase="wait", title="等待手套数据", instructions="戴好手套，确认手套已开机。")
            await asyncio.sleep(1.0)
            rates = {h: self.source.rate(h) for h in hands}
            self.wizard["rates"] = rates
            missing = [self._hands()[h].get("label", h) for h, r in rates.items() if r <= 0]
            if not missing:
                return
            self.wizard.update(state="paused", message=f"收不到手套数据：{'、'.join(missing)}（没电、没开或 dev_id 配错）")
            if await self._cmds.get() == "abort":
                raise asyncio.CancelledError()
            self.wizard["state"] = "running"

    async def _capture_steps(self, steps: list[dict], hands: list[str], cfg: dict):
        assert self.source is not None
        means: dict[str, dict[str, list[float]]] = {h: {} for h in hands}
        stds: dict[str, dict[str, list[float]]] = {h: {} for h in hands}
        max_std = float(cfg.get("max_std_adc", 15.0))
        i = 0
        self.wizard["steps_done"] = {}
        while i < len(steps):
            s = steps[i]
            self.wizard.update(state="running", step=s["id"], step_index=i, title=s["title"],
                               instructions=s["instructions"], message="")
            end = time.monotonic() + float(cfg.get("countdown_s", 3.0))
            while (left := end - time.monotonic()) > 0:
                self.wizard.update(phase="countdown", countdown=int(left) + 1)
                await asyncio.sleep(0.1)
            self.wizard.update(phase="capture", countdown=None)
            frames = await self._capture(hands, int(cfg.get("frames", 50)), float(cfg.get("capture_timeout_s", 3.0)))
            problems = []
            for h in hands:
                if len(frames[h]) < 10:
                    problems.append(f"{self._hands()[h].get('label', h)} 只采到 {len(frames[h])} 帧")
                    continue
                m, sd = gcalib.stats(frames[h])
                means[h][s["id"]], stds[h][s["id"]] = m, sd
                chans = self._step_channels(h, s["id"])
                shaky = [ch for ch in chans if sd[ch] > max_std]
                if shaky:
                    problems.append(f"{self._hands()[h].get('label', h)} 通道 {shaky} 抖动超过 {max_std:.0f} ADC")
            self.wizard["steps_done"][s["id"]] = not problems
            if problems:
                self.wizard.update(state="paused", phase="result",
                                   message="这一步没保持住：" + "；".join(problems) + "。重做这一步或中止")
                cmd = await self._cmds.get()
                if cmd == "abort":
                    raise asyncio.CancelledError()
                continue
            i += 1
        return means, stds

    def _step_channels(self, hand: str, step: str) -> list[int]:
        if step.startswith("thumb"):
            return [0, 1, 2, 3]
        return list(self._hands()[hand].get("channels", []))

    async def _capture(self, hands: list[str], n: int, timeout: float) -> dict[str, list[list[float]]]:
        assert self.source is not None
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            got = {h: self.source.since(h, t0) for h in hands}
            if all(len(v) >= n for v in got.values()):
                return {h: v[:n] for h, v in got.items()}
            await asyncio.sleep(0.02)
        return {h: self.source.since(h, t0)[:n] for h in hands}

    def _compute(self, hands: list[str], means: dict, stds: dict, cfg: dict, record: dict) -> dict:
        script_min = self._gloves().get("calib_check", {}).get("script_min_span", {})
        result, checks_out = {}, {}
        for h in hands:
            hand = self._hands()[h]
            old = _read_json(hand.get("calib_file", ""))
            new = gcalib.compute(means[h], base=old)
            chk_cfg = dict(self._gloves().get("calib_check", {}) or {})
            chk_cfg["max_std_adc"] = cfg.get("max_std_adc", 15.0)
            checks_out[h] = gcalib.check(new, stds[h], list(hand.get("channels", [])), old, chk_cfg,
                                         float(script_min.get(h, 10)))
            result[h] = new
            record["hands"][h] = {"glove_dev_id": hand.get("glove_dev_id"), "glove_serial": hand.get("glove_serial"),
                                  "means": means[h], "stds": stds[h], "calib": new, "checks": checks_out[h],
                                  "file": hand.get("calib_file")}
        self.wizard["checks"] = checks_out
        return result

    async def _preview(self, hands: list[str], result: dict) -> str:
        """预览到操作员确认 / 重来 / 中止。期间把映射值发给 hand_state_adapter，Foxglove 里的手跟着动。"""
        assert self.source is not None
        self.wizard.update(state="preview", step="preview", phase="preview", title="预览",
                           instructions="按清单逐项做手势，看界面数值条和 Foxglove 里的手模型是否对应。真手不会动。",
                           gestures={g["id"]: None for g in gcalib.GESTURES}, message="")
        pub = self.ctx.registry.capability("ros.publish")
        while True:
            for h in hands:
                hand = self._hands()[h]
                adc = self.source.latest(h)
                if adc is None:
                    continue
                vals = gcalib.preview(adc, result[h], list(hand.get("channels", [])),
                                      hand.get("script_mapping", "linker"))
                self.wizard["preview"][h] = {"values": vals, "labels": hand.get("channel_labels", []),
                                             "range": hand.get("raw_range", [0, 255])}
                if pub is not None:
                    try:
                        pub(f"/station/hand_preview/{h}", "sensor_msgs/msg/JointState",
                            {"name": [f"ch{c}" for c in hand.get("channels", [])], "position": [float(v) for v in vals]})
                    except Exception:
                        pass
            try:
                cmd = await asyncio.wait_for(self._cmds.get(), timeout=1.0 / 30)
            except asyncio.TimeoutError:
                continue
            if cmd in ("confirm", "redo", "abort"):
                return cmd

    def _save_files(self, hands: list[str], result: dict) -> dict:
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        out = {}
        for h in hands:
            path = Path(self._hands()[h]["calib_file"])
            backup = None
            if path.is_file():
                backup = path.with_name(f"{path.name}.bak-{stamp}")
                shutil.copy2(path, backup)
            tmp = path.with_suffix(path.suffix + ".tmp")
            tmp.write_text(json.dumps(result[h], indent=4), encoding="utf-8")
            os.replace(tmp, path)
            out[h] = {"file": str(path), "backup": str(backup) if backup else None,
                      "sha256": _sha256(path)}
        return out

    def _write_record(self, record: dict) -> str:
        d = Path(self.ctx.config.get("paths.data", "station/data")) / "calibrations"
        d.mkdir(parents=True, exist_ok=True)
        p = d / f"{record['calib_id']}.json"
        p.write_text(json.dumps(record, ensure_ascii=False, indent=2), encoding="utf-8")
        return str(p)

    # ------------------------------------------------------------ 状态
    def status(self) -> dict:
        rate = self.ctx.registry.capability("ros.topic_rate")
        topics = {
            "inspire_cmd": "/cb_left_hand_control_cmd",
            "linker_cmd": "/cb_right_hand_control_cmd",
            "linker_state": "/cb_right_hand_state",
        }
        rates: dict[str, float | None] = {}
        for key, topic in topics.items():
            r = rate(topic) if rate else None
            rates[key] = round(r, 1) if r is not None else None
        sup = self.ctx.supervisor
        return {
            "transport": self.transport(),
            "inspire_port_fallback": self.inspire_port_fallback,
            "hands": {k: {"label": h.get("label", k), "serial": h.get("serial"),
                          "glove_dev_id": h.get("glove_dev_id"), "glove_serial": h.get("glove_serial"),
                          "arm_side": h.get("arm_side"), "calib_file": h.get("calib_file")}
                      for k, h in self._hands().items()},
            "calib": self.calib,
            "probe": self.last_probe,
            "last_start": self.last_start,
            "services": {n: sup.services[n].state.value for n in ("linker_driver", "glove_teleop", "hands_viz")
                         if n in sup.services},
            "topic_rates": rates,
            "topics": topics,
            "gloves": {h: {**(self.glove_status.get(h) or {}),
                           "age_s": round(time.monotonic() - self.glove_status_t[h], 1)
                           if h in self.glove_status_t else None,
                           "watching": h in self.online, "online": self.online.get(h)}
                       for h in self._hands()},
            "dropouts": self.dropouts[:10],
            "wizard": self.wizard,
            "gesture_list": gcalib.GESTURES,
        }

    def actions(self) -> dict:
        return {
            "glove.start": self.start_teleop,
            "glove.stop": self.stop_teleop,
            "glove.check_calib": self.check_calib,
            "glove.probe": self.probe,
            "glove.set_transport": self.set_transport,
            "glove.calibrate": self.calib_start,
            "glove.calib_retry": self.calib_retry,
            "glove.calib_redo": self.calib_redo,
            "glove.calib_confirm": self.calib_confirm,
            "glove.calib_abort": self.calib_abort,
            "glove.calib_gesture": self.calib_gesture,
        }


def _read_json(path: str) -> dict | None:
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def _sha256(path: Path) -> str:
    import hashlib

    return hashlib.sha256(path.read_bytes()).hexdigest()
