"""SlimeVR 标定向导（STATION_DESIGN.md 7.3、7.7）。

完整标定（与官方上位机一致，只做两步 reset）：
  0 准备    机械臂强制 STOP；SlimeVR 配置检查通过；骨骼数据在
  1 Full reset      I 姿：5 s 摆姿 → 3 s 保持不动 → full_calibrate → 短确认后即可放下
  2 Mounting reset  T 姿：手臂抬平才开始保持计时 → mounting_calibrate → 短确认采样，
                    用两臂连线求 SlimeVR → base_link 的朝向修正
  3 完成            写标定记录，calib.validated = 真（绑定当前 SlimeVR Server 进程）
不做「标定是否真的生效」的静态 / 动态检查（归档见 docs/slimevr_calib_validation_archived.md）。

「仅验证」模式跳过 1、2，只做动态验证项（checks.py）；不清除已有结果，除非这次没通过。
某一步不通过时向导暂停，可以重做这一步（calib.retry）或结束（calib.abort）。

互锁：calib.not_running（向导运行中为假）、calib.validated（本次 Server 进程里两步 reset 已完成；
Server 重启、再做 Full / Mounting reset 都会让它失效；只校 yaw 不影响）。
"""

from __future__ import annotations

import asyncio
import json
import logging
import math
import time
from datetime import datetime
from pathlib import Path
from typing import Any, Callable

import numpy as np
import yaml

from station.core.registry import Context, Module
from station.modules.skeleton.geometry import angle_deg, heading_correction_deg, rot_z

from . import checks

log = logging.getLogger("station.calibration")
POSES_DIR = Path(__file__).resolve().parents[2] / "config" / "poses"
ARM_PARTS = ["LEFT_UPPER_ARM", "LEFT_LOWER_ARM", "RIGHT_UPPER_ARM", "RIGHT_LOWER_ARM"]


class Aborted(Exception):
    pass


class CalibrationModule(Module):
    name = "calibration"

    def __init__(self) -> None:
        self.wizard: dict[str, Any] = self._idle()
        self._task: asyncio.Task | None = None
        self._watch: asyncio.Task | None = None
        self._viz: asyncio.Task | None = None
        self._cmds: asyncio.Queue = asyncio.Queue()
        self.last_record: str | None = None

    @staticmethod
    def _idle() -> dict:
        return {"state": "idle", "mode": None, "step": None, "phase": None, "countdown": None,
                "title": "", "instructions": "", "message": "", "results": [], "calib_id": None,
                "steps": [], "t_start": None, "expected": None, "drift_deg": None,
                "max_drift_deg": None}

    # ------------------------------------------------------------ 生命周期
    async def start(self, ctx: Context) -> None:
        self.ctx = ctx
        self.cfg = ctx.config.get("calibration", {}) or {}
        self.pose = self._load_pose()
        il = ctx.interlock
        il.register("calib.validated", self.name, "本次 SlimeVR 两步 reset 已完成", reason="还没有标定")
        il.register("calib.not_running", self.name, "当前不在 SlimeVR 标定流程中", initial=True)
        ctx.bus.subscribe("slimevr.reset_seen", self._on_reset_seen)
        ctx.bus.subscribe("slimevr.reset_sent", self._on_reset_sent)
        self._watch = asyncio.ensure_future(self._watch_loop())
        self._viz = asyncio.ensure_future(self._viz_loop())

    async def stop(self) -> None:
        for t in (self._task, self._watch, self._viz):
            if t:
                t.cancel()

    async def _viz_loop(self) -> None:
        """向导运行时在机械臂两肩画期望方向（半透明白箭头，/station/calib/markers），结束后清掉。"""
        shown = False
        while True:
            await asyncio.sleep(0.2)
            try:
                expected = self.wizard.get("expected") if self.wizard["state"] in ("running", "paused") else None
                if expected or shown:
                    self._publish_expected(expected or {})
                    shown = bool(expected)
            except Exception:
                pass

    def _publish_expected(self, expected: dict) -> None:
        reg = self.ctx.registry
        pub, msg_cls, now = reg.capability("ros.publish"), reg.capability("ros.message"), reg.capability("ros.now")
        if not (pub and msg_cls and now):
            return
        Marker, MarkerArray = msg_cls("visualization_msgs/msg/Marker"), msg_cls("visualization_msgs/msg/MarkerArray")
        Point = msg_cls("geometry_msgs/msg/Point")
        shoulders = self.ctx.config.get("skeleton.robot_shoulders", {}) or {}
        clear = Marker(ns="calib_expected", action=Marker.DELETEALL)
        markers = [clear]
        stamp = now()
        for i, (part, vec) in enumerate(expected.items()):
            side = "left" if part.startswith("LEFT") else "right"
            if side not in shoulders:
                continue
            s = np.asarray(shoulders[side], dtype=float)
            length = 0.28 if "UPPER" in part else 0.59
            e = s + length * np.asarray(vec, dtype=float)
            m = Marker(ns="calib_expected", id=i + 1, type=Marker.ARROW, action=Marker.ADD)
            m.header.frame_id = "base_link"
            m.header.stamp = stamp
            m.scale.x, m.scale.y, m.scale.z = 0.02, 0.04, 0.05
            m.color.r = m.color.g = m.color.b = 1.0
            m.color.a = 0.35
            m.points = [Point(x=float(s[0]), y=float(s[1]), z=float(s[2])),
                        Point(x=float(e[0]), y=float(e[1]), z=float(e[2]))]
            markers.append(m)
        pub("/station/calib/markers", "visualization_msgs/msg/MarkerArray", MarkerArray(markers=markers))

    def _load_pose(self) -> dict:
        name = self.cfg.get("pose_file", "slimevr_tpose_up.yaml")
        path = Path(name) if Path(name).is_absolute() else POSES_DIR / name
        with path.open(encoding="utf-8") as f:
            return yaml.safe_load(f) or {}

    # ------------------------------------------------------------ 验证结果的持久化
    def _saved(self) -> dict:
        return dict(self.ctx.config.state.get("calibration", {}) or {})

    def _save(self, **kw: Any) -> None:
        st = self._saved()
        st.update(kw)
        self.ctx.config.set_state("calibration", st)

    def invalidate(self, why: str) -> None:
        if self._saved().get("validated"):
            self.ctx.bus.publish("calibration.invalidated", {"why": why}, source=self.name)
        self._save(validated=False, invalid_reason=why)
        self.ctx.interlock.set("calib.validated", False, why)

    async def _session(self) -> dict | None:
        fn = self.ctx.registry.capability("slimevr.server_session")
        return await fn() if fn else None

    async def _watch_loop(self) -> None:
        while True:
            try:
                await self._refresh_validity()
            except Exception:
                log.exception("检查标定有效性出错")
            await asyncio.sleep(2.0)

    async def _refresh_validity(self) -> None:
        st = self._saved()
        il = self.ctx.interlock
        if not st.get("validated"):
            il.set("calib.validated", False, st.get("invalid_reason") or "还没有标定")
            return
        cur = await self._session()
        if cur is None:
            il.set("calib.validated", False, "SlimeVR Server 没在运行")
            return
        if cur != st.get("session"):
            self.invalidate("SlimeVR Server 重启过，上次的标定已失效")
            return
        il.set("calib.validated", True, "")

    def _on_reset_seen(self, ev: Any) -> None:
        d = ev.data
        if d.get("status") == "finished" and d.get("type") in ("full", "mounting") and self.wizard["state"] != "running":
            self.invalidate(f"在 SlimeVR 里做了 {d['type']} reset，需要重新标定")

    def _on_reset_sent(self, ev: Any) -> None:
        if ev.data.get("kind") in ("full", "mounting", "mounting_clear") and ev.source != self.name \
                and self.wizard["state"] != "running":
            self.invalidate(f"发了 {ev.data['kind']} reset，需要重新标定")

    # ------------------------------------------------------------ 动作
    def start_wizard(self, mode: str = "full") -> dict:
        if mode not in ("full", "verify_only"):
            raise ValueError("mode 只能是 full（两步 reset）或 verify_only（仅验证）")
        if self._task and not self._task.done():
            raise RuntimeError("标定向导已经在运行")
        self._cmds = asyncio.Queue()
        self._task = asyncio.ensure_future(self._run(mode))
        return {"started": mode}

    def retry(self) -> dict:
        if self.wizard["state"] != "paused":
            raise RuntimeError("向导没有停在失败的步骤上")
        self._cmds.put_nowait("retry")
        return {"ok": True}

    def abort(self) -> dict:
        if self._task and not self._task.done():
            self._cmds.put_nowait("abort")
            if self.wizard["state"] != "paused":
                self._task.cancel()
        return {"ok": True}

    async def reset_yaw(self) -> dict:
        """运行中只校 yaw（面朝前站好）。不清除验证结果，要求机械臂 STOP（互锁）。"""
        res = await self.ctx.registry.call("slimevr.reset", kind="yaw")
        return res

    # ------------------------------------------------------------ 向导主流程
    def _set(self, **kw: Any) -> None:
        self.wizard.update(kw)

    def _event(self, kind: str, **data: Any) -> None:
        self.ctx.bus.publish(f"calibration.{kind}", data, source=self.name)

    async def _run(self, mode: str) -> None:
        il = self.ctx.interlock
        calib_id = "slimevr_" + datetime.now().strftime("%Y%m%d_%H%M%S")
        if mode == "full":
            steps = ["prepare", "full_reset", "mounting_reset", "finish"]
        else:
            steps = ["prepare"] + [i["id"] for i in self.pose["dynamic"]["items"]] + ["finish"]
        self.wizard = self._idle()
        self._set(state="running", mode=mode, calib_id=calib_id, steps=steps, t_start=time.time())
        record: dict[str, Any] = {"calib_id": calib_id, "mode": mode,
                                  "slimevr_reset_mode": self.pose.get("reset_mode"),
                                  "steps": [], "checks": [], "validated": False, "skeleton_snapshot": {}}
        il.set("calib.not_running", False, "SlimeVR 标定向导运行中")
        self._event("started", mode=mode, calib_id=calib_id)
        ok = aborted = False
        try:
            await self._prepare(record)
            if mode == "full":
                await self._with_retry(lambda: self._full_reset(record))
                await self._with_retry(lambda: self._mounting_reset(record))
            else:
                samples: list[dict] = []
                for item in self.pose["dynamic"]["items"]:
                    await self._with_retry(lambda item=item: self._dynamic(item, samples, record))
            ok = True
        except (Aborted, asyncio.CancelledError):
            aborted = True
            self._set(message="已中止")
        except Exception as exc:
            log.exception("标定向导出错")
            self._set(message=f"出错：{exc}")
        finally:
            record["validated"] = ok
            record["aborted"] = aborted
            record["t_end"] = time.time()
            session = await self._session()
            record["server_session"] = session
            resets_done = any(s["name"] in ("full_reset", "mounting_reset") for s in record["steps"])
            failed_checks = any(not c["pass"] for c in record["checks"])
            path = self._write_record(record)
            if ok:
                self._save(validated=True, calib_id=calib_id, session=session, t=time.time(), invalid_reason="")
                done_msg = (f"两步 reset 完成，记录 {path}" if mode == "full"
                            else f"验证全部通过，记录 {path}")
                self._set(state="done", step="finish", phase=None, countdown=None, expected=None,
                          title="标定完成", instructions="", message=done_msg)
            else:
                # 做过 reset 或者验证项没通过，旧结果就不能再信；只是中途中止的「仅验证」保留旧结果。
                if resets_done or failed_checks or mode == "full":
                    self.invalidate(f"标定 {calib_id} 没有完成" + ("（中止）" if aborted else ""))
                self._set(state="aborted" if aborted else "failed", phase=None, countdown=None, expected=None)
            il.set("calib.not_running", True, "")
            await self._refresh_validity()
            self._event("finished", ok=ok, calib_id=calib_id, record=path)

    async def _with_retry(self, fn) -> None:
        while True:
            passed = await fn()
            if passed:
                return
            self._set(state="paused", phase="result", countdown=None)
            cmd = await self._cmds.get()
            if cmd == "abort":
                raise Aborted()
            self._set(state="running")

    async def _prepare(self, record: dict) -> None:
        self._set(step="prepare", phase="wait", title="准备", instructions="追踪器上电后静置，佩戴好。",
                  message="机械臂切到 STOP，检查 SlimeVR 配置和骨骼数据")
        try:
            await self.ctx.registry.call("arm.stop")
        except Exception as exc:
            record["steps"].append({"name": "arm_stop", "error": str(exc)})
        cfg = await self.ctx.registry.call("slimevr.check_config")
        bad = [i["name"] for i in cfg.get("items", []) if not i["ok"]]
        if bad:
            raise RuntimeError(f"SlimeVR 配置不对：{', '.join(bad)}")
        for _ in range(50):
            snap = self._snapshot()
            if snap["fresh"] and all(p in snap["bones"] for p in ARM_PARTS + ["CHEST"]):
                break
            await asyncio.sleep(0.1)
        else:
            raise RuntimeError("没有 SlimeVR 骨骼数据（skeleton 没连上 21110，或胸口 / 双臂追踪器没分配）")
        for _ in range(30):
            if self.ctx.interlock.get("arm.stopped"):
                break
            await asyncio.sleep(0.1)
        else:
            raise RuntimeError("机械臂没有切到 STOP")
        record["steps"].append({"name": "prepare", "t": time.time()})

    # ---------------------------------------------------------------- 采样
    def _snapshot(self) -> dict:
        fn = self.ctx.registry.capability("skeleton.snapshot")
        if fn is None:
            raise RuntimeError("skeleton 模块不可用")
        return fn()

    def _sample(self) -> dict | None:
        snap = self._snapshot()
        if not snap["fresh"]:
            return None
        bones = snap["bones"]
        frame = self.ctx.registry.capability("skeleton.frame")()
        rel = {}
        for p in ARM_PARTS:
            v = frame.chest_relative(bones, p)
            if v is not None:
                rel[p] = v
        hd = snap.get("human_dirs") or {}
        recv = {side: {"u": np.asarray(d["u"]), "f": np.asarray(d["f"])}
                for side, d in (hd.get("sides") or {}).items()}
        return {"t": time.monotonic(), "dirs": {p: b["dir"] for p, b in bones.items()},
                "rot": {p: b["rot"] for p, b in bones.items()}, "rel": rel, "recv": recv}

    async def _pose_countdown(self, seconds: float) -> None:
        """摆姿势时间：只倒计时，不检测。"""
        end = time.monotonic() + seconds
        while (left := end - time.monotonic()) > 0:
            self._set(phase="prepare", countdown=math.ceil(left), drift_deg=None)
            if not self._snapshot()["fresh"]:
                raise RuntimeError("SlimeVR 骨骼数据中断")
            await asyncio.sleep(0.05)

    async def _get_ready(self, gate: Callable[[dict], str | None] | None = None) -> dict | None:
        """先给 prepare_s 摆好姿势，再要求连续 hold_s 内骨骼方向偏离起点都不超过 max_drift_deg。

        动了只把保持计时清零重来，不算失败；timeout_s 内一直没保持住才返回 None。
        用「偏离起点的角度」而不是逐帧角速度：SolarXR 的帧经常成批到达，两帧间隔只有几毫秒，
        噪声除以这么小的间隔会变成很大的角速度。
        gate(方向) 返回非空字符串表示姿势不对（例如 T 姿手臂没抬平），这时也清零重来，并显示原因。
        """
        st = self.pose["stillness"]
        parts = list(st.get("parts", ARM_PARTS))
        limit = float(st.get("max_drift_deg", 8.0))
        self._set(max_drift_deg=limit)
        await self._pose_countdown(float(st.get("prepare_s", 5.0)))
        deadline = time.monotonic() + float(st.get("timeout_s", 60.0))
        restarts = 0
        while time.monotonic() < deadline:
            ref = checks.mean_dirs(await self._collect(0.2), parts)
            bad = gate(ref) if gate else None
            if bad:
                self._set(phase="hold", countdown=None, drift_deg=None, message=bad)
                await asyncio.sleep(0.1)
                continue
            end = time.monotonic() + float(st.get("hold_s", 3.0))
            worst, why = 0.0, ""
            while (left := end - time.monotonic()) > 0:
                snap = self._snapshot()
                if not snap["fresh"]:
                    raise RuntimeError("SlimeVR 骨骼数据中断")
                bones = snap["bones"]
                drift = max((angle_deg(ref[p], bones[p]["dir"]) for p in ref if p in bones), default=0.0)
                worst = max(worst, drift)
                self._set(phase="hold", countdown=math.ceil(left), drift_deg=round(drift, 1))
                if drift > limit:
                    why = f"动了（偏了 {worst:.0f}°，超过 {limit:.0f}°），保持不动，重新计时"
                    break
                bad = gate({p: bones[p]["dir"] for p in ref if p in bones}) if gate else None
                if bad:
                    why = bad
                    break
                await asyncio.sleep(0.05)
            if not why:
                self._set(countdown=0, drift_deg=None)
                return {"max_drift_deg": round(worst, 1), "restarts": restarts}
            restarts += 1
            self._set(message=why)
        self._set(countdown=None, drift_deg=None)
        return None

    async def _confirm(self, p: dict) -> list[dict]:
        """reset 发出后短暂停一下再采样（Mounting 后用来求朝向修正）。不做姿势对错判定。"""
        self._set(phase="confirm", countdown=None, drift_deg=None,
                  message="继续保持，不要动（听到长音再放下）")
        await asyncio.sleep(float(p.get("settle_s", 0.3)))
        return await self._collect(float(p.get("confirm_s", 0.6)))

    def _not_still_message(self) -> str:
        st = self.pose["stillness"]
        return (f"{st.get('timeout_s', 60):.0f} s 内没能连续 {st.get('hold_s', 3):.0f} s 保持不动"
                f"（允许偏 {st.get('max_drift_deg', 8):.0f}°），没有发 reset。摆好后点「重做这一步」")

    async def _send_reset(self, kind: str) -> None:
        await self.ctx.registry.call("slimevr.reset", kind=kind)

    # ---------------------------------------------------------------- 1 Full reset
    async def _full_reset(self, record: dict) -> bool:
        p = self.pose["full_reset"]
        self._set(step="full_reset", title=p["title"], instructions=p["instructions"], message="",
                  expected=None)
        ready = await self._get_ready()
        if ready is None:
            self._set(message=self._not_still_message())
            return False
        await self._send_reset("full")
        t = time.time()
        post = await self._confirm(p)
        dirs = checks.mean_dirs(post, ARM_PARTS)
        record["steps"].append({"name": "full_reset", "t": t, "still_ok": True, **ready,
                                "confirm_samples": len(post), "post_dirs": _dirs_json(dirs)})
        record["skeleton_snapshot"]["i_pose"] = _dirs_json(dirs)
        self._set(phase="result", message="Full reset 已发送")
        self._event("step", step="full_reset", passed=True)
        return True

    # ---------------------------------------------------------------- 2 Mounting reset
    async def _mounting_reset(self, record: dict) -> bool:
        """Mounting reset 幂等；做完后按 T 姿两臂连线修正火柴人朝向，不做姿势对错判定。"""
        p = self.pose["mounting_reset"]
        self._set(step="mounting_reset", title=p["title"], instructions=p["instructions"], message="",
                  expected=None)
        gate_elev = float(p.get("pose_gate_max_elevation_deg", 25.0))
        ready = await self._get_ready(gate=lambda d: checks.elevation_gate(d, gate_elev))
        if ready is None:
            self._set(message=self._not_still_message())
            return False
        before = checks.mean_dirs(await self._collect(0.3), ARM_PARTS)
        await self._send_reset("mounting")
        t = time.time()
        post = await self._confirm(p)
        after = checks.mean_dirs(post, ARM_PARTS)
        change = checks.arm_change_deg(before, after)
        yaw_fix = None
        if p.get("heading_from_tpose", True) and "LEFT_UPPER_ARM" in after and "RIGHT_UPPER_ARM" in after:
            yaw_fix = heading_correction_deg(after["LEFT_UPPER_ARM"], after["RIGHT_UPPER_ARM"])
            if yaw_fix is not None:
                frame = self.ctx.registry.capability("skeleton.frame")()
                new_yaw = (frame.yaw_deg + yaw_fix + 180.0) % 360.0 - 180.0
                await self.ctx.registry.call("skeleton.set_yaw", yaw_deg=new_yaw)
                r = rot_z(math.radians(yaw_fix))
                after = {k: r @ v for k, v in after.items()}
        record["steps"].append({"name": "mounting_reset", "t": t, "change_deg": round(change, 1), **ready,
                                "confirm_samples": len(post),
                                "heading_fix_deg": None if yaw_fix is None else round(yaw_fix, 1),
                                "pre_dirs": _dirs_json(before), "post_dirs": _dirs_json(after)})
        record["skeleton_snapshot"]["t_pose"] = _dirs_json(after)
        msg = "Mounting reset 已发送"
        if yaw_fix is not None:
            msg += f"，朝向修正 {yaw_fix:+.1f}°"
        self._set(phase="result", message=msg)
        self._event("step", step="mounting_reset", passed=True)
        return True

    # ---------------------------------------------------------------- 3 动态验证
    async def _collect(self, seconds: float) -> list[dict]:
        out = []
        end = time.monotonic() + seconds
        last_t = None
        while time.monotonic() < end:
            s = self._sample()
            if s is not None and s["t"] != last_t:
                out.append(s)
                last_t = s["t"]
            await asyncio.sleep(1.0 / 40)
        return out

    async def _dynamic(self, item: dict, samples: list[dict], record: dict) -> bool:
        kind = item["kind"]
        self._set(step=item["id"], title=item["title"], instructions=item["instructions"], message="",
                  expected=self._expected_for(kind))
        if kind == "compare":
            res = checks.compare(samples, item)
            if not item.get("required", True):
                for r in res:
                    if r["err_deg"] is None:
                        r["pass"] = True
                        r["detail"] += "（未要求）"
            return self._report(res, record, "SlimeVR 骨架和 vmc_receiver 理解的方向不一致：是接收器换算问题，不是标定问题")
        await self._pose_countdown(float(self.pose["dynamic"].get("prepare_s", 5.0)))
        self._set(phase="capture", countdown=None, message="采集中，按提示做动作")
        cap = await self._collect(float(item["capture_s"]))
        samples.extend(cap)
        res = checks.EVALUATORS[kind](cap, item)
        return self._report(res, record, "")

    @staticmethod
    def _expected_for(kind: str) -> dict | None:
        if kind in ("forward_raise", "elbow_flex", "forearm_twist"):
            return {"LEFT_UPPER_ARM": [1, 0, 0], "RIGHT_UPPER_ARM": [1, 0, 0]}
        return None

    def _report(self, res: list[dict], record: dict, fail_hint: str) -> bool:
        step = self.wizard["step"]
        for r in res:
            r["step"] = step
            r["t"] = time.time()
        self.wizard["results"] = [r for r in self.wizard["results"] if r.get("step") != step] + res
        record["checks"] = [c for c in record["checks"] if c.get("step") != step] + res
        passed = all(r["pass"] for r in res)
        self._set(phase="result",
                  message="通过" if passed else (fail_hint or "没通过：" + "；".join(
                      f"{r['id']} {r['detail'] or ''}".strip() for r in res if not r["pass"])))
        self._event("step", step=step, passed=passed)
        return passed

    def _write_record(self, record: dict) -> str:
        d = Path(self.ctx.config.get("paths.data", "station/data")) / "calibrations"
        d.mkdir(parents=True, exist_ok=True)
        path = d / f"{record['calib_id']}.json"
        path.write_text(json.dumps(record, ensure_ascii=False, indent=2, default=_jsonable), encoding="utf-8")
        self.last_record = str(path)
        return str(path)

    # ------------------------------------------------------------ 状态
    def status(self) -> dict:
        st = self._saved()
        return {"wizard": json.loads(json.dumps(self.wizard, default=_jsonable)),
                "validated": bool(st.get("validated")) and self.ctx.interlock.get("calib.validated"),
                "calib_id": st.get("calib_id"), "validated_t": st.get("t"),
                "invalid_reason": st.get("invalid_reason", ""), "last_record": self.last_record,
                "pose_file": self.cfg.get("pose_file", "slimevr_tpose_up.yaml"),
                "items": [{"id": i["id"], "title": i["title"]} for i in self.pose["dynamic"]["items"]]}

    def actions(self) -> dict:
        return {"calib.start": self.start_wizard, "calib.retry": self.retry, "calib.abort": self.abort,
                "calib.reset_yaw": self.reset_yaw}


def _dirs_json(dirs: dict) -> dict:
    return {k: [round(float(x), 4) for x in v] for k, v in dirs.items()}


def _jsonable(v: Any) -> Any:
    if isinstance(v, np.ndarray):
        return [round(float(x), 4) for x in v.ravel()]
    if isinstance(v, (np.floating, np.integer)):
        return v.item()
    if isinstance(v, np.bool_):
        return bool(v)
    return str(v)
