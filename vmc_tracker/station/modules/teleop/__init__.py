"""机械臂遥操控制与急停处理（STATION_DESIGN.md 第 9 节）。

启停命令发到 /slimevr/teleop_cmd（std_msgs/String：start / stop / home / reseed），由后端自己的
ROS 节点发，不再用 ros2 topic pub。
状态来自 vmc_receiver：/slimevr/teleop_state（transient_local，后启动也能拿到当前值）和
/slimevr/teleop_status（2 Hz JSON，含两臂对齐状态、对齐时刻、动捕和超速报警）。

注意 vmc_receiver 会把左臂实测转发到 /joint_states，所以「右臂反馈新鲜」要按关节名前缀
right_ 判断，不能只看 /joint_states 有没有数据。

断电 / 失联（ARM_LOST，9.3、9.4）。硬件急停直接断机械臂电源，arm_bridge 不知道，照样以 50 Hz
发 SDK 缓存的关节角（状态帧断了数值就冻住）。默认按两条判：
  某臂实测超过 lost_s 没来；控制器连续 ping_fail_count 次 ping 不通（只在控制器也断电时有效）。
「数值完全不变」默认关闭（freeze_detect=false）：臂静止时读数可以连续相同；收包抖动时
last_change 也会变老，会误报。若打开 freeze_detect，必须仍在收包（年龄 ≤ freeze_rx_s）
且数值不变超过 freeze_s 才算冻值。
软件分不清「急停断电」和「网线掉了」，都按 ARM_LOST：立即发 stop，arm.not_estopped = 假，
发事件 arm.lost。恢复由操作员点「恢复」（arm.recover），按顺序自动完成：
  等两臂实测恢复且稳定 → reseed（vmc_receiver 用实测角重接曲线）→ 两臂都重新对齐
  → 调 /arm_enable、/left/arm_enable 上使能 → 停在 STOP。绝不自动进 RUN。
先 reseed 再上使能：SDK 上使能时以当前实测角为目标，但 vmc_receiver 若还在发旧曲线点，
下一拍就会把目标覆盖回旧点，臂被猛拉过去。
"""

from __future__ import annotations

import asyncio
import json
import time
from collections import deque
from typing import Any

from station.core.registry import Context, Module, run_blocking

CMD_TOPIC = "/slimevr/teleop_cmd"
LINK_MAX_AGE_S = 0.5
SIDES = ("right", "left")
NAMES = {"right": "右臂", "left": "左臂"}
VMC_SIDE = {"right": "Right", "left": "Left"}


class TeleopModule(Module):
    name = "teleop"

    def __init__(self) -> None:
        self.mode: str | None = None
        self.mode_t: float | None = None
        self.status_msg: dict | None = None
        self.status_t: float | None = None
        self.last_rx: dict[str, float | None] = {"right": None, "left": None}
        self.last_pos: dict[str, tuple | None] = {"right": None, "left": None}
        self.last_change: dict[str, float | None] = {"right": None, "left": None}
        self.history: dict[str, deque] = {s: deque(maxlen=400) for s in SIDES}
        self.enabled: dict[str, bool | None] = {"right": None, "left": None}
        self.alarms: deque[dict] = deque(maxlen=30)
        self.ros_error = ""
        self.armed = False
        self.lost: dict | None = None
        self.lost_log: deque[dict] = deque(maxlen=20)
        self.ping_fails = 0
        self.ping_ok: bool | None = None
        self.recover: dict = {"state": "idle", "steps": [], "message": ""}
        self._task: asyncio.Task | None = None
        self._ping_task: asyncio.Task | None = None
        self._rec_task: asyncio.Task | None = None
        self._cancels: list = []

    async def start(self, ctx: Context) -> None:
        self.ctx = ctx
        self.cfg = ctx.config.get("teleop", {}) or {}
        self.param_keys = list((ctx.config.get("arm_params") or {}).keys()) or [
            "hw_speed_ratio", "hw_acc_ratio", "impedance_kp", "impedance_kd", "cmd_hz"]
        hooks = getattr(ctx.supervisor, "cmd_hooks", None) if ctx.supervisor else None
        if hooks is not None:
            hooks.setdefault("arm_stack", []).append(self._arm_launch_args)
        il = ctx.interlock
        il.register("arm.link_ok", self.name, "两臂实测关节角都在 0.5 s 内更新过", reason="还没收到")
        il.register("arm.seeded", self.name, "vmc_receiver 已与两臂实测对齐", reason="还没收到 teleop_status")
        il.register("arm.stopped", self.name, "机械臂处于 STOP / 等待对齐", initial=True)
        il.register("arm.not_estopped", self.name, "未处于急停 / 断电状态", initial=True)
        sub = ctx.registry.capability("ros.subscribe")
        if sub is None:
            self.ros_error = "ROS 不可用"
        else:
            try:
                self._cancels = [
                    sub("/slimevr/teleop_state", "std_msgs/msg/String", self._on_state, latched=True),
                    sub("/slimevr/teleop_status", "std_msgs/msg/String", self._on_status),
                    sub("/slimevr/mocap_alarm", "std_msgs/msg/String",
                        lambda m: self._on_alarm("mocap", m)),
                    sub("/slimevr/speed_alarm", "std_msgs/msg/String",
                        lambda m: self._on_alarm("speed", m)),
                    sub("/joint_states", "sensor_msgs/msg/JointState", self._on_joints,
                        in_ros_thread=True),
                    sub("/left/joint_states", "sensor_msgs/msg/JointState", self._on_joints,
                        in_ros_thread=True),
                    sub("/arm_enabled", "std_msgs/msg/Bool", lambda m: self._on_enabled("right", m), latched=True),
                    sub("/left/arm_enabled", "std_msgs/msg/Bool", lambda m: self._on_enabled("left", m), latched=True),
                ]
            except Exception as exc:
                self.ros_error = str(exc)
        ctx.bus.subscribe("ui.heartbeat_lost", self._on_heartbeat_lost)
        self._task = asyncio.ensure_future(self._loop())
        self._ping_task = asyncio.ensure_future(self._ping_loop())

    async def stop(self) -> None:
        for t in (self._task, self._ping_task, self._rec_task):
            if t:
                t.cancel()
        for cancel in self._cancels:
            try:
                cancel()
            except Exception:
                pass

    # ------------------------------------------------------------ ROS 回调
    def _on_state(self, msg: Any) -> None:
        self.mode = str(msg.data).strip().lower()
        self.mode_t = time.time()
        self.ctx.bus.publish("arm.mode", {"mode": self.mode}, source=self.name)

    def _on_status(self, msg: Any) -> None:
        try:
            self.status_msg = json.loads(msg.data)
            self.status_t = time.monotonic()
        except (ValueError, TypeError):
            return
        mode = self.status_msg.get("mode")
        if mode and mode != self.mode:
            self.mode = mode
            self.mode_t = time.time()

    def _on_alarm(self, kind: str, msg: Any) -> None:
        self.alarms.appendleft({"t": time.time(), "kind": kind, "text": str(msg.data)})
        self.ctx.bus.publish(f"arm.{kind}_alarm", {"text": str(msg.data)}, source=self.name)

    def _on_enabled(self, side: str, msg: Any) -> None:
        self.enabled[side] = bool(msg.data)

    def _on_joints(self, msg: Any) -> None:
        """ROS 线程里调用（几十到几百 Hz），只记时间和数值。"""
        if not msg.name:
            return
        first = msg.name[0]
        side = "right" if first.startswith("right_") else ("left" if first.startswith("left_") else None)
        if side is None:
            return
        now = time.monotonic()
        pos = tuple(round(float(p), 7) for n, p in zip(msg.name, msg.position) if "_hand_" not in n)
        self.last_rx[side] = now
        if pos != self.last_pos[side]:
            self.last_pos[side] = pos
            self.last_change[side] = now
        self.history[side].append((now, pos))

    # ------------------------------------------------------------ 监测与互锁
    async def _loop(self) -> None:
        while True:
            try:
                self._update_interlock()
                self._detect_lost()
            except Exception:
                pass
            await asyncio.sleep(0.1)

    async def _ping_loop(self) -> None:
        from station.modules.health import checks

        host = self.ctx.config.get("health.arm_controller", "")
        while True:
            await asyncio.sleep(1.0)
            if not host or not self._arm_stack_up():
                self.ping_fails = 0
                self.ping_ok = None
                continue
            ok = await run_blocking(checks.ping, host, 0.5)
            self.ping_ok = ok
            self.ping_fails = 0 if ok else self.ping_fails + 1

    def _arm_stack_up(self) -> bool:
        svc = self.ctx.supervisor.services.get("arm_stack")
        return bool(svc and svc.state.value in ("running", "unready", "orphan", "external"))

    def _ages(self) -> dict[str, float | None]:
        now = time.monotonic()
        return {side: (now - t) if t else None for side, t in self.last_rx.items()}

    def _frozen(self) -> dict[str, float | None]:
        now = time.monotonic()
        return {side: (now - t) if t else None for side, t in self.last_change.items()}

    def _status_fresh(self) -> dict | None:
        return self.status_msg if self.status_t and time.monotonic() - self.status_t < 2.0 else None

    def _update_interlock(self) -> None:
        il = self.ctx.interlock
        ages = self._ages()
        stale = [s for s, a in ages.items() if a is None or a > LINK_MAX_AGE_S]
        il.set("arm.link_ok", not stale,
               "；".join(f"{NAMES[s]}实测" + ("无数据" if ages[s] is None else f" {ages[s]:.1f} s 未更新")
                        for s in stale))
        st = self._status_fresh()
        if st is None:
            il.set("arm.seeded", False, "没有 /slimevr/teleop_status（vmc_receiver 没在运行或版本旧）")
        else:
            seeded = st.get("seeded") or {}
            missing = [s for s in ("Left", "Right") if not seeded.get(s)]
            il.set("arm.seeded", not missing,
                   f"{'/'.join(missing)} 还没与实测对齐" if missing else "")
        mode = self.mode or "unknown"
        il.set("arm.stopped", mode in ("stop", "unknown") or (st or {}).get("waiting", False),
               f"当前模式 {mode.upper()}")
        if self.lost is None:
            il.set("arm.not_estopped", True, "")
        else:
            il.set("arm.not_estopped", False, f"机械臂断电 / 失联（{self.lost['reason']}），点「恢复」")

    def lost_reasons(self) -> list[str]:
        """当前满足的 ARM_LOST 条件（空 = 正常）。"""
        lost_s = float(self.cfg.get("lost_s", 0.5))
        freeze_s = float(self.cfg.get("freeze_s", 1.0))
        freeze_rx_s = float(self.cfg.get("freeze_rx_s", 0.1))
        why = []
        ages, frozen = self._ages(), self._frozen()
        for s in SIDES:
            if ages[s] is None or ages[s] > lost_s:
                why.append(f"{NAMES[s]}实测 " + ("无数据" if ages[s] is None else f"{ages[s]:.1f} s 没来"))
            elif (self.cfg.get("freeze_detect", False)
                  and ages[s] <= freeze_rx_s
                  and frozen[s] is not None and frozen[s] > freeze_s):
                # 必须还在收包：只停更时 last_change 也会变老，不能当冻值。
                why.append(f"{NAMES[s]}实测仍在更新但 {frozen[s]:.1f} s 数值完全不变（状态帧断了？）")
        if self.ping_fails >= int(self.cfg.get("ping_fail_count", 3)):
            why.append(f"控制器连续 {self.ping_fails} 次 ping 不通")
        return why

    def _detect_lost(self) -> None:
        if not self._arm_stack_up():
            self.armed = False
            return
        why = self.lost_reasons()
        if not self.armed:
            # 两臂都正常过一次才开始判，免得 arm_stack 刚起来时误报。
            if not why:
                self.armed = True
            return
        if why and self.lost is None and self.recover["state"] != "running":
            self.lost = {"t": time.time(), "reason": "；".join(why), "mode_before": self.mode}
            self.lost_log.appendleft(dict(self.lost))
            try:
                self._publish("stop")
            except RuntimeError:
                pass
            self.ctx.bus.publish("arm.lost", dict(self.lost), source=self.name)

    async def _on_heartbeat_lost(self, ev: Any) -> None:
        if self.mode == "run":
            self._publish("stop")
            self.ctx.bus.publish("arm.auto_stop", {"reason": "控制面板心跳超时"}, source=self.name)

    # ------------------------------------------------------------ 恢复（9.4）
    def start_recover(self) -> dict:
        if self.lost is None:
            raise RuntimeError("没有处于断电 / 失联状态，不需要恢复")
        if self._rec_task and not self._rec_task.done():
            raise RuntimeError("正在恢复")
        self.recover = {"state": "running", "steps": [], "message": "", "t": time.time()}
        self._rec_task = asyncio.ensure_future(self._recover())
        return {"started": True}

    def _rstep(self, name: str, ok: bool | None, text: str) -> None:
        steps = [s for s in self.recover["steps"] if s["name"] != name]
        steps.append({"name": name, "ok": ok, "text": text, "t": time.time()})
        self.recover["steps"] = steps
        self.recover["message"] = text

    async def _recover(self) -> None:
        cfg = self.cfg
        timeout = float(cfg.get("recover_timeout_s", 30.0))
        try:
            self._publish("stop")
            # 1 等两臂实测恢复且稳定
            self._rstep("stable", None, "等两臂实测恢复并稳定")
            deadline = time.monotonic() + timeout
            while True:
                why = self.lost_reasons()
                motion = self._motion_deg(float(cfg.get("stable_window_s", 0.5)))
                limit = float(cfg.get("stable_max_deg", 0.5))
                if not why and motion is not None and motion < limit:
                    break
                if time.monotonic() > deadline:
                    raise RuntimeError("；".join(why) if why else
                                       f"实测还在动（{motion:.2f}° / {cfg.get('stable_window_s', 0.5)} s）")
                await asyncio.sleep(0.1)
            self._rstep("stable", True, f"两臂实测稳定（{motion:.2f}°）")
            # 2 reseed
            self._rstep("reseed", None, "vmc_receiver 用实测角重新对齐")
            t_req = time.time()
            self._publish("reseed")
            deadline = time.monotonic() + float(cfg.get("reseed_timeout_s", 5.0))
            while True:
                st = self._status_fresh() or {}
                seed_t = st.get("seed_t")
                if st and seed_t is None:
                    raise RuntimeError("vmc_receiver 版本旧，没有 seed_t（不支持 reseed），重启 arm_stack 后再试")
                if seed_t and all((seed_t.get(VMC_SIDE[s]) or 0) > t_req for s in SIDES) \
                        and all((st.get("seeded") or {}).get(VMC_SIDE[s]) for s in SIDES):
                    break
                if time.monotonic() > deadline:
                    raise RuntimeError("reseed 后两臂没有重新对齐")
                await asyncio.sleep(0.1)
            self._rstep("reseed", True, "两臂已对齐到实测角")
            # 3 上使能
            call = self.ctx.registry.capability("ros.call_service")
            if call is None:
                raise RuntimeError("ROS 不可用，调不了上使能服务")
            for side, srv in (cfg.get("enable_services") or {"right": "/arm_enable", "left": "/left/arm_enable"}).items():
                self._rstep(f"enable_{side}", None, f"{NAMES.get(side, side)}上使能（{srv}）")
                resp = await call(srv, "std_srvs/srv/SetBool", {"data": True}, 5.0)
                if not resp.success:
                    raise RuntimeError(f"{srv} 失败：{resp.message}")
                self._rstep(f"enable_{side}", True, f"{NAMES.get(side, side)}已上使能：{resp.message}")
            # 4 回到 STOP
            await asyncio.sleep(0.5)
            self._publish("stop")
            if self.lost_reasons():
                raise RuntimeError("上使能后实测又断了：" + "；".join(self.lost_reasons()))
            self._rstep("stop", True, "已恢复，停在 STOP。确认安全后再按 RUN")
            lost, self.lost = self.lost, None
            self.recover["state"] = "done"
            self.ctx.bus.publish("arm.recovered", {"lost": lost}, source=self.name)
        except asyncio.CancelledError:
            self.recover["state"] = "failed"
            self.recover["message"] = "已取消"
        except Exception as exc:
            self.recover["state"] = "failed"
            self.recover["message"] = f"恢复失败：{exc}"
            self.ctx.bus.publish("arm.recover_failed", {"error": str(exc)}, source=self.name)

    def _motion_deg(self, window_s: float) -> float | None:
        """两臂最近 window_s 内各关节的最大变化（度）。数据不够时 None。"""
        now = time.monotonic()
        worst = 0.0
        for s in SIDES:
            pts = [p for t, p in list(self.history[s]) if now - t <= window_s]
            if len(pts) < 5:
                return None
            n = min(len(p) for p in pts)
            for j in range(n):
                vals = [p[j] for p in pts]
                worst = max(worst, (max(vals) - min(vals)) * 57.29578)
        return worst

    def clear_lost(self) -> dict:
        """不做恢复流程直接清除 ARM_LOST（误报时用）。实测必须已经正常。"""
        why = self.lost_reasons()
        if why:
            raise RuntimeError("实测还不正常，不能清除：" + "；".join(why))
        if self.lost:
            self.ctx.bus.publish("arm.lost_cleared", {"lost": self.lost}, source=self.name)
        self.lost = None
        return {"cleared": True}

    # ------------------------------------------------------------ 动作
    def _publish(self, cmd: str) -> None:
        pub = self.ctx.registry.capability("ros.publish")
        if pub is None:
            raise RuntimeError("ROS 不可用，发不出命令")
        pub(CMD_TOPIC, "std_msgs/msg/String", {"data": cmd})

    def run(self) -> dict:
        self._publish("start")
        return {"sent": "start"}

    def stop_arm(self) -> dict:
        self._publish("stop")
        return {"sent": "stop"}

    def home(self) -> dict:
        self._publish("home")
        return {"sent": "home"}

    def reseed(self) -> dict:
        self._publish("reseed")
        return {"sent": "reseed"}

    async def stop_then_hold(self) -> dict:
        try:
            self._publish("stop")
        except RuntimeError as exc:
            return {"sent": None, "error": str(exc)}
        await asyncio.sleep(0.3)
        return {"sent": "stop"}

    # ------------------------------------------------------------ 参数面板（改了要重启 arm_stack）
    def _defaults(self) -> dict[str, str]:
        return {k: str(v) for k, v in (self.ctx.config.get("arm_params") or {}).items()}

    def _saved_params(self) -> dict[str, str]:
        st = dict(self.ctx.config.state.get("arm_params", {}) or {})
        out = self._defaults()
        out.update({k: str(v) for k, v in st.items() if k in out})
        return out

    def _arm_launch_args(self) -> list[str]:
        return [f"{k}:={v}" for k, v in self._saved_params().items()]

    def _pending_restart(self) -> bool:
        sup = self.ctx.supervisor
        if sup is None:
            return False
        svc = (sup.services or {}).get("arm_stack")
        if svc is None or getattr(svc.state, "value", None) not in ("starting", "running", "unready"):
            return False
        want = {f"{k}:={v}" for k, v in self._saved_params().items()}
        return not want.issubset(set(svc.cmd or []))

    def set_params(self, **kwargs: Any) -> dict:
        cur = self._saved_params()
        for k, v in kwargs.items():
            if k not in cur:
                raise ValueError(f"未知参数 {k}")
            cur[k] = str(v)
        self.ctx.config.set_state("arm_params", cur)
        return {"params": cur, "pending_restart": self._pending_restart()}

    def status(self) -> dict:
        st = self._status_fresh()
        ages, frozen = self._ages(), self._frozen()
        return {
            "mode": self.mode,
            "mode_t": self.mode_t,
            "status": st,
            "link_age_s": {k: (round(v, 3) if v is not None else None) for k, v in ages.items()},
            "frozen_s": {k: (round(v, 2) if v is not None else None) for k, v in frozen.items()},
            "lost_s": float(self.cfg.get("lost_s", 0.5)),
            "freeze_detect": bool(self.cfg.get("freeze_detect", False)),
            "freeze_s": float(self.cfg.get("freeze_s", 1.0)),
            "enabled": self.enabled,
            "ping_ok": self.ping_ok,
            "ping_fails": self.ping_fails,
            "lost": self.lost,
            "lost_log": list(self.lost_log)[:5],
            "lost_detect_armed": self.armed,
            "recover": self.recover,
            "alarms": list(self.alarms)[:10],
            "ros_error": self.ros_error,
            "params": self._saved_params(),
            "params_pending_restart": self._pending_restart(),
        }

    def actions(self) -> dict:
        return {
            "arm.run": self.run,
            "arm.stop": self.stop_arm,
            "arm.home": self.home,
            "arm.reseed": self.reseed,
            "arm.set_params": self.set_params,
            "arm.recover": self.start_recover,
            "arm.clear_lost": self.clear_lost,
            "arm.stop_then_hold": self.stop_then_hold,
        }
