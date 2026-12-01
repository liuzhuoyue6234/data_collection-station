"""按演示录制（STATION_DESIGN.md 第 11、12 节）。

流程：选预设 / 调勾选 → 填任务名、操作员、场景、备注 → 预检（话题频率、码率、磁盘）→ 开始
      → 录制中实时看各话题频率和断档 → 结束 → 标注 成功 / 失败 / 丢弃 → 写 episode.json → 自动质检。

- 录包是子进程 ros2 bag record（MCAP + zstd_small，按大小分文件），独立会话，结束时发 SIGINT 让它收尾。
- 每段一个目录 <recorder.root>/<任务>/<YYYYmmdd_HHMMSS>/：*.mcap、metadata.yaml、episode.json。
  丢弃的整个目录移到 <root>/_discarded/<任务>/，不删。
- 只有磁盘不够（外置盘没挂载、剩余空间按实测码率不够录 min_free_minutes）才拒绝开始，其余问题只警告
  （2026-11-13 决定）。录制和机械臂 RUN / STOP 不联动；机械臂断电 / 失联时自动结束并标记中断。
- 频率和码率用 ros_gateway 的 raw 订阅统计；录制自己临时加的统计（图像、点云）空闲一段时间后释放。
"""

from __future__ import annotations

import asyncio
import json
import logging
import os
import shutil
import signal
import sys
import time
from collections import deque
from datetime import datetime
from pathlib import Path
from typing import Any

from station.core import resources
from station.core.registry import Context, Module, run_blocking

from . import episode as ep
from .selection import disk_estimate, load_profiles, resolve_selection, topic_state

log = logging.getLogger("station.recorder")

LABELS = {"success": "成功", "fail": "失败", "discard": "丢弃"}
# 录制期间记进 episode.json 的事件。
EVENT_TYPES = ("glove.dropout", "glove.recovered", "arm.lost", "arm.recovered", "arm.mode", "arm.auto_stop",
               "arm.mocap_alarm", "arm.speed_alarm", "calibration.invalidated", "service.exited",
               "sensor.rate_low", "slimevr.reset_sent", "slimevr.reset_seen")


class RecorderModule(Module):
    name = "recorder"

    def __init__(self) -> None:
        self.state = "idle"            # idle / starting / recording / stopping / labeling
        self.message = ""
        self.cur: dict[str, Any] | None = None
        self.last_precheck: dict | None = None
        self.last_episode: dict | None = None
        self.live: dict[str, dict] = {}
        self.qa_jobs: dict[str, str] = {}
        self.analyze_jobs: dict[str, dict] = {}
        self.log: deque[str] = deque(maxlen=300)
        self._proc: asyncio.subprocess.Process | None = None
        self._sid: int | None = None
        self._log_file = None
        self._owned: dict[str, float] = {}       # 录制自己加的统计：话题 → 开始统计的时刻
        self._idle_since = time.monotonic()
        self._tasks: list[asyncio.Task] = []
        self._unsub = None
        self._op = asyncio.Lock()
        self.episodes: list[dict] = []
        self._episodes_t = 0.0

    # ------------------------------------------------------------ 生命周期
    async def start(self, ctx: Context) -> None:
        self.ctx = ctx
        self.cfg = ctx.config.get("recorder", {}) or {}
        self.profiles = load_profiles()
        ctx.interlock.register("rec.not_recording", self.name, "当前没有在录制", initial=True)
        self._unsub = ctx.bus.subscribe("*", self._on_event)
        self._tasks = [asyncio.ensure_future(self._loop())]

    async def stop(self) -> None:
        if self.state == "recording":
            try:
                await self.stop_rec(reason="后端退出", interrupted=True)
            except Exception:
                log.exception("后端退出时结束录制出错")
        if self.state == "labeling" and self.cur:
            self._write_current()
        for t in self._tasks:
            t.cancel()
        if self._unsub:
            self._unsub()
        self._release(all_=True)

    # ------------------------------------------------------------ 配置与勾选
    def _root(self) -> Path:
        return Path(self.cfg.get("root") or Path(self.ctx.config.get("paths.data", "station/data")) / "episodes")

    def _saved(self) -> dict:
        return dict(self.ctx.config.state.get("recorder", {}) or {})

    def _save(self, **kw: Any) -> None:
        st = self._saved()
        st.update(kw)
        self.ctx.config.set_state("recorder", st)

    def _selection(self) -> dict:
        st = self._saved()
        name = st.get("profile") or self.cfg.get("default_profile", "showcase")
        prof = self.profiles.get(name) or next(iter(self.profiles.values()), {"streams": [], "topics": []})
        return {"profile": name,
                "streams": list(st["streams"]) if "streams" in st else list(prof["streams"]),
                "topics": list(st["topics"]) if "topics" in st else list(prof["topics"]),
                "extra_topics": list(st.get("extra_topics") or [])}

    def _catalog(self) -> dict:
        fn = self.ctx.registry.capability("sensors.catalog")
        return fn() if fn else {}

    def _resolved(self) -> dict:
        sel = self._selection()
        return {**resolve_selection(self._catalog(), sel["streams"], sel["topics"]), "profile": sel["profile"]}

    def _require_idle(self) -> None:
        if self.state not in ("idle",):
            raise RuntimeError({"recording": "正在录制，先结束", "labeling": "上一段还没标注",
                                "starting": "正在开始录制", "stopping": "正在结束录制"}.get(self.state, self.state))

    def set_profile(self, profile: str) -> dict:
        self._require_idle()
        if profile not in self.profiles:
            raise ValueError(f"没有录制预设 {profile}（可选：{', '.join(self.profiles)}）")
        p = self.profiles[profile]
        self._save(profile=profile, streams=list(p["streams"]), topics=list(p["topics"]))
        return self._selection()

    def set_stream(self, stream: str, record: bool) -> dict:
        self._require_idle()
        sid, _, name = stream.partition(".")
        if name not in ((self._catalog().get(sid) or {}).get("streams") or {}):
            raise ValueError(f"没有数据流 {stream}")
        sel = self._selection()
        streams = [s for s in sel["streams"] if s != stream] + ([stream] if record else [])
        self._save(profile=sel["profile"], streams=streams, topics=sel["topics"])
        return self._selection()

    def set_topic(self, topic: str, record: bool) -> dict:
        self._require_idle()
        topic = (topic or "").strip()
        if not topic.startswith("/"):
            raise ValueError("话题名要以 / 开头")
        sel = self._selection()
        topics = [t for t in sel["topics"] if t != topic] + ([topic] if record else [])
        known = {t for p in self.profiles.values() for t in p["topics"]}
        extra = sel["extra_topics"] + ([topic] if record and topic not in known and topic not in sel["extra_topics"] else [])
        self._save(profile=sel["profile"], streams=sel["streams"], topics=topics, extra_topics=extra)
        return self._selection()

    # ------------------------------------------------------------ 统计（ros_gateway）
    def _cap(self, name: str):
        return self.ctx.registry.capability(name)

    def _watch(self, topics: list[str]) -> float:
        """确保这些话题在统计，返回其中最晚开始统计的时刻（monotonic）。"""
        watching, rate = self._cap("ros.watching"), self._cap("ros.topic_rate")
        latest = 0.0
        for t in topics:
            if t not in self._owned and watching and not watching(t):
                self._owned[t] = time.monotonic()
            if rate:
                rate(t)
            latest = max(latest, self._owned.get(t, 0.0))
        return latest

    def _release(self, all_: bool = False) -> None:
        """释放录制自己加的统计。空闲时只留当前勾选里的（预检刚看过，开始录制时不用重新等）。"""
        unwatch = self._cap("ros.unwatch")
        if not unwatch:
            return
        keep = set() if all_ else set(self._resolved()["topics"])
        for t in list(self._owned):
            if t not in keep:
                unwatch(t)
                self._owned.pop(t, None)

    def _topic_rows(self, topics: list[str], expected: dict[str, float]) -> list[dict]:
        rate, bw, pubs = self._cap("ros.topic_rate"), self._cap("ros.topic_bw"), self._cap("ros.publishers")
        low = float(self.ctx.config.get("health.rate_low_ratio", 0.6))
        rows = []
        for t in topics:
            r = rate(t) if rate else None
            b = bw(t) if bw else None
            n = pubs(t) if pubs else 0
            rows.append({"topic": t, "rate": None if r is None else round(r, 1),
                         "bw_kbs": None if b is None else round(b / 1e3, 1), "publishers": n,
                         "expected_hz": expected.get(t), "state": topic_state(r, n, expected.get(t), low)})
        return rows

    # ------------------------------------------------------------ 存储
    def storage(self) -> dict:
        root = self._root()
        mount = self.cfg.get("require_mount")
        out: dict[str, Any] = {"root": str(root), "mount": mount, "ok": False, "reason": "", "free_bytes": None}
        if mount and not os.path.ismount(mount):
            out["reason"] = f"{mount} 没有挂载（外置盘没插，或者没挂载）"
            return out
        try:
            root.mkdir(parents=True, exist_ok=True)
            out["free_bytes"] = shutil.disk_usage(root).free
        except OSError as exc:
            out["reason"] = f"数据目录 {root} 不可用：{exc}"
            return out
        if not os.access(root, os.W_OK):
            out["reason"] = f"数据目录 {root} 没有写权限"
            return out
        out["ok"] = True
        return out

    # ------------------------------------------------------------ 预检
    async def precheck(self, wait: bool = True) -> dict:
        sel = self._resolved()
        topics = sel["topics"]
        latest = self._watch(topics)
        probe = float(self.cfg.get("probe_s", 4.0))
        if wait and latest:
            left = latest + probe - time.monotonic()
            if left > 0:
                self.message = f"预检：统计话题频率 {left:.0f} s"
                await asyncio.sleep(left)
        rows = self._topic_rows(topics, sel["expected_hz"])
        total_bw = sum((r["bw_kbs"] or 0.0) * 1e3 for r in rows)
        store = await run_blocking(self.storage)
        disk = disk_estimate(store["free_bytes"] or 0, total_bw, float(self.cfg.get("reserve_gb", 5.0)),
                             float(self.cfg.get("min_free_minutes", 10.0)))
        block = ""
        if not store["ok"]:
            block = store["reason"]
        elif not disk["ok"]:
            block = (f"磁盘不够：剩余 {disk['free_gb']} GB，按当前 {disk['mb_per_min']} MB/min "
                     f"只够录 {disk['minutes_left']} 分钟（要求至少 {disk['min_minutes']:.0f} 分钟，另留 {disk['reserve_gb']:.0f} GB）")
        warnings = []
        bad = [r for r in rows if r["state"] in ("missing", "low")]
        for r in bad:
            warnings.append(f"{r['topic']} " + ("没有发布者" if r["state"] == "missing"
                                                else f"{r['rate']} Hz，低于期望 {r['expected_hz']:g} Hz"))
        for s in sel["skipped"]:
            warnings.append(f"跳过 {s['stream']}：{s['reason']}")
        calib = self._calib_summary()
        if not calib["slimevr"].get("validated"):
            warnings.append("SlimeVR 标定没有验证通过")
        gfail = [h for h, c in (self._mod_status("glove").get("calib") or {}).items() if c.get("level") == "error"]
        if gfail:
            warnings.append(f"手套标定文件检查没通过：{', '.join(gfail)}")
        self.last_precheck = {"t": time.time(), "ok": not block, "block_reason": block, "warnings": warnings,
                              "profile": sel["profile"], "topics": rows, "skipped": sel["skipped"],
                              "storage": {k: v for k, v in store.items() if k != "free_bytes"}, "disk": disk,
                              "summary": {s: sum(1 for r in rows if r["state"] == s)
                                          for s in ("ok", "low", "quiet", "missing")}}
        if self.state == "idle":
            self.message = ""
        return self.last_precheck

    # ------------------------------------------------------------ 开始
    async def start_rec(self, task: str, operator: str = "", scene: str = "", notes: str = "") -> dict:
        async with self._op:
            self._require_idle()
            name = ep.safe_name(task)
            if not name:
                raise ValueError("任务名不能为空")
            self.state, self.message = "starting", "预检中"
            try:
                return await self._start(task.strip(), name, operator.strip(), scene.strip(), notes)
            except BaseException:
                if self.state == "starting":
                    self.state = "idle"
                raise

    async def _start(self, task: str, name: str, operator: str, scene: str, notes: str) -> dict:
        self._save(meta={"task": task, "operator": operator, "scene": scene})
        pc = await self.precheck()
        if not pc["ok"]:
            self.message = pc["block_reason"]
            raise RuntimeError(f"不能开始录制：{pc['block_reason']}")
        sel = self._resolved()
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        bag_dir = self._root() / name / stamp
        n = 1
        while bag_dir.exists():
            bag_dir = self._root() / name / f"{stamp}_{n}"
            n += 1
        bag_dir.parent.mkdir(parents=True, exist_ok=True)
        cmd = ["ros2", "bag", "record", "--storage", "mcap",
               "--storage-preset-profile", str(self.cfg.get("storage_preset", "zstd_small")),
               "-b", str(int(self.cfg.get("max_bag_size_bytes", 3_000_000_000))),
               "-o", str(bag_dir), "--topics", *sel["topics"]]
        self.message = "启动 ros2 bag record"
        await self._spawn(cmd)
        deadline = time.monotonic() + float(self.cfg.get("start_timeout_s", 15.0))
        while not list(bag_dir.glob("*.mcap")):
            if self._proc is None or self._proc.returncode is not None:
                tail = " | ".join(list(self.log)[-5:])
                raise RuntimeError(f"ros2 bag record 没起来：{tail or '没有输出'}")
            if time.monotonic() > deadline:
                await self._kill()
                raise RuntimeError("ros2 bag record 15 s 内没有建出 MCAP 文件")
            await asyncio.sleep(0.1)
        rates = {r["topic"]: r["rate"] for r in pc["topics"]}
        self.cur = {
            "task": task, "dir_name": name, "stamp": bag_dir.name, "operator": operator, "scene": scene,
            "notes": notes, "label": None, "dir": str(bag_dir), "t_start": time.time(), "t0_mono": time.monotonic(),
            "t_end": None, "profile": sel["profile"], "selection": self._selection(), "topics": sel["topics"],
            "skipped": sel["skipped"], "expected_hz": self._qa_expected(sel, rates), "owner": sel["owner"],
            "precheck": {"t": pc["t"], "warnings": pc["warnings"], "disk": pc["disk"],
                         "topics": {r["topic"]: {"rate": r["rate"], "bw_kbs": r["bw_kbs"], "state": r["state"]}
                                    for r in pc["topics"]}},
            "events": [], "interrupted": False, "interrupt_reason": "", "cmd": cmd,
            "max_gap": {}, "seen": set(), "size_bytes": 0,
        }
        self.cur["static"] = await self._static_metadata()
        self.live = {}
        self.state, self.message = "recording", ""
        self.ctx.interlock.set("rec.not_recording", False, f"正在录制 {task}")
        self._write_current()
        self.ctx.bus.publish("rec.started", {"task": task, "dir": str(bag_dir), "topics": len(sel["topics"])},
                             source=self.name)
        return {"dir": str(bag_dir), "topics": len(sel["topics"]), "warnings": pc["warnings"]}

    def _qa_expected(self, sel: dict, rates: dict[str, float | None]) -> dict[str, float]:
        """质检查断档的话题和期望频率：sensors.yaml 的期望频率；传感器数据流里开始时在发的话题按实测；
        再加 qa.continuous_topics 里开始时在发的（例如 /tf）。事件类话题不查断档。"""
        out = dict(sel["expected_hz"])
        cont = set((self.cfg.get("qa") or {}).get("continuous_topics") or [])
        for t, owner in sel["owner"].items():
            r = rates.get(t)
            if t in out or not r or r < 1.0:
                continue
            if owner != "topics" or t in cont:
                out[t] = round(float(r), 1)
        return out

    async def _spawn(self, cmd: list[str]) -> None:
        env = dict(self.ctx.ros_env or os.environ)
        env.pop("VIRTUAL_ENV", None)
        env.setdefault("RCUTILS_COLORIZED_OUTPUT", "0")
        day = datetime.now().strftime("%Y-%m-%d")
        logs = Path(self.ctx.config.get("paths.logs", "station/logs")) / day
        logs.mkdir(parents=True, exist_ok=True)
        self._log_file = (logs / "recorder.log").open("a", encoding="utf-8", buffering=1)
        self._log(f"[station] 启动：{' '.join(cmd[:12])} …（{len(cmd) - 12} 个话题）")
        self._proc = await asyncio.create_subprocess_exec(
            *cmd, env=env, stdin=asyncio.subprocess.DEVNULL, stdout=asyncio.subprocess.PIPE,
            stderr=asyncio.subprocess.STDOUT, start_new_session=True)
        self._sid = self._proc.pid
        self._tasks.append(asyncio.ensure_future(self._pump(self._proc)))

    def _log(self, line: str) -> None:
        self.log.append(line)
        if self._log_file is not None:
            try:
                self._log_file.write(f"{datetime.now().strftime('%H:%M:%S.%f')[:-3]} {line}\n")
            except OSError:
                pass

    async def _pump(self, proc: asyncio.subprocess.Process) -> None:
        assert proc.stdout is not None
        while True:
            line = await proc.stdout.readline()
            if not line:
                break
            text = line.decode(errors="replace").rstrip()
            if text:
                self._log(text)

    async def _static_metadata(self) -> dict:
        cfg = self.ctx.config
        sup = self.ctx.supervisor
        arm = sup.services.get("arm_stack")
        launch_file = self.cfg.get("launch_file") or f"{cfg.get('paths.repo', '.')}/bringup_vmc_devices.launch.py"
        hands = cfg.hands
        repo = cfg.get("paths.repo", ".")
        code = await run_blocking(ep.code_version, repo, list(self.cfg.get("code_files") or []))
        gfiles = await run_blocking(ep.glove_files, hands)
        calib_dir = Path(cfg.get("paths.data", "station/data")) / "calibrations"
        return {
            "calibration": {**self._calib_summary(), "glove": ep.latest_glove_calib(calib_dir), "glove_files": gfiles},
            "hands": ep.hands_summary(hands, self._mod_status("glove").get("transport")),
            "launch_params": ep.launch_params(launch_file, list(arm.cmd) if arm and arm.cmd else []),
            "devices": ep.devices_summary(self._catalog()),
            "code_version": code,
            "services": {n: s.state.value for n, s in sup.services.items()},
            "skeleton": {k: self._mod_status("skeleton").get(k) for k in ("yaw_deg", "placement")},
        }

    def _mod_status(self, name: str) -> dict:
        info = self.ctx.registry.modules.get(name)
        if info is None or info.instance is None or info.state != "running":
            return {}
        try:
            st = info.instance.status()
            return st if isinstance(st, dict) else st.model_dump()
        except Exception:
            return {}

    def _calib_summary(self) -> dict:
        c = self._mod_status("calibration")
        return {"slimevr": {"calib_id": c.get("calib_id"), "validated": bool(c.get("validated")),
                            "invalid_reason": c.get("invalid_reason", "")}}

    # ------------------------------------------------------------ 结束
    async def stop_rec(self, reason: str = "", interrupted: bool = False) -> dict:
        async with self._op:
            if self.state != "recording" or self.cur is None:
                raise RuntimeError("没有在录制")
            self.state, self.message = "stopping", "等 ros2 bag record 收尾"
            cur = self.cur
            cur["t_end"] = time.time()
            if interrupted:
                cur["interrupted"] = True
                cur["interrupt_reason"] = reason
            await self._kill()
            cur["size_bytes"] = ep.dir_size(cur["dir"])
            self.state = "labeling"
            self.message = (f"已结束（中断：{reason}），请标注" if interrupted else "已结束，请标注")
            self.ctx.interlock.set("rec.not_recording", True, "")
            self._write_current()
            self.ctx.bus.publish("rec.stopped", {"task": cur["task"], "dir": cur["dir"], "interrupted": interrupted,
                                                 "reason": reason, "duration_s": round(cur["t_end"] - cur["t_start"], 1)},
                                 source=self.name)
            return {"dir": cur["dir"], "duration_s": round(cur["t_end"] - cur["t_start"], 1)}

    async def _kill(self) -> None:
        proc, sid = self._proc, self._sid
        if proc is None or sid is None:
            return
        waits = [float(self.cfg.get("stop_timeout_s", 20.0)), 5.0, 2.0]
        for sig, wait in zip((signal.SIGINT, signal.SIGTERM, signal.SIGKILL), waits):
            if proc.returncode is not None and not resources.session_pids(sid):
                break
            n = resources.signal_session(sid, sig)
            self._log(f"[station] 发送 {sig.name} 给 {n} 个进程")
            end = time.monotonic() + wait
            while time.monotonic() < end:
                await asyncio.sleep(0.1)
                if proc.returncode is not None and not resources.session_pids(sid):
                    break
        self._log(f"[station] ros2 bag record 已退出（返回码 {proc.returncode}）")
        self._proc = self._sid = None
        if self._log_file is not None:
            self._log_file.close()
            self._log_file = None

    # ------------------------------------------------------------ 标注
    async def label(self, label: str, notes: str | None = None) -> dict:
        async with self._op:
            if self.state != "labeling" or self.cur is None:
                raise RuntimeError("现在没有等标注的演示")
            if label not in LABELS:
                raise ValueError(f"标注只能是 {', '.join(LABELS)}")
            cur = self.cur
            cur["label"] = label
            if notes is not None:
                cur["notes"] = notes
            src = Path(cur["dir"])
            if label == "discard":
                dst = self._root() / ep.DISCARD_DIR / cur["dir_name"] / src.name
                dst.parent.mkdir(parents=True, exist_ok=True)
                await run_blocking(shutil.move, str(src), str(dst))
                cur["dir"] = str(dst)
            path = self._write_current()
            data = ep.read_episode(cur["dir"]) or {}
            self.last_episode = {"episode_id": data.get("episode_id"), "dir": cur["dir"], "label": label,
                                 "duration_s": data.get("duration_s"), "size_bytes": (data.get("bag") or {}).get("size_bytes"),
                                 "interrupted": cur["interrupted"], "events": len(cur["events"])}
            self.cur = None
            self.state, self.message = "idle", f"已保存：{path}"
            self._idle_since = time.monotonic()
            self._episodes_t = 0.0
            self.ctx.bus.publish("rec.labeled", {"dir": self.last_episode["dir"], "label": label}, source=self.name)
            if label != "discard" and (self.cfg.get("qa") or {}).get("auto", True):
                self._tasks.append(asyncio.ensure_future(self.run_qa(self.last_episode["dir"])))
            return self.last_episode

    def _episode_dict(self) -> dict:
        cur = self.cur or {}
        t_end = cur.get("t_end") or time.time()
        bag = ep.bag_files(cur["dir"])
        return {
            "episode_id": f"{cur['dir_name']}/{cur['stamp']}",
            "task": cur["task"], "operator": cur["operator"], "scene": cur["scene"], "notes": cur["notes"],
            "label": cur["label"], "recording": self.state == "recording",
            "t_start": cur["t_start"], "t_end": cur.get("t_end"), "duration_s": round(t_end - cur["t_start"], 2),
            "profile": cur["profile"], "selection": cur["selection"], "recorded_topics": cur["topics"],
            "skipped_streams": cur["skipped"], "bag": {**bag, "storage": "mcap",
                                                       "preset": self.cfg.get("storage_preset", "zstd_small")},
            **cur.get("static", {}),
            "events": cur["events"], "interrupted": cur["interrupted"], "interrupt_reason": cur["interrupt_reason"],
            "precheck": cur["precheck"],
            "live": {"max_gap_s": {t: round(v, 2) for t, v in cur["max_gap"].items()}},
            "qa_expected_hz": cur["expected_hz"],
            "qa": None,
        }

    def _write_current(self) -> str:
        return str(ep.write_episode(self.cur["dir"], self._episode_dict()))

    # ------------------------------------------------------------ 质检
    async def run_qa(self, directory: str) -> dict:
        data = ep.read_episode(directory)
        if data is None:
            raise ValueError(f"{directory} 里没有 episode.json")
        qcfg = self.cfg.get("qa") or {}
        params = {"topics": data.get("recorded_topics") or [], "expected_hz": data.get("qa_expected_hz") or {},
                  "t_start": data["t_start"], "t_end": data.get("t_end") or data["t_start"] + (data.get("duration_s") or 0),
                  "max_gap_s": qcfg.get("max_gap_s", 0.5), "gap_factor": qcfg.get("gap_factor", 5.0),
                  "edge_tolerance_s": qcfg.get("edge_tolerance_s", 2.0)}
        self.qa_jobs[directory] = "running"
        env = dict(self.ctx.ros_env or os.environ)
        env.pop("VIRTUAL_ENV", None)
        script = str(Path(__file__).resolve().parent / "qa.py")   # 按文件跑：系统 python3 没有 pydantic，不能导入包
        try:
            proc = await asyncio.create_subprocess_exec(
                str(self.cfg.get("qa_python", "python3")), script, directory,
                env=env, stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE,
                stderr=asyncio.subprocess.PIPE)
            out, err = await asyncio.wait_for(proc.communicate(json.dumps(params).encode()),
                                              timeout=float(qcfg.get("timeout_s", 600)))
            if proc.returncode != 0:
                qa = {"ok": None, "error": err.decode(errors="replace").strip()[-800:]}
            else:
                qa = json.loads(out.decode())
        except (OSError, ValueError, asyncio.TimeoutError) as exc:
            qa = {"ok": None, "error": f"质检没跑完：{exc!r}"}
        qa["t"] = time.time()
        data = ep.read_episode(directory) or data
        data["qa"] = qa
        ep.write_episode(directory, data)
        self.qa_jobs[directory] = "done" if qa.get("ok") is not None else "error"
        self._episodes_t = 0.0
        if self.last_episode and self.last_episode.get("dir") == directory:
            self.last_episode["qa_ok"] = qa.get("ok")
            self.last_episode["qa_problems"] = (qa.get("problems") or [])[:8]
            self.last_episode["qa_error"] = qa.get("error")
        self.ctx.bus.publish("rec.qa_done", {"dir": directory, "ok": qa.get("ok"),
                                             "problems": len(qa.get("problems") or [])}, source=self.name)
        return qa

    def list_episodes(self, limit: int = 20) -> list[dict]:
        return ep.list_episodes(self._root(), int(limit))

    # ------------------------------------------------------------ 分析脚本（analyze_vmc_bag.py）
    async def run_analyze(self, directory: str) -> dict:
        """对一段演示跑 analysis/analyze_vmc_bag.py，结果写到 <dir>/analysis/。"""
        data = ep.read_episode(directory)
        if data is None:
            raise ValueError(f"{directory} 里没有 episode.json")
        if not (Path(directory) / "metadata.yaml").is_file():
            raise ValueError(f"{directory} 不是 rosbag2 目录（缺 metadata.yaml）")
        out_dir = Path(directory) / "analysis"
        script = Path(self.ctx.config.get("paths.repo", ".")) / "analysis" / "analyze_vmc_bag.py"
        if not script.is_file():
            raise FileNotFoundError(f"找不到 {script}")
        self.analyze_jobs[directory] = {"state": "running", "out": str(out_dir), "t": time.time()}
        env = dict(self.ctx.ros_env or os.environ)
        # 用后端同一解释器（venv 有 scipy/matplotlib；ros_env 带 rosbag2）
        try:
            proc = await asyncio.create_subprocess_exec(
                sys.executable, "-u", str(script), "--bag", directory, "--out", str(out_dir),
                env=env, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT)
            out, _ = await asyncio.wait_for(proc.communicate(),
                                            timeout=float(self.cfg.get("analyze_timeout_s", 900)))
            text = (out or b"").decode(errors="replace")
            ok = proc.returncode == 0 and (out_dir / "metrics.json").is_file()
            result = {"ok": ok, "out": str(out_dir), "returncode": proc.returncode,
                      "log_tail": text[-1500:], "metrics": str(out_dir / "metrics.json") if ok else None}
        except (OSError, asyncio.TimeoutError) as exc:
            result = {"ok": False, "out": str(out_dir), "error": f"分析没跑完：{exc!r}"}
        result["t"] = time.time()
        self.analyze_jobs[directory] = {"state": "done" if result.get("ok") else "error", **result}
        data = ep.read_episode(directory) or data
        data["analysis"] = {k: result.get(k) for k in ("ok", "out", "metrics", "error", "t")}
        ep.write_episode(directory, data)
        self._episodes_t = 0.0
        self.ctx.bus.publish("rec.analyze_done", {"dir": directory, "ok": result.get("ok"),
                                                  "out": str(out_dir)}, source=self.name)
        return result

    # ------------------------------------------------------------ 录制中
    def _on_event(self, ev: Any) -> None:
        if self.state != "recording" or self.cur is None or ev.type not in EVENT_TYPES:
            return
        self.cur["events"].append({"t": ev.ts, "type": ev.type, **{k: v for k, v in ev.data.items()
                                                                   if isinstance(v, (str, int, float, bool, type(None)))}})
        if ev.type == "arm.lost":
            self._tasks.append(asyncio.ensure_future(
                self._auto_stop(f"机械臂断电 / 失联：{ev.data.get('reason', '')}")))

    async def _auto_stop(self, reason: str) -> None:
        if self.state == "recording":
            try:
                await self.stop_rec(reason=reason, interrupted=True)
            except RuntimeError:
                pass

    async def _refresh_episodes(self) -> None:
        self.episodes = await run_blocking(ep.list_episodes, self._root(), 15)
        self._episodes_t = time.monotonic()

    async def _loop(self) -> None:
        last_slow = 0.0
        while True:
            await asyncio.sleep(0.2)
            try:
                if self.state == "idle" and time.monotonic() - self._episodes_t > 10.0:
                    await self._refresh_episodes()
                if self.state == "recording":
                    slow = time.monotonic() - last_slow >= 1.0
                    if slow:
                        last_slow = time.monotonic()
                    await self._tick(slow)
                elif self.state == "idle" and self._owned and \
                        time.monotonic() - self._idle_since > float(self.cfg.get("release_idle_s", 60.0)):
                    self._release()
                    if time.monotonic() - self._idle_since > 4 * float(self.cfg.get("release_idle_s", 60.0)):
                        self._release(all_=True)
                if self.state != "idle":
                    self._idle_since = time.monotonic()
            except Exception:
                log.exception("录制监测出错")

    async def _tick(self, slow: bool) -> None:
        cur = self.cur
        assert cur is not None
        if self._proc is not None and self._proc.returncode is not None:
            await self._auto_stop(f"ros2 bag record 意外退出（返回码 {self._proc.returncode}）")
            return
        age_fn, rate_fn = self._cap("ros.topic_age"), self._cap("ros.topic_rate")
        elapsed = time.monotonic() - cur["t0_mono"]
        live = {}
        for t in cur["topics"]:
            age = age_fn(t) if age_fn else None
            rate = rate_fn(t) if rate_fn else None
            hz = cur["expected_hz"].get(t)
            if age is not None and age < elapsed:
                cur["seen"].add(t)
            if t in cur["seen"] and hz and age is not None:
                cur["max_gap"][t] = max(cur["max_gap"].get(t, 0.0), age)
            thr = max(float((self.cfg.get("qa") or {}).get("max_gap_s", 0.5)),
                      float((self.cfg.get("qa") or {}).get("gap_factor", 5.0)) / hz) if hz else None
            if hz and (age is None or age > thr):
                state = "stale"
            elif rate and hz and rate < hz * float(self.ctx.config.get("health.rate_low_ratio", 0.6)):
                state = "low"
            elif rate:
                state = "ok"
            else:
                state = "quiet"
            live[t] = {"rate": None if rate is None else round(rate, 1), "age_s": None if age is None else round(age, 2),
                       "max_gap_s": round(cur["max_gap"].get(t, 0.0), 2) if t in cur["max_gap"] else None,
                       "expected_hz": hz, "state": state, "owner": cur["owner"].get(t)}
        self.live = live
        if slow:
            cur["size_bytes"] = await run_blocking(ep.dir_size, cur["dir"])
            store = await run_blocking(self.storage)
            cur["free_bytes"] = store.get("free_bytes")
            reserve = float(self.cfg.get("reserve_gb", 5.0)) * 1e9
            if not store["ok"] or (store["free_bytes"] is not None and store["free_bytes"] < reserve):
                await self._auto_stop(store["reason"] or f"磁盘剩余不到 {reserve / 1e9:.0f} GB")

    # ------------------------------------------------------------ 状态
    def status(self) -> dict:
        sel = self._selection()
        catalog = self._catalog()
        resolved = resolve_selection(catalog, sel["streams"], sel["topics"])
        streams = []
        for sid, s in catalog.items():
            for name, st in (s.get("streams") or {}).items():
                sid_name = f"{sid}.{name}"
                streams.append({"id": sid_name, "sensor": sid, "sensor_label": s.get("label", sid), "stream": name,
                                "topics": st.get("topics") or [], "enabled": s.get("enabled", True),
                                "selected": sid_name in sel["streams"], "hz": st.get("hz")})
        known = []
        for p in self.profiles.values():
            known += [t for t in p["topics"] if t not in known]
        known += [t for t in sel["extra_topics"] + sel["topics"] if t not in known]
        cur = self.cur
        rec = None
        if cur is not None:
            end = cur.get("t_end") or time.time()
            rec = {"task": cur["task"], "operator": cur["operator"], "scene": cur["scene"], "dir": cur["dir"],
                   "t_start": cur["t_start"], "elapsed_s": round(end - cur["t_start"], 1),
                   "size_bytes": cur.get("size_bytes", 0), "free_bytes": cur.get("free_bytes"),
                   "events": cur["events"][-20:], "interrupted": cur["interrupted"],
                   "interrupt_reason": cur["interrupt_reason"], "topics": len(cur["topics"])}
        return {
            "state": self.state, "message": self.message, "recording": rec,
            "profile": sel["profile"],
            "profiles": {k: {"label": v["label"], "description": v["description"]} for k, v in self.profiles.items()},
            "streams": streams, "topics": [{"topic": t, "selected": t in sel["topics"]} for t in known],
            "resolved": {"count": len(resolved["topics"]), "skipped": resolved["skipped"]},
            "precheck": self.last_precheck, "live": self.live,
            "meta": self._saved().get("meta") or {},
            "last_episode": self.last_episode, "qa_jobs": self.qa_jobs, "analyze_jobs": self.analyze_jobs,
            "episodes": self.episodes,
            "root": str(self._root()), "labels": LABELS,
            "hotkeys": self.cfg.get("hotkeys") or {"toggle": "F9", "success": "1", "fail": "2", "discard": "3"},
            "log": list(self.log)[-15:],
        }

    def actions(self) -> dict:
        return {"rec.set_profile": self.set_profile, "rec.set_stream": self.set_stream,
                "rec.set_topic": self.set_topic, "rec.precheck": self.precheck, "rec.start": self.start_rec,
                "rec.stop": self.stop_rec, "rec.label": self.label, "rec.qa": self.run_qa,
                "rec.analyze": self.run_analyze, "rec.list": self.list_episodes}
