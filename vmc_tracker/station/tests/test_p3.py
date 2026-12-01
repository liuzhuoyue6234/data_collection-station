"""P3：viz 显示转发配置、外参覆盖、arm 参数 hook、标定两步 reset 流程。"""

from __future__ import annotations

import asyncio
import time
from pathlib import Path

import numpy as np
import pytest
import yaml

from station.core.bus import EventBus
from station.core.interlock import Interlock
from station.core.registry import Context, Registry
from station.modules.skeleton import geometry as geo
from station.modules.viz import DEFAULT_ON, dst_topics, stream_max_hz

from .conftest import run


def test_viz_dst_topics_and_rates():
    assert dst_topics("head_camera", "color",
                      ["/head_camera/color/image_raw/compressed", "/head_camera/color/camera_info"]) == [
        {"src": "/head_camera/color/image_raw/compressed", "dst": "/viz/head_camera/color"},
        {"src": "/head_camera/color/camera_info", "dst": "/viz/head_camera/color/camera_info"},
    ]
    cfg = {"rates": {"image_hz": 10, "points_hz": 5, "other_hz": 30}}
    assert stream_max_hz("head_camera.color", {"hz": 30}, cfg) == 10
    assert stream_max_hz("lidar.points", {"hz": 10}, cfg) == 5
    assert stream_max_hz("arms.joints", {"hz": 100}, cfg) == 30
    assert "head_camera.color" in DEFAULT_ON and "lidar.points" in DEFAULT_ON


def test_viz_writes_relays_config(make_config, tmp_path):
    from station.modules.sensors import SensorsModule
    from station.modules.viz import VizModule

    async def go():
        cfg = make_config(data_dir=tmp_path)
        cfg.sensors = {
            "head_camera": {"label": "头", "enabled": True, "streams": {
                "color": {"topics": ["/h/color"], "hz": 30},
                "depth": {"topics": ["/h/depth"], "hz": 30}}},
            "lidar": {"label": "雷达", "enabled": True, "streams": {
                "points": {"topics": ["/LIDAR/POINTS"], "hz": 10}}},
        }
        bus, il, reg = EventBus(), Interlock({}, None), Registry()
        ctx = Context(config=cfg, bus=bus, registry=reg, supervisor=type("S", (), {"services": {}, "cmd_hooks": {}})(),
                      interlock=il)
        reg.ctx = ctx
        sens, viz = SensorsModule(), VizModule()
        await sens.start(ctx)
        await viz.start(ctx)
        assert viz.is_displayed("head_camera.color")
        assert not viz.is_displayed("head_camera.depth")
        data = yaml.safe_load(viz.config_path.read_text(encoding="utf-8"))
        ids = {r["id"] for r in data["relays"]}
        assert "head_camera.color" in ids and "lidar.points" in ids
        assert "head_camera.depth" not in ids
        viz.set_stream("head_camera.depth", True)
        data = yaml.safe_load(viz.config_path.read_text(encoding="utf-8"))
        assert "head_camera.depth" in {r["id"] for r in data["relays"]}
        viz.set_stream("head_camera.color", False)
        data = yaml.safe_load(viz.config_path.read_text(encoding="utf-8"))
        assert "head_camera.color" not in {r["id"] for r in data["relays"]}
        await sens.stop()
        await viz.stop()

    run(go())


def test_extrinsics_override_roundtrip(make_config, tmp_path):
    from station.modules.extrinsics import ExtrinsicsModule

    async def go():
        cfg = make_config(data_dir=tmp_path)
        bus, il, reg = EventBus(), Interlock({}, None), Registry()
        ctx = Context(config=cfg, bus=bus, registry=reg, supervisor=type("S", (), {"services": {}})(),
                      interlock=il)
        mod = ExtrinsicsModule()
        await mod.start(ctx)
        frames = {f["id"]: f for f in mod.catalog()}
        assert "head_camera" in frames
        assert "hand_inspire" in frames
        mod.set_frame("head_camera", [0.1, 0.2, 0.3, 0.0, 0.1, 0.0])
        assert mod.catalog()[0]["overridden"] or any(f["id"] == "head_camera" and f["overridden"]
                                                     for f in mod.catalog())
        over = yaml.safe_load(mod.overrides_path.read_text(encoding="utf-8"))
        assert over["frames"]["head_camera"]["xyz_rpy"][0] == pytest.approx(0.1)
        mod.reset_frame("head_camera")
        assert not any(f["id"] == "head_camera" and f["overridden"] for f in mod.catalog())
        await mod.stop()

    run(go())


def test_full_calib_skips_dynamic_and_validates(make_config):
    from station.modules.calibration import CalibrationModule

    async def go():
        cfg = make_config(extra={"calibration": {"pose_file": "slimevr_tpose_up.yaml"},
                                 "interlock": {"rules": {"calib.start": []}}})
        bus = EventBus()
        bus.bind_loop(asyncio.get_running_loop())
        il = Interlock({}, bus)
        reg = Registry()
        ctx = Context(config=cfg, bus=bus, registry=reg, supervisor=None, interlock=il)
        reg.ctx = ctx
        session = {"pid": 1, "start": 1.0}
        resets = []

        async def sess():
            return session

        def snapshot():
            # 始终 T 姿（水平抬臂），满足 mounting 抬平门控；完整标定不再做静态姿势判定。
            bones = {
                "LEFT_UPPER_ARM": {"dir": geo.unit([0.02, 1, 0.02]), "rot": np.eye(3)},
                "LEFT_LOWER_ARM": {"dir": geo.unit([0.02, 1, 0.02]), "rot": np.eye(3)},
                "RIGHT_UPPER_ARM": {"dir": geo.unit([0.02, -1, 0.02]), "rot": np.eye(3)},
                "RIGHT_LOWER_ARM": {"dir": geo.unit([0.02, -1, 0.02]), "rot": np.eye(3)},
                "CHEST": {"dir": np.array([0, 0, -1.0]), "rot": np.eye(3)},
            }
            return {"t": time.monotonic(), "bones": bones, "fresh": True, "human_dirs": None}

        class Frame:
            yaw_deg = 0.0

            def chest_relative(self, bones, part):
                return None

        async def reset(kind):
            resets.append(kind)
            return {"sent": kind}

        async def arm_stop():
            return {"sent": "stop"}

        async def check_config():
            return {"items": []}

        reg.provide("slimevr.server_session", sess)
        reg.provide("skeleton.snapshot", snapshot)
        reg.provide("skeleton.frame", Frame)
        reg._actions["slimevr.reset"] = ("slimevr", reset)
        reg._actions["slimevr.check_config"] = ("slimevr", check_config)
        reg._actions["arm.stop"] = ("teleop", arm_stop)
        reg._actions["skeleton.set_yaw"] = ("skeleton", lambda yaw_deg: None)
        il.register("arm.stopped", "teleop", "STOP", initial=True)

        mod = CalibrationModule()
        await mod.start(ctx)
        mod.pose["stillness"] = {"prepare_s": 0.05, "hold_s": 0.1, "max_drift_deg": 8.0, "timeout_s": 2,
                                 "parts": ["LEFT_UPPER_ARM", "RIGHT_UPPER_ARM"]}
        for p in ("full_reset", "mounting_reset"):
            mod.pose[p]["settle_s"] = 0.01
            mod.pose[p]["confirm_s"] = 0.05
        mod.start_wizard("full")
        for _ in range(400):
            if mod.wizard["state"] in ("done", "failed", "aborted"):
                break
            await asyncio.sleep(0.05)
        assert mod.wizard["state"] == "done", mod.wizard.get("message")
        assert resets == ["full", "mounting"]
        assert "forward_raise" not in mod.wizard["steps"]
        assert ctx.interlock.get("calib.validated")
        await mod.stop()

    run(go())
