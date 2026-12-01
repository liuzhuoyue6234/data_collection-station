"""P2：录制预设与勾选、预检判定、质检、episode.json、录制流程（用假的 ros2 bag record）。"""

from __future__ import annotations

import asyncio
import json
import os
import time
from pathlib import Path

import pytest

from station.core.bus import EventBus
from station.core.interlock import Interlock
from station.core.registry import Context, Registry
from station.modules.recorder import episode as ep
from station.modules.recorder import qa
from station.modules.recorder.selection import disk_estimate, load_profiles, resolve_selection, topic_state

from .conftest import PY, run

REPO = Path(__file__).resolve().parents[2]

CATALOG = {
    "arms": {"label": "臂", "enabled": True, "streams": {
        "joints": {"topics": ["/joint_states", "/left/joint_states"], "hz": 100},
        "enabled": {"topics": ["/arm_enabled"], "monitor": False}}},
    "head_camera": {"label": "头部相机", "enabled": True, "streams": {
        "color": {"topics": ["/head/color/compressed", "/head/color/camera_info"], "hz": 30}}},
    "lidar": {"label": "雷达", "enabled": False, "streams": {"points": {"topics": ["/LIDAR/POINTS"], "hz": 10}}},
}


# ====================================================================== 预设与勾选
def test_profiles_extend_and_content():
    p = load_profiles()
    assert {"showcase", "full", "minimal"} <= set(p)
    assert "lidar.points" in p["showcase"]["streams"] and "head_camera.depth" not in p["showcase"]["streams"]
    assert set(p["showcase"]["streams"]) < set(p["full"]["streams"])
    assert {"head_camera.depth", "lidar.packets"} <= set(p["full"]["streams"])
    assert p["full"]["topics"] == p["showcase"]["topics"]
    assert not any("camera" in s or "lidar" in s for s in p["minimal"]["streams"])
    for name in ("showcase", "minimal"):
        assert {"/tf", "/tf_static", "/robot_description"} <= set(p[name]["topics"])


def test_profile_streams_exist_in_sensors_yaml():
    from station.core.config import Config

    sensors = Config().sensors
    for prof in load_profiles().values():
        for s in prof["streams"]:
            sid, _, name = s.partition(".")
            assert name in sensors[sid]["streams"], s


def test_resolve_selection_skips_disabled_and_expected_from_monitor_topic():
    r = resolve_selection(CATALOG, ["arms.joints", "arms.enabled", "head_camera.color", "lidar.points", "nope.x"],
                          ["/tf", "/joint_states"])
    assert r["topics"] == ["/joint_states", "/left/joint_states", "/arm_enabled", "/head/color/compressed",
                           "/head/color/camera_info", "/tf"]
    assert {s["stream"] for s in r["skipped"]} == {"lidar.points", "nope.x"}
    assert r["expected_hz"] == {"/joint_states": 100.0, "/head/color/camera_info": 30.0}
    assert r["owner"]["/tf"] == "topics" and r["owner"]["/joint_states"] == "arms.joints"


def test_topic_state_and_disk_estimate():
    assert topic_state(30, 1, 30, 0.6) == "ok"
    assert topic_state(10, 1, 30, 0.6) == "low"
    assert topic_state(0, 2, None, 0.6) == "quiet"
    assert topic_state(None, 0, 30, 0.6) == "missing"
    # 100 GB 剩余、10 MB/s → 600 MB/min，扣 5 GB 后约 158 分钟
    d = disk_estimate(100e9, 10e6, 5, 10)
    assert d["ok"] and d["minutes_left"] == pytest.approx(158.3, abs=0.2)
    d = disk_estimate(10e9, 20e6, 5, 10)          # 根分区现状：10 GB、20 MB/s 只够约 4 分钟
    assert not d["ok"] and d["minutes_left"] < 10
    assert not disk_estimate(3e9, 0, 5, 10)["ok"]


# ====================================================================== 质检
def _series(t0, hz, dur, skip=None):
    out, t = [], t0
    while t < t0 + dur:
        if not (skip and skip[0] <= t - t0 < skip[1]):
            out.append(int(t * 1e9))
        t += 1.0 / hz
    return out


def test_qa_summarize_gaps_edges_and_events():
    t0 = 1_800_000_000.0
    times = {"/joint_states": _series(t0 + 0.1, 100, 10),
             "/cam/info": _series(t0 + 0.1, 30, 10, skip=(4.0, 5.2)),     # 断 1.2 s
             "/late": _series(t0 + 3.5, 10, 6.5),                        # 3.5 s 后才有
             "/alarm": [int((t0 + 2) * 1e9)]}                            # 事件
    res = qa.summarize(times, ["/joint_states", "/cam/info", "/late", "/alarm", "/missing"],
                       {"/joint_states": 100, "/cam/info": 30, "/late": 10, "/missing": 30}, t0, t0 + 10.1)
    assert not res["ok"]
    probs = " ".join(res["problems"])
    assert "/cam/info 断档 1 次" in probs and "/late 开始 3.5 s" in probs and "/missing 没有消息" in probs
    assert "/joint_states" not in probs and "/alarm" not in probs
    assert res["topics"]["/cam/info"]["max_gap_s"] == pytest.approx(1.23, abs=0.05)
    assert res["topics"]["/alarm"]["count"] == 1 and res["topics"]["/missing"]["count"] == 0
    ok = qa.summarize({"/joint_states": _series(t0, 100, 5)}, ["/joint_states"], {"/joint_states": 100}, t0, t0 + 5)
    assert ok["ok"], ok["problems"]


# ====================================================================== episode
def test_episode_helpers(tmp_path):
    assert ep.safe_name(" 抓杯子 / pick cup! ") == "抓杯子_pick_cup"
    assert ep.safe_name("../..") == ""
    params = ep.launch_params(REPO / "bringup_vmc_devices.launch.py",
                              ["ros2", "launch", "x.py", "hw_speed_ratio:=30", "use_rviz:=false"])
    assert params["hw_speed_ratio"] == "30" and params["impedance_kp"] == "25.0" and params["cmd_hz"] == "500"
    root = tmp_path / "eps"
    for task, stamp, label in (("pick", "20261113_100000", "success"), ("pick", "20261113_110000", "fail"),
                               ("_discarded", "pick", None)):
        d = root / task / stamp
        d.mkdir(parents=True)
        ep.write_episode(d, {"episode_id": f"{task}/{stamp}", "task": task, "label": label})
    items = ep.list_episodes(root)
    assert [i["episode_id"] for i in items] == ["pick/20261113_110000", "pick/20261113_100000"]
    calib = tmp_path / "calib"
    calib.mkdir()
    (calib / "glove_20261113_090000.json").write_text(json.dumps({"saved": True}))
    (calib / "glove_20261113_100000.json").write_text(json.dumps({"saved": False}))
    assert ep.latest_glove_calib(calib) == "glove_20261113_090000"


# ====================================================================== 录制流程
FAKE_BAG = r"""
import os, signal, sys, time
out = sys.argv[sys.argv.index("-o") + 1]
os.makedirs(out)
name = os.path.basename(out)
f = open(os.path.join(out, name + "_0.mcap"), "wb")
f.write(b"\x89MCAP0\r\n")
f.flush()
def done(*_):
    f.write(b"x" * 1000)
    f.close()
    open(os.path.join(out, "metadata.yaml"), "w").write("rosbag2_bagfile_information: {}\n")
    print("fake bag closed", flush=True)
    sys.exit(0)
signal.signal(signal.SIGINT, done)
print("Recording...", flush=True)
while True:
    time.sleep(0.05)
"""


def _rig(make_config, tmp_path, reserve_gb=0.0):
    from station.modules.recorder import RecorderModule

    cfg = make_config(extra={"recorder": {"root": str(tmp_path / "eps"), "probe_s": 0.1, "reserve_gb": reserve_gb,
                                          "min_free_minutes": 0.01, "qa": {"auto": False}, "code_files": [],
                                          "stop_timeout_s": 5, "default_profile": "showcase"}})
    bus = EventBus()
    il = Interlock({}, bus)
    reg = Registry()

    class Sup:
        services: dict = {}

    ctx = Context(config=cfg, bus=bus, registry=reg, supervisor=Sup(), interlock=il)
    reg.ctx = ctx
    t_mono = time.monotonic()
    reg.provide("sensors.catalog", lambda: CATALOG)
    reg.provide("ros.topic_rate", lambda t: 30.0 if "arm_enabled" not in t else 0.0)
    reg.provide("ros.topic_bw", lambda t: 1000.0)
    reg.provide("ros.publishers", lambda t: 1)
    reg.provide("ros.watching", lambda t: False)
    reg.provide("ros.unwatch", lambda t: None)
    reg.provide("ros.topic_age", lambda t: 0.01)
    script = tmp_path / "fake_bag.py"
    script.write_text(FAKE_BAG)
    mod = RecorderModule()

    orig = mod._spawn

    async def spawn(cmd):
        await orig([PY, str(script), *cmd[3:]])

    mod._spawn = spawn
    return ctx, mod, t_mono


def test_record_flow_events_autostop_label(make_config, tmp_path):
    async def go():
        ctx, mod, _ = _rig(make_config, tmp_path)
        ctx.bus.bind_loop(asyncio.get_running_loop())
        await mod.start(ctx)
        mod._save(streams=["arms.joints", "arms.enabled", "head_camera.color", "lidar.points"], topics=["/tf"])
        pc = await mod.precheck()
        assert pc["ok"], pc
        assert any("lidar.points" in w for w in pc["warnings"])
        res = await mod.start_rec("抓杯子", operator="guoen", scene="lab")
        assert mod.state == "recording" and not ctx.interlock.get("rec.not_recording")
        with pytest.raises(RuntimeError):
            await mod.start_rec("again")
        ctx.bus.publish("glove.dropout", {"hand": "inspire", "side": "left"}, source="glove")
        await asyncio.sleep(0.5)
        assert mod.live["/joint_states"]["state"] == "ok"
        ctx.bus.publish("arm.lost", {"reason": "实测 0.5 s 没来"}, source="teleop")
        for _ in range(100):
            if mod.state == "labeling":
                break
            await asyncio.sleep(0.05)
        assert mod.state == "labeling" and ctx.interlock.get("rec.not_recording")
        out = await mod.label("success", notes="第一次")
        d = Path(out["dir"])
        assert d.parent.name == "抓杯子" and Path(res["dir"]) == d
        data = json.loads((d / "episode.json").read_text())
        assert data["label"] == "success" and data["notes"] == "第一次" and data["operator"] == "guoen"
        assert data["interrupted"] and "断电" in data["interrupt_reason"]
        assert [e["type"] for e in data["events"]] == ["glove.dropout", "arm.lost"]
        assert data["recorded_topics"] == ["/joint_states", "/left/joint_states", "/arm_enabled",
                                           "/head/color/compressed", "/head/color/camera_info", "/tf"]
        assert data["skipped_streams"][0]["stream"] == "lidar.points"
        assert data["bag"]["metadata_yaml"] and data["bag"]["size_bytes"] > 0
        assert data["qa_expected_hz"]["/joint_states"] == 100.0
        assert "/arm_enabled" not in data["qa_expected_hz"]       # 事件话题不查断档
        assert data["launch_params"] == {} or isinstance(data["launch_params"], dict)
        assert mod.state == "idle" and mod.list_episodes()[0]["label"] == "success"

        # 第二段：手动结束，标丢弃 → 移到 _discarded
        await mod.start_rec("抓杯子")
        await asyncio.sleep(0.3)
        await mod.stop_rec()
        out = await mod.label("discard")
        assert "/_discarded/抓杯子/" in out["dir"] and Path(out["dir"], "episode.json").is_file()
        assert len(mod.list_episodes()) == 1
        await mod.stop()

    run(go())


def test_disk_gate_blocks_start(make_config, tmp_path):
    async def go():
        ctx, mod, _ = _rig(make_config, tmp_path, reserve_gb=1e6)
        ctx.bus.bind_loop(asyncio.get_running_loop())
        await mod.start(ctx)
        with pytest.raises(RuntimeError, match="磁盘不够"):
            await mod.start_rec("x")
        assert mod.state == "idle"
        mod.cfg["reserve_gb"] = 0
        mod.cfg["require_mount"] = str(tmp_path / "not_a_mount")
        with pytest.raises(RuntimeError, match="没有挂载"):
            await mod.start_rec("x")
        await mod.stop()

    run(go())


def test_qa_reads_real_mcap(tmp_path):
    rosbag2_py = pytest.importorskip("rosbag2_py")
    from rclpy.serialization import serialize_message
    from std_msgs.msg import String

    uri = str(tmp_path / "bag")
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=uri, storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    w.create_topic(rosbag2_py.TopicMetadata(name="/a", type="std_msgs/msg/String", serialization_format="cdr"))
    t0 = 1_800_000_000.0
    for t in _series(t0, 50, 2):
        w.write("/a", serialize_message(String(data="x")), t)
    del w
    times = qa.read_times(uri)
    res = qa.summarize(times, ["/a"], {"/a": 50}, t0, t0 + 2)
    assert res["topics"]["/a"]["count"] == 100 and res["ok"], res
