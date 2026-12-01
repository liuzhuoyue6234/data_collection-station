"""模块里的纯逻辑：手套帧、标定检查、手套探测、vrconfig 检查。"""

from __future__ import annotations

import json
import socket
import threading
import time

import yaml

from station.modules.glove import check_calib_file, probe_udp
from station.modules.glove.frames import FrameParser, build_frame
from station.modules.health import monitor_topic
from station.modules.slimevr import check_vrconfig

from .conftest import free_port


def test_frame_roundtrip_and_resync():
    p = FrameParser()
    f1 = build_frame(1, 7, 1000, list(range(20)))
    f2 = build_frame(2, 8, 1010, [5] * 20)
    bad = bytearray(f1)
    bad[20] ^= 0xFF
    frames = p.feed(b"\x00\x55" + bytes(bad) + f1 + f2[:10])
    frames += p.feed(f2[10:])
    assert [(f.dev_id, f.seq) for f in frames] == [(1, 7), (2, 8)]
    assert frames[0].adc == tuple(range(20))
    assert p.crc_errors >= 1


def _calib(tmp_path, mn, mx, straight=True):
    path = tmp_path / "c.json"
    data = {"calib_min": mn, "calib_max": mx}
    if straight:
        data["calib_straight"] = mn
    path.write_text(json.dumps(data))
    return str(path)


def test_calib_check_levels(tmp_path):
    warn_span = {"flex": 100, "lateral": 50}
    mn = [1000.0] * 20
    mx = [2000.0] * 20
    ok = check_calib_file(_calib(tmp_path, mn, mx), [1, 0, 5], warn_span, 10)
    assert ok["level"] == "ok"

    mx2 = list(mx)
    mx2[0] = 1030      # 侧摆行程 30：低于警告线 50，高于脚本下限 10
    r = check_calib_file(_calib(tmp_path, mn, mx2), [1, 0, 5], warn_span, 10)
    assert r["level"] == "warn"

    mx3 = list(mx)
    mx3[5] = 1005      # 屈伸行程 5：低于脚本下限，这根手指不会动
    r = check_calib_file(_calib(tmp_path, mn, mx3), [1, 0, 5], warn_span, 10)
    assert r["level"] == "error"

    r = check_calib_file(str(tmp_path / "missing.json"), [1], warn_span, 10)
    assert r["level"] == "error" and not r["exists"]
    r = check_calib_file(_calib(tmp_path, mn[:5], mx), [1], warn_span, 10)
    assert r["level"] == "error"


def test_real_calibration_files_pass():
    from station.core.config import Config

    cfg = Config()
    cc = cfg.gloves["calib_check"]
    for hand, h in cfg.hands.items():
        r = check_calib_file(h["calib_file"], h["channels"], cc["warn_span"], cc["script_min_span"][hand])
        if r["exists"]:
            assert r["level"] == "ok", (hand, r["problems"])


def test_probe_udp_sees_both_dev_ids():
    port = free_port()

    def sender():
        time.sleep(0.15)
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        for i in range(20):
            s.sendto(build_frame(1, i, i * 10, [100] * 20), ("127.0.0.1", port))
            s.sendto(build_frame(2, i, i * 10, [200] * 20), ("127.0.0.1", port))
            s.sendto(build_frame(9, i, i * 10, [0] * 20), ("127.0.0.1", port))
            time.sleep(0.01)
        s.close()

    t = threading.Thread(target=sender)
    t.start()
    res = probe_udp(port, 0.8, {"inspire": 1, "linker": 2})
    t.join()
    assert res["ok"]
    assert res["gloves"]["inspire"]["frames"] == 20
    assert res["gloves"]["linker"]["online"]
    assert res["unknown_dev_ids"] == [9]


def test_probe_udp_port_busy():
    port = free_port()
    holder = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    holder.bind(("0.0.0.0", port))
    try:
        res = probe_udp(port, 0.1, {"inspire": 1})
        assert res["ok"] is False and "占用" in res["error"]
    finally:
        holder.close()


def test_vrconfig_check(tmp_path):
    expect = {"reset_mode": "TPOSE_UP", "enforce_constraints": False, "vmc_enabled": True,
              "vmc_port_out": 39539, "vmc_address": "127.0.0.1",
              "designations": ["body:chest", "body:left_hand", "body:right_hand"]}
    data = {
        "resetsConfig": {"mode": "TPOSE_UP"},
        "skeleton": {"toggles": {"enforceConstraints": False}},
        "vmc": {"enabled": True, "portOut": 39539, "address": "127.0.0.1"},
        "trackers": {"a": {"designation": "body:chest"}, "b": {"designation": "body:left_hand"},
                     "c": {"designation": "body:right_hand"}},
    }
    path = tmp_path / "vrconfig.yml"
    path.write_text(yaml.safe_dump(data))
    assert check_vrconfig(path, expect)["ok"]

    data["vmc"]["enabled"] = False
    del data["trackers"]["c"]
    path.write_text(yaml.safe_dump(data))
    res = check_vrconfig(path, expect)
    bad = {i["name"] for i in res["items"] if not i["ok"]}
    assert bad == {"vmc.enabled", "追踪器部位分配"}
    assert not check_vrconfig(tmp_path / "nope.yml", expect)["ok"]


def test_real_vrconfig_passes():
    from station.core.config import Config

    cfg = Config()
    res = check_vrconfig(cfg.get("paths.slimevr_vrconfig"), cfg.get("slimevr.expect"))
    assert res["ok"], [i for i in res["items"] if not i["ok"]]


def test_monitor_topic_prefers_camera_info():
    assert monitor_topic({"topics": ["/a/image/compressed", "/a/camera_info"]}) == "/a/camera_info"
    assert monitor_topic({"topics": ["/LIDAR/POINTS"]}) == "/LIDAR/POINTS"
    assert monitor_topic({"topics": ["/x"], "monitor": "/y"}) == "/y"
    assert monitor_topic({}) is None
