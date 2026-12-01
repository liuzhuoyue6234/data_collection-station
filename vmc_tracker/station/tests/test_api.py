"""API：不带 ROS 起一个后端（ros_gateway 起不来时其他模块照常工作），走 HTTP 接口。"""

from __future__ import annotations

import time

from fastapi.testclient import TestClient

from station.api.app import create_app
from station.backend import Backend

from .conftest import PY

SENSORS = {
    "arms": {"label": "双臂", "service": "stack", "required": True},
    "cam": {"label": "相机", "service": "stack", "launch_arg": "enable_cam"},
    "hand_a": {"label": "手 A", "service": "hands", "group": "hands"},
    "hand_b": {"label": "手 B", "service": "hands", "group": "hands"},
}
SERVICES = {
    "stack": {"cmd": [PY, "-c", "import sys,time; print(' '.join(sys.argv[1:]), flush=True); time.sleep(30)"],
              "before_stop": "arm.stop_then_hold"},
    "hands": {"cmd": [PY, "-c", "import time; time.sleep(30)"], "requires": ["glove.calib_files_ok"]},
}


def _client(make_config, tmp_path):
    hands = {"hands": {"a": {"label": "A", "calib_file": str(tmp_path / "none.json"), "channels": [1],
                             "serial": "/dev/null", "glove_dev_id": 1}},
             "gloves": {"transport": "udp", "udp_port": 1, "calib_check": {}}}
    cfg = make_config(services=SERVICES, sensors=SENSORS, hands=hands,
                      extra={"interlock": {"rules": {"arm.run": ["arm.link_ok", "arm.seeded"],
                                                      "glove.start": ["glove.calib_files_ok"]}}})
    backend = Backend(cfg, ros_env=None, modules=["sensors", "glove", "teleop", "slimevr"])
    return TestClient(create_app(backend))


def _wait_state(client, name, states, timeout=5.0):
    end = time.time() + timeout
    while time.time() < end:
        st = client.get("/api/services").json()[name]["state"]
        if st in states:
            return st
        time.sleep(0.1)
    return st


def test_status_actions_and_interlock(make_config, tmp_path):
    with _client(make_config, tmp_path) as c:
        st = c.get("/api/status").json()
        assert set(st["services"]) == {"stack", "hands"}
        assert not st["interlock"]["actions"]["arm.run"]["allowed"]
        assert st["modules"]["teleop"]["status"]["ros_error"]

        r = c.post("/api/actions/arm.run")
        assert r.status_code == 409
        assert {f["name"] for f in r.json()["failing"]} == {"arm.link_ok", "arm.seeded"}

        # arm.stop 没有互锁规则，但没有 ROS 发不出去 → 400
        r = c.post("/api/actions/arm.stop")
        assert r.status_code == 400 and "ROS" in r.json()["error"]

        assert c.post("/api/actions/nope.nope").status_code == 404

        # 标定文件不存在 → glove.start 被互锁拒绝，hands 服务启动受阻
        assert c.post("/api/actions/glove.start").status_code == 409
        c.post("/api/services/hands/start", params={"wait": True})
        hands = c.get("/api/services").json()["hands"]
        assert hands["state"] == "blocked" and "glove.calib_files_ok" in hands["message"]


def test_sensors_toggle_changes_launch_args_and_groups(make_config, tmp_path):
    with _client(make_config, tmp_path) as c:
        r = c.post("/api/actions/sensors.set_enabled", json={"args": {"sensor": "arms", "enabled": False}})
        assert r.status_code == 400                      # 必选的不能关
        c.post("/api/actions/sensors.set_enabled", json={"args": {"sensor": "cam", "enabled": False}})
        c.post("/api/actions/sensors.set_enabled", json={"args": {"sensor": "hand_a", "enabled": False}})
        sensors = c.get("/api/status").json()["modules"]["sensors"]["status"]["sensors"]
        assert not sensors["cam"]["enabled"]
        assert not sensors["hand_b"]["enabled"]          # 同组一起关

        c.post("/api/services/stack/start", params={"wait": True})
        assert _wait_state(c, "stack", {"running"}) == "running"
        svc = c.get("/api/services").json()
        assert svc["stack"]["cmd"][-1] == "enable_cam:=false"
        assert svc["hands"]["enabled"] is False          # 组内传感器全关 → 一键启动跳过

        c.post("/api/actions/sensors.set_enabled", json={"args": {"sensor": "cam", "enabled": True}})
        sensors = c.get("/api/status").json()["modules"]["sensors"]["status"]["sensors"]
        assert sensors["cam"]["pending_restart"]

        logs = c.get("/api/services/stack/logs").json()
        assert any("enable_cam:=false" in line["text"] for line in logs["lines"])

        c.post("/api/services/stack/stop", params={"wait": True})
        st = c.get("/api/services").json()["stack"]
        assert st["state"] == "stopped"
        logs = c.get("/api/services/stack/logs", params={"after": 0}).json()
        # 停止前动作 arm.stop_then_hold 在没有 ROS 时返回错误信息，但不阻止停止
        assert any("停止前动作" in line["text"] for line in logs["lines"])


def test_start_all_and_stop_all_background(make_config, tmp_path):
    with _client(make_config, tmp_path) as c:
        r = c.post("/api/system/start_all").json()
        assert r["accepted"]
        assert c.post("/api/system/start_all").json()["accepted"] is False   # 忙
        end = time.time() + 5
        while time.time() < end and c.get("/api/status").json()["busy"]:
            time.sleep(0.1)
        svc = c.get("/api/services").json()
        assert svc["stack"]["state"] == "running"
        assert svc["hands"]["state"] == "blocked"        # 标定文件缺失
        assert c.post("/api/system/stop_all").json()["accepted"]
        end = time.time() + 10
        while time.time() < end and c.get("/api/status").json()["busy"]:
            time.sleep(0.1)
        svc = c.get("/api/services").json()
        assert svc["stack"]["state"] == "stopped"
        assert svc["hands"]["state"] == "stopped"


def test_websocket_pushes_status(make_config, tmp_path):
    with _client(make_config, tmp_path) as c:
        with c.websocket_connect("/api/ws") as ws:
            msg = ws.receive_json()
            assert msg["type"] == "status" and "services" in msg["data"]
            ws.send_json({"type": "heartbeat", "client": "test"})
        st = c.get("/api/status").json()
        assert st["heartbeat"]["client"] in ("test", "")
