"""P1：手的映射与 URDF、火柴人几何与 SolarXR 解析、标定判定、手套标定、断电检测与恢复、标定有效性。"""

from __future__ import annotations

import asyncio
import math
import os
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import flatbuffers
import numpy as np
import pytest

from station.core.bus import EventBus
from station.core.interlock import Interlock
from station.core.registry import Context, Registry
from station.modules.calibration import checks
from station.modules.glove import calib as gcalib
from station.modules.skeleton import geometry as geo
from station.modules.skeleton.solarxr import parse_bundle, start_feed_message
from station.third_party.solarxr_py import all_generated as S

from .conftest import run

NODES = Path(__file__).resolve().parents[1] / "nodes"
sys.path.insert(0, str(NODES))
from hand_mapping import map_joint, map_values, quat_from_rpy, rest_values  # noqa: E402
from hand_urdf import joint_names, load_hand_urdf  # noqa: E402

HANDS_YAML = Path(__file__).resolve().parents[1] / "config" / "hands.yaml"


# ====================================================================== 手
def test_map_joint_linear_and_clamped():
    spec = {"from": 0, "in": [1000, 0], "out": [0.0, 1.7]}
    assert map_joint(1000, spec) == 0.0
    assert map_joint(0, spec) == pytest.approx(1.7)
    assert map_joint(500, spec) == pytest.approx(0.85)
    assert map_joint(-50, spec) == pytest.approx(1.7)
    assert map_joint(2000, spec) == 0.0


def test_inspire_mapping_matches_hand_state_formula():
    from hand_mapping import load_hands_yaml

    viz = load_hands_yaml(str(HANDS_YAML))["hands"]["inspire"]["viz"]
    # actuator：小指、无名指、中指、食指、拇指屈伸、拇指侧摆
    names, pos = map_values(viz, [0, 250, 500, 750, 1000, 500])
    got = dict(zip(names, pos))
    assert got["L_pinky_MCP_joint"] == pytest.approx(1.7)          # 0 = 握紧
    assert got["L_index_MCP_joint"] == pytest.approx(1.7 * 0.25)
    assert got["L_thumb_MCP_joint2"] == pytest.approx(1.5)         # 1000 = 张开 → 下限
    assert got["L_thumb_MCP_joint1"] == pytest.approx(0.3 + 1.1 * 0.5)
    rest = rest_values(viz)
    _, pos = map_values(viz, rest)
    assert all(p == pytest.approx(lo) for p, lo in zip(pos, [s["out"][0] for s in viz["joints"].values()]))


def test_quat_from_rpy_roll_pi():
    x, y, z, w = quat_from_rpy(math.pi, 0, 0)
    assert abs(x) == pytest.approx(1.0) and abs(w) < 1e-9


@pytest.mark.skipif(not HANDS_YAML.exists(), reason="no hands.yaml")
def test_hand_urdfs_prefix_and_mesh_paths():
    from hand_mapping import load_hands_yaml

    hands = load_hands_yaml(str(HANDS_YAML))["hands"]
    for name, hand in hands.items():
        u = hand["urdf"]
        if not os.path.isfile(u["path"]):
            pytest.skip(f"{u['path']} 不在本机")
        xml = load_hand_urdf(u["path"], u["package"], u["package_root"], u.get("prefix", ""))
        root = ET.fromstring(xml)
        links = {l.get("name") for l in root.findall("link")}
        assert "world" not in links
        assert u["root_link"] in links
        for mesh in root.iter("mesh"):
            fn = mesh.get("filename")
            assert fn.startswith(f"package://{u['package']}/")
            assert os.path.isfile(os.path.join(u["package_root"], fn.split("/", 3)[3]))
        active = set(joint_names(xml))
        assert set(hand["viz"]["joints"]) <= active, set(hand["viz"]["joints"]) - active
        for j in root.findall("joint"):
            m = j.find("mimic")
            if m is not None:
                assert m.get("joint").startswith(u.get("prefix", ""))


# ====================================================================== 火柴人
def test_slime_frame_default_axes():
    f = geo.SlimeFrame()
    # 单位旋转：尾端朝 SlimeVR −Y（下）→ base −Z
    b = f.convert([{"part": "LEFT_UPPER_ARM", "q": (0, 0, 0, 1), "length": 0.3, "head": (0, 1.4, 0)}])
    assert np.allclose(b["LEFT_UPPER_ARM"]["dir"], [0, 0, -1])
    assert np.allclose(b["LEFT_UPPER_ARM"]["head"], [0, 0, 1.4])
    assert np.allclose(f.m @ [0, 0, -1], [1, 0, 0])    # SlimeVR −Z 前 → base +X
    assert np.allclose(f.m @ [-1, 0, 0], [0, 1, 0])    # SlimeVR −X（人的左）→ base +Y


def test_heading_correction_and_yaw():
    left, right = geo.unit([1, 1, 0]), geo.unit([-1, -1, 0])   # 两臂连线偏了 45°
    fix = geo.heading_correction_deg(left, right)
    assert fix == pytest.approx(45.0)
    assert np.allclose(geo.rot_z(math.radians(fix)) @ left, [0, 1, 0], atol=1e-9)


def test_chest_relative_ignores_world_yaw():
    rz = geo.rot_z(math.radians(30))     # SlimeVR 里整个人转了 30°（绕 Y）
    ry = np.array([[rz[0, 0], 0, rz[0, 1]], [0, 1, 0], [rz[1, 0], 0, rz[1, 1]]])
    q = geo.mat_to_quat(ry)
    f = geo.SlimeFrame()
    bones = f.convert([{"part": "CHEST", "q": q, "length": 0.2, "head": (0, 1.4, 0)},
                       {"part": "LEFT_UPPER_ARM", "q": q, "length": 0.3, "head": (0, 1.4, 0)}])
    assert np.allclose(f.chest_relative(bones, "LEFT_UPPER_ARM"), [0, 0, -1], atol=1e-9)


def test_placement_overlay_scales_to_robot_shoulders():
    f = geo.SlimeFrame()
    bones = f.convert([{"part": "LEFT_UPPER_ARM", "q": (0, 0, 0, 1), "length": 0.3, "head": (-0.2, 1.4, 0)},
                       {"part": "RIGHT_UPPER_ARM", "q": (0, 0, 0, 1), "length": 0.3, "head": (0.2, 1.4, 0)}])
    shoulders = {"left": [0, 0.24, 0], "right": [0, -0.24, 0]}
    ref, scale, origin = geo.placement(bones, "overlay", shoulders, [0, 1, 0])
    assert scale == pytest.approx(0.48 / 0.4)
    assert np.allclose(origin, [0, 0, 0])
    _, scale2, origin2 = geo.placement(bones, "side", shoulders, [0, 1, 0])
    assert scale2 == 1.0 and np.allclose(origin2, [0, 1, 0])


def _bundle(bones, reset=None) -> bytes:
    b = flatbuffers.Builder(1024)
    offs = []
    for part, q, length, head in bones:
        S.BoneStart(b)
        S.BoneAddBodyPart(b, getattr(S.BodyPart, part))
        S.BoneAddRotationG(b, S.CreateQuat(b, *q))
        S.BoneAddBoneLength(b, length)
        S.BoneAddHeadPositionG(b, S.CreateVec3f(b, *head))
        offs.append(S.BoneEnd(b))
    S.DataFeedUpdateStartBonesVector(b, len(offs))
    for o in reversed(offs):
        b.PrependUOffsetTRelative(o)
    vec = b.EndVector()
    S.DataFeedUpdateStart(b)
    S.DataFeedUpdateAddBones(b, vec)
    upd = S.DataFeedUpdateEnd(b)
    S.DataFeedMessageHeaderStart(b)
    S.DataFeedMessageHeaderAddMessageType(b, S.DataFeedMessage.DataFeedUpdate)
    S.DataFeedMessageHeaderAddMessage(b, upd)
    hdr = S.DataFeedMessageHeaderEnd(b)
    S.MessageBundleStartDataFeedMsgsVector(b, 1)
    b.PrependUOffsetTRelative(hdr)
    feeds = b.EndVector()
    rpcs = None
    if reset:
        S.ResetResponseStart(b)
        S.ResetResponseAddResetType(b, reset[0])
        S.ResetResponseAddStatus(b, reset[1])
        rr = S.ResetResponseEnd(b)
        S.RpcMessageHeaderStart(b)
        S.RpcMessageHeaderAddMessageType(b, S.RpcMessage.ResetResponse)
        S.RpcMessageHeaderAddMessage(b, rr)
        rh = S.RpcMessageHeaderEnd(b)
        S.MessageBundleStartRpcMsgsVector(b, 1)
        b.PrependUOffsetTRelative(rh)
        rpcs = b.EndVector()
    S.MessageBundleStart(b)
    S.MessageBundleAddDataFeedMsgs(b, feeds)
    if rpcs is not None:
        S.MessageBundleAddRpcMsgs(b, rpcs)
    b.Finish(S.MessageBundleEnd(b))
    return bytes(b.Output())


def test_solarxr_parse_bones_and_reset():
    data = _bundle([("CHEST", (0, 0, 0, 1), 0.2, (0, 1.3, 0)), ("LEFT_HAND", (0, 0, 0.7071, 0.7071), 0.0, (0.1, 1, 0))],
                   reset=(S.ResetType.Mounting, S.ResetStatus.FINISHED))
    bones, resets = parse_bundle(data)
    assert [b["part"] for b in bones] == ["CHEST", "LEFT_HAND"]
    assert bones[0]["head"] == pytest.approx((0, 1.3, 0))
    assert bones[1]["q"] == pytest.approx((0, 0, 0.7071, 0.7071), abs=1e-4)
    assert resets == [{"type": "mounting", "status": "finished"}]
    assert len(start_feed_message(33)) > 20


# ====================================================================== 标定判定
def _sample(upper=None, lower=None, side="LEFT", hand_rot=None, chest=(0, 0, -1)):
    dirs = {"CHEST": geo.unit(chest)}
    rot = {}
    for s in ("LEFT", "RIGHT"):
        if upper is not None:
            dirs[f"{s}_UPPER_ARM"] = geo.unit(upper)
        if lower is not None:
            dirs[f"{s}_LOWER_ARM"] = geo.unit(lower)
        if hand_rot is not None:
            rot[f"{s}_HAND"] = hand_rot
    return {"t": time.monotonic(), "dirs": dirs, "rot": rot, "rel": {}, "recv": {}}


CFG = {"elevation_tol_deg": 20, "min_samples": 5, "max_err_deg": 10, "min_elbow_range_deg": 40,
       "min_twist_deg": 60, "max_forearm_drift_deg": 15, "min_tilt_deg": 20}


def test_forward_raise_pass_and_mounting_yaw_error_fails():
    good = [_sample([1, 0, 0.05], [1, 0, 0.05]) for _ in range(10)]
    assert all(r["pass"] for r in checks.forward_raise(good, CFG))
    # mounting 偏了 30°：手往前抬，骨架却指向斜前方
    bad = [_sample([math.cos(0.52), math.sin(0.52), 0], [math.cos(0.52), math.sin(0.52), 0]) for _ in range(10)]
    res = checks.forward_raise(bad, CFG)
    assert not any(r["pass"] for r in res) and res[0]["err_deg"] == pytest.approx(29.8, abs=0.5)
    down = [_sample([0, 0, -1], [0, 0, -1]) for _ in range(10)]
    assert checks.forward_raise(down, CFG)[0]["err_deg"] is None


def test_elbow_flex_plane():
    samples = [_sample([1, 0, 0], [math.cos(a), 0, math.sin(a)]) for a in np.linspace(0, 1.4, 20)]
    res = checks.elbow_flex(samples, CFG)
    assert all(r["pass"] for r in res), res
    tilted = [_sample([1, 0, 0], geo.unit([math.cos(a), 0.4 * math.sin(a), math.sin(a)])) for a in np.linspace(0, 1.4, 20)]
    assert not all(r["pass"] for r in checks.elbow_flex(tilted, CFG))


def _rot(axis, ang):
    axis = geo.unit(axis)
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(ang) * k + (1 - math.cos(ang)) * k @ k


def test_forearm_twist_axis():
    samples = [_sample([1, 0, 0], [1, 0, 0], hand_rot=_rot([1, 0, 0], a)) for a in np.linspace(0, 2.0, 20)]
    assert all(r["pass"] for r in checks.forearm_twist(samples, CFG))
    wrong = [_sample([1, 0, 0], [1, 0, 0], hand_rot=_rot([0, 0, 1], a)) for a in np.linspace(0, 2.0, 20)]
    assert not any(r["pass"] for r in checks.forearm_twist(wrong, CFG))


def test_bow_lateral():
    # CHEST 骨骼尾端朝下；前倾 30° → 「上」向量朝 +X 倾
    forward = [_sample(chest=(-math.sin(0.52), 0, -math.cos(0.52))) for _ in range(10)]
    assert checks.bow(forward, CFG)[0]["pass"]
    sideways = [_sample(chest=(-math.sin(0.52) * 0.7, -math.sin(0.52) * 0.7, -math.cos(0.52))) for _ in range(10)]
    assert not checks.bow(sideways, CFG)[0]["pass"]


def test_compare_layers():
    s = []
    for _ in range(12):
        x = _sample()
        x["rel"] = {"LEFT_UPPER_ARM": np.array([0, 0, -1.0]), "LEFT_LOWER_ARM": np.array([0, 0, -1.0]),
                    "RIGHT_UPPER_ARM": np.array([0, 0, -1.0]), "RIGHT_LOWER_ARM": np.array([0, 0, -1.0])}
        x["recv"] = {"Left": {"u": np.array([0, 0, -1.0]), "f": np.array([0, 0, -1.0])},
                     "Right": {"u": geo.unit([0.2, 0, -1]), "f": np.array([0, 0, -1.0])}}
        s.append(x)
    res = {r["side"]: r for r in checks.compare(s, {"max_err_deg": 5})}
    assert res["left"]["pass"] and not res["right"]["pass"]


# ====================================================================== 手套标定
def _means():
    straight = [1000.0] * 20
    fist = [2000.0] * 20
    yin = [1500.0] * 20
    yout = [1700.0] * 20
    return {"straight": straight, "fist": fist, "yaw_in": yin, "yaw_out": yout}


def test_glove_compute_rules_and_thumb():
    c = gcalib.compute(_means())
    assert c["calib_min"][0] == 1500 and c["calib_max"][0] == 1700      # 侧摆
    assert c["calib_min"][5] == 1000 and c["calib_max"][5] == 2000      # 屈伸
    m = _means()
    m.update(thumb_straight=[10.0] * 20, thumb_fist=[90.0] * 20, thumb_yaw_in=[20.0] * 20, thumb_yaw_out=[80.0] * 20)
    c2 = gcalib.compute(m)
    assert c2["calib_min"][1] == 10 and c2["calib_max"][1] == 90 and c2["calib_min"][0] == 20
    assert c2["calib_min"][5] == 1000
    only_thumb = gcalib.compute({k: v for k, v in m.items() if k.startswith("thumb")}, base=c)
    assert only_thumb["calib_max"][0] == 80 and only_thumb["calib_max"][5] == 2000


def test_glove_checks():
    c = gcalib.compute(_means())
    stds = {"straight": [1.0] * 20, "fist": [1.0] * 20}
    stds["fist"][9] = 40.0
    res = gcalib.check(c, stds, [17, 13, 9, 5, 1, 0], None, {"max_std_adc": 15, "warn_span": {"flex": 100, "lateral": 250}}, 20)
    levels = {r["id"]: r["level"] for r in res}
    assert levels["stable.fist"] == "error" and levels["stable.straight"] == "ok"
    assert levels["span.0"] == "warn" and levels["span.5"] == "ok"
    old = {"calib_min": [2000.0] * 20, "calib_max": [1000.0] * 20}
    res = gcalib.check(c, {}, [5], old, {}, 20)
    assert any(r["id"] == "direction.5" and r["level"] == "error" for r in res)


def test_glove_preview_matches_script_rules():
    c = gcalib.compute(_means())
    c["calib_straight"] = [1000.0] * 20
    adc = [1000.0] * 20
    adc[5] = 2000.0        # 食指握紧
    adc[0] = 1700.0        # 侧摆张开
    insp = gcalib.preview(adc, c, [17, 13, 9, 5, 1, 0], "inspire")
    assert insp[3] == 0.0 and insp[0] == 1000.0          # 因时：伸直 = 1000，握紧 = 0
    link = gcalib.preview(adc, c, [1, 0, 5, 9, 13, 17], "linker")
    assert link[2] == 0.0 and link[3] == 255.0 and link[1] == 255.0   # Linker：握紧 0；侧摆张开 255


# ====================================================================== 断电检测与恢复
class _Svc:
    def __init__(self, state):
        self.state = type("S", (), {"value": state})()


class _Sup:
    def __init__(self):
        self.services = {"arm_stack": _Svc("running")}


class _Msg:
    def __init__(self, names, pos):
        self.name, self.position = names, pos


def _ctx(make_config, extra=None):
    cfg = make_config(extra={"teleop": {"lost_s": 0.5, "freeze_s": 0.3, "stable_window_s": 0.3,
                                        "stable_max_deg": 0.5, "recover_timeout_s": 5, "reseed_timeout_s": 3},
                             **(extra or {})})
    bus = EventBus()
    il = Interlock(cfg.get("interlock.rules", {}), bus)
    reg = Registry()
    return Context(config=cfg, bus=bus, registry=reg, supervisor=_Sup(), interlock=il), reg


def test_arm_lost_on_freeze_and_recover(make_config):
    from station.modules.teleop import TeleopModule

    async def go():
        ctx, reg = _ctx(make_config)
        ctx.bus.bind_loop(asyncio.get_running_loop())
        sent, calls, events = [], [], []
        reg.provide("ros.publish", lambda topic, type_, fields: sent.append(fields["data"]))

        class Resp:
            success, message = True, "enabled (TORQUE)"

        async def call_service(name, type_, fields, timeout):
            calls.append(name)
            return Resp()

        reg.provide("ros.call_service", call_service)
        ctx.bus.subscribe("arm.*", lambda ev: events.append(ev.type))
        mod = TeleopModule()
        await mod.start(ctx)
        names = {"right": [f"right_j{i}" for i in range(7)], "left": [f"left_j{i}" for i in range(7)]}
        state = {"frozen": False, "k": 0}

        async def feeder():
            while True:
                state["k"] += 1
                for side in ("right", "left"):
                    noise = 0.0 if state["frozen"] else 1e-5 * (state["k"] % 7)
                    mod._on_joints(_Msg(names[side], [0.1 + noise] * 7))
                await asyncio.sleep(0.02)

        feed = asyncio.ensure_future(feeder())
        await asyncio.sleep(0.4)
        assert mod.armed and mod.lost is None and ctx.interlock.get("arm.not_estopped")
        state["frozen"] = True
        await asyncio.sleep(0.6)
        assert mod.lost is not None and "数值完全不变" in mod.lost["reason"]
        assert "stop" in sent and not ctx.interlock.get("arm.not_estopped")
        assert "arm.lost" in events

        state["frozen"] = False
        mod.start_recover()
        for _ in range(100):
            if "reseed" in sent:
                break
            await asyncio.sleep(0.05)
        assert "reseed" in sent
        now = time.time() + 0.01
        mod.status_msg = {"seeded": {"Left": True, "Right": True}, "seed_t": {"Left": now, "Right": now}, "mode": "stop"}
        mod.status_t = time.monotonic()
        for _ in range(100):
            mod.status_t = time.monotonic()
            if mod.recover["state"] != "running":
                break
            await asyncio.sleep(0.05)
        assert mod.recover["state"] == "done", mod.recover
        assert calls == ["/arm_enable", "/left/arm_enable"]
        assert mod.lost is None and "arm.recovered" in events
        assert sent.index("reseed") < len(sent) - 1 and sent[-1] == "stop"
        feed.cancel()
        await mod.stop()

    run(go())


def test_recover_refuses_old_vmc_receiver(make_config):
    from station.modules.teleop import TeleopModule

    async def go():
        ctx, reg = _ctx(make_config)
        ctx.bus.bind_loop(asyncio.get_running_loop())
        reg.provide("ros.publish", lambda topic, type_, fields: None)
        mod = TeleopModule()
        await mod.start(ctx)
        mod.lost = {"t": time.time(), "reason": "测试"}
        mod.armed = True

        async def feeder():
            k = 0
            while True:
                k += 1
                for side in ("right", "left"):
                    mod._on_joints(_Msg([f"{side}_j{i}" for i in range(7)], [0.1 + 1e-5 * (k % 5)] * 7))
                mod.status_msg, mod.status_t = {"seeded": {"Left": True, "Right": True}}, time.monotonic()
                await asyncio.sleep(0.02)

        feed = asyncio.ensure_future(feeder())
        mod.start_recover()
        for _ in range(100):
            if mod.recover["state"] != "running":
                break
            await asyncio.sleep(0.05)
        assert mod.recover["state"] == "failed" and "版本旧" in mod.recover["message"]
        assert mod.lost is not None
        feed.cancel()
        await mod.stop()

    run(go())


# ====================================================================== 标定前的「摆好、站稳」
def test_get_ready_waits_for_pose_then_hold(make_config):
    from station.modules.calibration import CalibrationModule

    async def go():
        ctx, reg = _ctx(make_config)
        ctx.bus.bind_loop(asyncio.get_running_loop())
        frame = geo.SlimeFrame()
        state = {"angle": 0.0}

        def snapshot():
            # SolarXR 帧成批到达：时间戳几乎相同，以前按逐帧角速度判会误报「在动」。
            a = state["angle"] + np.random.uniform(-0.5, 0.5)
            q = geo.mat_to_quat(_rot([0, 0, 1], math.radians(a)))
            bones = frame.convert([{"part": p, "q": q, "length": 0.3, "head": (0, 1.4, 0)}
                                   for p in ("CHEST", "LEFT_UPPER_ARM", "LEFT_LOWER_ARM",
                                             "RIGHT_UPPER_ARM", "RIGHT_LOWER_ARM")])
            return {"t": time.monotonic(), "bones": bones, "fresh": True, "human_dirs": None}

        reg.provide("skeleton.snapshot", snapshot)
        reg.provide("skeleton.frame", lambda: frame)
        mod = CalibrationModule()
        await mod.start(ctx)
        mod.pose["stillness"] = {"prepare_s": 0.2, "hold_s": 0.3, "max_drift_deg": 8.0, "timeout_s": 1.5}

        ready = await mod._get_ready()
        assert ready is not None and ready["restarts"] == 0 and ready["max_drift_deg"] < 8

        async def move_once():
            await asyncio.sleep(0.5)       # 摆姿势 0.2 s + 参考 0.2 s 之后，保持中途动一下
            state["angle"] = 30.0

        task = asyncio.ensure_future(move_once())
        ready = await mod._get_ready()
        await task
        assert ready is not None and ready["restarts"] >= 1

        async def keep_moving():
            while True:
                state["angle"] += 15.0
                await asyncio.sleep(0.05)

        task = asyncio.ensure_future(keep_moving())
        assert await mod._get_ready() is None
        task.cancel()
        await mod.stop()

    run(go())


def test_tpose_check_splits_heading_and_elevation():
    targets = {"LEFT_UPPER_ARM": [0, 1, 0], "RIGHT_UPPER_ARM": [0, -1, 0]}
    ok = checks.tpose_targets("t", {"LEFT_UPPER_ARM": geo.unit([0.05, 1, -0.2]),
                                    "RIGHT_UPPER_ARM": geo.unit([0, -1, 0.1])}, targets, 10, 25)
    assert all(r["pass"] for r in ok), ok
    # 手臂没抬平（仰角 −40°）但水平朝向对：不通过，提示是姿势问题
    low = checks.tpose_targets("t", {"LEFT_UPPER_ARM": geo.unit([0, 1, -0.84])}, targets, 10, 25)
    assert not low[0]["pass"] and low[0]["err_deg"] < 1 and "没抬平" in low[0]["detail"]
    # 水平朝向偏 30°：mounting 问题
    yaw = checks.tpose_targets("t", {"LEFT_UPPER_ARM": [0.5, 0.866, 0]}, targets, 10, 25)
    assert not yaw[0]["pass"] and yaw[0]["err_deg"] == pytest.approx(30, abs=0.5)
    assert checks.elevation_gate({"LEFT_UPPER_ARM": geo.unit([0, 1, -1.5])}, 25).startswith("手臂没抬平")
    assert checks.elevation_gate({"LEFT_UPPER_ARM": [0, 1, 0]}, 25) is None


def _mounting_rig(make_config, after_reset):
    """模拟 SlimeVR：mounting reset 前水平朝向偏（小臂偏 80°），reset 后对到侧向；after_reset(state) 模拟人之后的动作。"""
    from station.modules.calibration import CalibrationModule

    ctx, reg = _ctx(make_config)
    reg.ctx = ctx
    st = {"applied": False, "dropped": False, "yaw": 0.0}

    def dirs():
        if st["dropped"]:
            return {"LEFT_UPPER_ARM": [0.3, 0.3, -0.9], "LEFT_LOWER_ARM": [0.9, 0.1, 0.3],
                    "RIGHT_UPPER_ARM": [0.1, -0.3, -0.9], "RIGHT_LOWER_ARM": [0.9, -0.4, -0.2]}
        if st["applied"]:
            return {"LEFT_UPPER_ARM": [0, 1, 0], "LEFT_LOWER_ARM": [0, 1, 0],
                    "RIGHT_UPPER_ARM": [0, -1, 0], "RIGHT_LOWER_ARM": [0, -1, 0]}
        return {"LEFT_UPPER_ARM": [0.5, 0.87, 0], "LEFT_LOWER_ARM": [0.98, 0.17, 0],
                "RIGHT_UPPER_ARM": [0.3, -0.95, 0], "RIGHT_LOWER_ARM": [0.9, -0.43, 0]}

    def snapshot():
        bones = {p: {"dir": geo.unit(np.asarray(v, float) + np.random.uniform(-0.003, 0.003, 3)),
                     "rot": np.eye(3)} for p, v in dirs().items()}
        bones["CHEST"] = {"dir": np.array([0, 0, -1.0]), "rot": np.eye(3)}
        return {"t": time.monotonic(), "bones": bones, "fresh": True, "human_dirs": None}

    class Frame:
        yaw_deg = 0.0

        def chest_relative(self, bones, part):
            return None

    async def reset(kind):
        if kind == "mounting":
            st["applied"] = True
            asyncio.ensure_future(after_reset(st))
        return {"sent": kind}

    reg.provide("skeleton.snapshot", snapshot)
    reg.provide("skeleton.frame", Frame)
    reg._actions["slimevr.reset"] = ("slimevr", reset)
    reg._actions["skeleton.set_yaw"] = ("skeleton", lambda yaw_deg: st.update(yaw=yaw_deg))
    mod = CalibrationModule()
    return ctx, mod, st


def test_mounting_reset_applies_heading_without_pose_checks(make_config):
    """完整标定不再因 reset 后放下手臂而失败；仍应求朝向修正。"""
    async def hold(st):
        pass

    async def drop(st):
        await asyncio.sleep(0.1)
        st["dropped"] = True

    async def go(after):
        ctx, mod, st = _mounting_rig(make_config, after)
        ctx.bus.bind_loop(asyncio.get_running_loop())
        await mod.start(ctx)
        mod.pose["stillness"] = {"prepare_s": 0.1, "hold_s": 0.3, "max_drift_deg": 8.0, "timeout_s": 3}
        record = {"steps": [], "checks": [], "skeleton_snapshot": {}}
        mod.wizard["step"] = "mounting_reset"
        passed = await mod._mounting_reset(record)
        await mod.stop()
        return passed, mod.wizard["message"], record, st

    passed, msg, rec, st = run(go(hold))
    assert passed, msg
    assert rec["steps"][-1].get("heading_fix_deg") is not None
    assert st["yaw"] != 0.0
    passed, msg, rec, st = run(go(drop))
    assert passed, msg  # 不再因放下手臂失败


# ====================================================================== 标定有效性
def test_calib_validated_bound_to_server_session(make_config):
    from station.modules.calibration import CalibrationModule

    async def go():
        ctx, reg = _ctx(make_config)
        ctx.bus.bind_loop(asyncio.get_running_loop())
        session = {"v": {"pid": 100, "start": 5}}

        async def sess():
            return session["v"]

        reg.provide("slimevr.server_session", sess)
        mod = CalibrationModule()
        await mod.start(ctx)
        await mod._refresh_validity()
        assert not ctx.interlock.get("calib.validated")
        mod._save(validated=True, calib_id="slimevr_x", session={"pid": 100, "start": 5})
        await mod._refresh_validity()
        assert ctx.interlock.get("calib.validated")
        # GUI 里做了 mounting reset
        ctx.bus.publish("slimevr.reset_seen", {"type": "mounting", "status": "finished"}, source="skeleton")
        await asyncio.sleep(0.05)
        await mod._refresh_validity()
        assert not ctx.interlock.get("calib.validated")
        mod._save(validated=True, calib_id="slimevr_y", session={"pid": 100, "start": 5})
        ctx.bus.publish("slimevr.reset_seen", {"type": "yaw", "status": "finished"}, source="skeleton")
        await asyncio.sleep(0.05)
        await mod._refresh_validity()
        assert ctx.interlock.get("calib.validated")          # 只校 yaw 不影响
        session["v"] = {"pid": 101, "start": 9}               # Server 重启
        await mod._refresh_validity()
        assert not ctx.interlock.get("calib.validated")
        assert "重启" in mod._saved()["invalid_reason"]
        await mod.stop()

    run(go())
