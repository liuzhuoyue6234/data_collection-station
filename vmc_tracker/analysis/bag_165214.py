#!/usr/bin/env python3
"""导出录包 vmc_20261018_165214：逆解原值、下发命令、实测、目标腕心 / 肘点、骨骼。

用法：python3 analysis/bag_165214.py [bag] [out.npz]  →  默认 analysis/bag_165214.npz
"""
import sys
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

HERE = Path(__file__).resolve().parent
BAG = Path(sys.argv[1]) if len(sys.argv) > 1 else HERE.parent / "vmc_20261018_165214"
SRC = HERE.parent / "vmc_receiver.py"

ns = {}
exec(compile(SRC.read_text().replace('if __name__ == "__main__":\n    main()\n', ""), str(SRC), "exec"), ns)
ArmIK, URDF_PATH = ns["ArmIK"], ns["URDF_PATH"]
arms = {s: ArmIK(s, URDF_PATH) for s in ("Left", "Right")}

r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=str(BAG), storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
tt = {t.name: t.type for t in r.get_all_topics_and_types()}
out = {}


def push(key, t, v):
    out.setdefault(key + "_t", []).append(t)
    out.setdefault(key, []).append(v)


t0 = None
while r.has_next():
    topic, data, t = r.read_next()
    t0 = t if t0 is None else t0
    ts = (t - t0) / 1e9
    if topic not in tt:
        continue
    if topic == "/slimevr/joint_states_raw":
        m = deserialize_message(data, get_message(tt[topic]))
        d = dict(zip(m.name, m.position))
        for s in arms:
            push(f"raw_{s}", ts, [d[n] for n in arms[s].joint_names])
    elif topic in ("/arm_target_q", "/left/arm_target_q"):
        m = deserialize_message(data, get_message(tt[topic]))
        s = "Right" if topic == "/arm_target_q" else "Left"
        q = np.zeros(7)
        q[arms[s].sdk_perm] = m.data
        push(f"cmd_{s}", ts, q)
    elif topic in ("/joint_states", "/left/joint_states"):
        m = deserialize_message(data, get_message(tt[topic]))
        d = {n.replace(" ", ""): p for n, p in zip(m.name, m.position)}
        for s in arms:
            names = [n.replace(" ", "") for n in arms[s].joint_names]
            if all(n in d for n in names):
                push(f"meas_{s}", ts, [d[n] for n in names])
    elif topic.startswith("/slimevr/ik_target/"):
        s = topic.rsplit("/", 1)[1]
        p = deserialize_message(data, get_message(tt[topic])).pose.position
        push(f"W_{s}", ts, [p.x, p.y, p.z])
    elif topic.startswith("/slimevr/bone/"):
        b = topic.rsplit("/", 1)[1]
        m = deserialize_message(data, get_message(tt[topic]))
        o = m.pose.orientation
        push(f"bone_{b}", ts, [o.x, o.y, o.z, o.w])
    elif topic == "/tf":
        for tr in deserialize_message(data, get_message(tt[topic])).transforms:
            if tr.child_frame_id.startswith("slimevr/elbow_target_"):
                s = tr.child_frame_id.rsplit("_", 1)[1]
                p = tr.transform.translation
                push(f"E_{s}", ts, [p.x, p.y, p.z])

np.savez(sys.argv[2] if len(sys.argv) > 2 else HERE / "bag_165214.npz",
         **{k: np.asarray(v) for k, v in out.items()})
for k, v in sorted(out.items()):
    if not k.endswith("_t"):
        print(f"{k:24s} {len(v):6d}")
