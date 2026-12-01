#!/usr/bin/env python3
"""读 slimevr_184309：逆解原值 q、目标腕心 W、目标肘点 E，导出 npz。"""
import sys
from pathlib import Path

import numpy as np
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from rosidl_runtime_py.utilities import get_message

BAG = Path(sys.argv[1] if len(sys.argv) > 1 else Path(__file__).resolve().parents[1] / "slimevr_184309")
r = SequentialReader()
r.open(StorageOptions(uri=str(BAG), storage_id="mcap"), ConverterOptions("cdr", "cdr"))
types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types()}
out = {s: dict(W=[], E=[]) for s in ("Left", "Right")}
qraw, qcmd, names, names_cmd = [], [], None, None
while r.has_next():
    topic, raw, t_ns = r.read_next()
    ts = t_ns * 1e-9
    if topic.startswith("/slimevr/ik_target/"):
        side = topic.rsplit("/", 1)[1]
        p = deserialize_message(raw, types[topic]).pose.position
        out[side]["W"].append([ts, p.x, p.y, p.z])
    elif topic == "/tf":
        for tr in deserialize_message(raw, types[topic]).transforms:
            for side in ("Left", "Right"):
                if tr.child_frame_id == f"slimevr/elbow_target_{side}":
                    p = tr.transform.translation
                    out[side]["E"].append([ts, p.x, p.y, p.z])
    elif topic == "/slimevr/joint_states_raw":
        m = deserialize_message(raw, types[topic])
        names = list(m.name)
        qraw.append([ts] + list(m.position))
    elif topic == "/joint_states":
        m = deserialize_message(raw, types[topic])
        if names_cmd is None:
            names_cmd = list(m.name)
        if list(m.name) == names_cmd:
            qcmd.append([ts] + list(m.position))
np.savez(
    "/tmp/bag_184309.npz",
    WL=np.array(out["Left"]["W"]), EL=np.array(out["Left"]["E"]),
    WR=np.array(out["Right"]["W"]), ER=np.array(out["Right"]["E"]),
    qraw=np.array(qraw), names=np.array(names), qcmd=np.array(qcmd), names_cmd=np.array(names_cmd),
)
print(names)
print(names_cmd, len(qcmd), len(qraw))
