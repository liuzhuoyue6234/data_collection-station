#!/usr/bin/env python3
"""录包 vmc_20261019_140311：腕部内外翻、上下翻、画圈。

骨骼话题（10 Hz）就是节点里的 bone_poses（R_ALIGN 之后）。按节点同样的链路算
手相对小臂的 delta、小臂相对大臂的轴向扭转，再和 joint_states_raw 的 q5..q7 对照。
用法：python3 analysis/wrist_140311.py [bag]
"""
import sys
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation as R

HERE = Path(__file__).resolve().parent
SRC = HERE.parent / "vmc_receiver.py"
BAG = Path(sys.argv[1]) if len(sys.argv) > 1 else HERE.parent / "vmc_20261019_140311"

ns = {}
exec(compile(SRC.read_text().replace('if __name__ == "__main__":\n    main()\n', ""), str(SRC), "exec"), ns)
ArmIK, URDF_PATH = ns["ArmIK"], ns["URDF_PATH"]


def load():
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(BAG), storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    tt = {t.name: t.type for t in r.get_all_topics_and_types()}
    bones, raw = {}, []
    t0 = None
    while r.has_next():
        topic, data, t = r.read_next()
        t0 = t if t0 is None else t0
        ts = (t - t0) / 1e9
        if topic.startswith("/slimevr/bone/"):
            m = deserialize_message(data, get_message(tt[topic]))
            o = m.pose.orientation
            bones.setdefault(topic.split("/")[-1], []).append((ts, np.array([o.x, o.y, o.z, o.w])))
        elif topic == "/slimevr/joint_states_raw":
            m = deserialize_message(data, get_message(tt[topic]))
            raw.append((ts, dict(zip(m.name, m.position))))
    return bones, raw


if __name__ == "__main__":
    bones, raw = load()
    np.savez(HERE / "bag_140311.npz",
             **{f"b_{k}_t": np.array([a for a, _ in v]) for k, v in bones.items()},
             **{f"b_{k}_q": np.array([b for _, b in v]) for k, v in bones.items()},
             raw_t=np.array([a for a, _ in raw]),
             raw_names=np.array(list(raw[0][1].keys())),
             raw_q=np.array([list(d.values()) for _, d in raw]))
    print({k: len(v) for k, v in bones.items()}, len(raw))
