#!/usr/bin/env python3
"""把录包里的逆解原值（joint_states_raw）原样喂给节点的 _retarget，离线复现下发命令。

和录包里的 arm_target_q 对照，统计每拍走了哪条防穿模分支、命令落后逆解多少。
用法：python3 analysis/replay_20261018.py [vmc_receiver.py] [bag] [t_end]
"""
import sys
import threading
import time
import types
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

HERE = Path(__file__).resolve().parent
SRC = Path(sys.argv[1]) if len(sys.argv) > 1 else HERE.parent / "vmc_receiver.py"
BAG = Path(sys.argv[2]) if len(sys.argv) > 2 else HERE.parent / "vmc_20261018_155656"
T_END = float(sys.argv[3]) if len(sys.argv) > 3 else 58.0

ns = {}
exec(compile(SRC.read_text().replace('if __name__ == "__main__":\n    main()\n', ""), str(SRC), "exec"), ns)
ArmIK, URDF_PATH, BodyCollision, JointCurve = ns["ArmIK"], ns["URDF_PATH"], ns["BodyCollision"], ns["JointCurve"]
Node = ns["SlimeVRToJointStateNode"]
IK_HZ, CMD_HZ = ns["IK_HZ"], ns["CMD_HZ"]
JOINT_POS_MARGIN = ns["JOINT_POS_MARGIN"]


class Clock:
    t = 0.0

    def monotonic(self):
        return self.t

    def perf_counter(self):
        return time.perf_counter()


clock = Clock()
ns["time"] = types.SimpleNamespace(monotonic=clock.monotonic, perf_counter=clock.perf_counter)

arms = {s: ArmIK(s, URDF_PATH) for s in ("Left", "Right")}
col = BodyCollision(arms, URDF_PATH)

r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=str(BAG), storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
tt = {t.name: t.type for t in r.get_all_topics_and_types()}
raw, cmd = [], {"Left": [], "Right": []}
t0 = None
while r.has_next():
    topic, data, t = r.read_next()
    t0 = t if t0 is None else t0
    ts = (t - t0) / 1e9
    if ts > T_END:
        break
    if topic == "/slimevr/joint_states_raw":
        m = deserialize_message(data, get_message(tt[topic]))
        d = dict(zip(m.name, m.position))
        raw.append((ts, {s: np.array([d[n] for n in arms[s].joint_names]) for s in arms}))
    elif topic in ("/arm_target_q", "/left/arm_target_q"):
        m = deserialize_message(data, get_message(tt[topic]))
        side = "Right" if topic == "/arm_target_q" else "Left"
        q = np.zeros(7)
        q[arms[side].sdk_perm] = m.data
        cmd[side].append((ts, q))

fake = types.SimpleNamespace(
    _lock=threading.Lock(), _mode="run", _collider=col,
    _touch={s: 0 for s in arms}, _held={s: 0 for s in arms}, _step="ok", _in_contact=False,
    _curve={}, _wp_q={}, _wp_t={}, arms=arms,
)
fake._clip_margin = lambda side, q: Node._clip_margin(fake, side, q)
fake._waypoint_velocity = lambda side, q, now: Node._waypoint_velocity(fake, side, q, now)
tc0 = {s: cmd[s][0][1] for s in arms}
for s in arms:
    fake._curve[s] = JointCurve(tc0[s])
    fake._wp_q[s] = tc0[s].copy()
    fake._wp_t[s] = 0.0
    arms[s].q = raw[0][1][s].copy()

# 每拍记录：分支、命令与逆解的最大关节差
log = []
orig_clear, orig_limit, orig_seg = col.clear, col.limit, col.segment_ok
state = {}


def clear(*a, **k):
    v = orig_clear(*a, **k)
    state["clear"] = v
    return v


def limit(q0, q1, chunk=4):
    out = orig_limit(q0, q1, chunk)
    span = max(float(np.max(np.abs(np.asarray(q1[s]) - q0[s]))) for s in q0)
    state["limit"] = {s: (bool(h), bool(sh), float(np.max(np.abs(q - q0[s])))) for s, (q, h, sh) in out.items()}
    state["span"] = span
    return out


col.clear, col.limit = clear, limit
for i, (ts, q_raw) in enumerate(raw):
    clock.t = ts
    state.clear()
    specs = {}
    for s in arms:
        qp = fake._clip_margin(s, arms[s].joint_filter.apply(q_raw[s], t=ts))
        specs[s] = (qp, fake._waypoint_velocity(s, qp, ts))
    held0 = dict(fake._held)
    tic = time.perf_counter()
    Node._retarget(fake, specs, "run")
    ms = (time.perf_counter() - tic) * 1e3
    nxt = raw[i + 1][0] if i + 1 < len(raw) else ts + 1 / IK_HZ
    qc = {}
    for s, c in fake._curve.items():
        q, _ = c.sample(nxt)
        c.q = fake._clip_margin(s, q)
        qc[s] = c.q.copy()
    log.append((ts, {s: float(np.degrees(np.max(np.abs(qc[s] - specs[s][0])))) for s in arms},
                state.get("clear"), state.get("limit"), state.get("span"),
                {s: fake._held[s] > held0[s] for s in arms}, fake._step, ms, qc))

print(" t     | 差 L/R deg       | clear | span deg | limit L (hit,short,步长deg) R      | held L/R | ms")
for lo in np.arange(0.0, T_END, 0.5):
    rows = [x for x in log if lo <= x[0] < lo + 0.5]
    if not rows:
        continue
    x = rows[len(rows) // 2]
    ts, d, c, lim, span, held, step, ms, _ = x
    n_clear = sum(1 for y in rows if y[2])
    n_held = sum(1 for y in rows if any(y[5].values()))
    lim_s = " ".join(f"{s[0]}({int(v[0])},{int(v[1])},{v[2]*57.3:4.1f})" for s, v in (lim or {}).items())
    print(f"{ts:5.1f} | {d['Left']:6.1f}/{d['Right']:6.1f} | {n_clear:3d}/{len(rows):3d} | "
          f"{(span or 0)*57.3:6.1f} | {lim_s:34s} | held {n_held:3d} | {np.mean([y[7] for y in rows]):4.1f}")

for s in arms:
    tc = np.array([a for a, _ in cmd[s]])
    qb = np.array([b for _, b in cmd[s]])
    e = []
    for ts, *_, qc in log:
        k = min(np.searchsorted(tc, ts), len(tc) - 1)
        e.append(np.degrees(np.max(np.abs(qb[k] - qc[s]))))
    e = np.array(e)
    print(f"{s}: 复现命令 vs 录包命令 中位 {np.median(e):.1f}°  95% {np.percentile(e, 95):.1f}°")
    ts_all = np.array([x[0] for x in log])
    print("   " + "  ".join(f"{t:.0f}s:{e[np.searchsorted(ts_all, t)]:.0f}" for t in np.arange(0.5, T_END - 0.5, 1.0)))
