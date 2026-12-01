#!/usr/bin/env python3
"""实时复现：真实时钟 + 500 Hz 下发线程 + 120 Hz 逆解线程，跑节点的 _retarget。

离线固定步长的仿真看不到“规划耗时吃掉曲线时间”的问题，这里按真机节点的线程结构跑：
逆解线程每拍先花 IK_COST_MS（模拟解析解 + 发 TF），再进 _retarget；下发线程照常 500 Hz 采样。
场景 home：从录包 vmc_20261018_155656 的 66.08 s 命令状态回停靠。
场景 jump：从录包 4.4 s 的命令状态，目标直接换成 6.0 s 的逆解（上举时的大幅换支）。

用法：python3 analysis/realtime_home.py [vmc_receiver.py] [IK_COST_MS]
"""
import inspect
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
IK_COST_MS = float(sys.argv[2]) if len(sys.argv) > 2 else 4.0
BAG = HERE.parent / "vmc_20261018_155656"

ns = {}
exec(compile(SRC.read_text().replace('if __name__ == "__main__":\n    main()\n', ""), str(SRC), "exec"), ns)
ArmIK, URDF_PATH, BodyCollision, JointCurve = ns["ArmIK"], ns["URDF_PATH"], ns["BodyCollision"], ns["JointCurve"]
Node = ns["SlimeVRToJointStateNode"]
IK_HZ, CMD_HZ = ns["IK_HZ"], ns["CMD_HZ"]
JOINT_POS_MARGIN = ns["JOINT_POS_MARGIN"]
takes_now = "now" in inspect.signature(Node._retarget).parameters

arms = {s: ArmIK(s, URDF_PATH) for s in ("Left", "Right")}
col = BodyCollision(arms, URDF_PATH)

r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=str(BAG), storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
tt = {t.name: t.type for t in r.get_all_topics_and_types()}
cmd = {"Left": [], "Right": []}
raw = []
t0 = None
while r.has_next():
    topic, data, t = r.read_next()
    t0 = t if t0 is None else t0
    ts = (t - t0) / 1e9
    if topic in ("/arm_target_q", "/left/arm_target_q"):
        m = deserialize_message(data, get_message(tt[topic]))
        side = "Right" if topic == "/arm_target_q" else "Left"
        q = np.zeros(7)
        q[arms[side].sdk_perm] = m.data
        cmd[side].append((ts, q))
    elif topic == "/slimevr/joint_states_raw":
        m = deserialize_message(data, get_message(tt[topic]))
        d = dict(zip(m.name, m.position))
        raw.append((ts, {s: np.array([d[n] for n in arms[s].joint_names]) for s in arms}))


def at(series, t):
    for ts, q in series:
        if ts >= t:
            return q


def run(name, q_start, q_goal, mode, t_max=15.0):
    fake = types.SimpleNamespace(
        _lock=threading.Lock(), _mode=mode, _collider=col,
        _touch={s: 0 for s in arms}, _held={s: 0 for s in arms}, _step="ok", _in_contact=False,
        _curve={s: JointCurve(q_start[s]) for s in arms}, arms=arms,
    )
    fake._clip_margin = lambda side, q: Node._clip_margin(fake, side, q)
    stop = threading.Event()
    trace = []

    def cmd_loop():
        period = 1.0 / CMD_HZ
        nxt = time.perf_counter()
        while not stop.is_set():
            now = time.monotonic()
            with fake._lock:
                row = {}
                for s, c in fake._curve.items():
                    q, _ = c.sample(now)
                    c.q = fake._clip_margin(s, q)
                    row[s] = c.q.copy()
            trace.append((now, row))
            nxt += period
            d = nxt - time.perf_counter()
            if d > 0:
                stop.wait(d)
            else:
                nxt = time.perf_counter()

    th = threading.Thread(target=cmd_loop, daemon=True)
    t_start = time.monotonic()
    th.start()
    period = 1.0 / IK_HZ
    nxt = time.perf_counter()
    ticks = skips = 0
    tick_ms = []
    done = None
    while time.monotonic() - t_start < t_max:
        tic = time.perf_counter()
        now = time.monotonic()
        time.sleep(IK_COST_MS * 1e-3)
        specs = {s: (fake._clip_margin(s, q_goal[s]), np.zeros(7)) for s in arms}
        if takes_now:
            Node._retarget(fake, specs, now, mode)
        else:
            Node._retarget(fake, specs, mode)
        ticks += 1
        tick_ms.append((time.perf_counter() - tic) * 1e3)
        with fake._lock:
            err = max(float(np.max(np.abs(fake._curve[s].q - specs[s][0]))) for s in arms)
        if err < np.radians(1.0) and done is None:
            done = time.monotonic() - t_start
            break
        nxt += period
        d = nxt - time.perf_counter()
        if d > 0:
            time.sleep(d)
        else:
            skips += 1
            nxt = time.perf_counter()
    stop.set()
    th.join()
    tq = np.array([a for a, _ in trace])
    jumps = []
    for s in arms:
        Q = np.array([row[s] for _, row in trace])
        jumps.append(np.degrees(np.max(np.abs(np.diff(Q, axis=0)))) if len(Q) > 1 else 0.0)
    gap0 = max(np.degrees(np.max(np.abs(q_start[s] - q_goal[s]))) for s in arms)
    # 下发曲线比起点更深多少（mm）：与 BodyCollision 的判定同一口径。
    Q = {s: np.array([q_start[s]] + [row[s] for _, row in trace[::2]]) for s in arms}
    deeper = 0.0
    for V in [col.arm_violation(s, Q[s]) for s in arms] + [col.pair_violation(Q["Left"], Q["Right"])]:
        deeper = max(deeper, float(np.max(V - np.maximum(V[0], 0.0))))
    print(f"{name:6s} 起点差 {gap0:5.1f}°  到位 {('%.2f s' % done) if done else '未到（%.1f s）' % t_max}  "
          f"拍 {ticks} 超时 {skips}  每拍 {np.mean(tick_ms):.1f}/{np.max(tick_ms):.1f} ms  "
          f"下发相邻两点最大跳 {max(jumps):.2f}°  比起点更深 {deeper * 1e3:.1f} mm  "
          f"touch {fake._touch} hold {fake._held}")


print(f"{SRC.name}  模拟逆解耗时 {IK_COST_MS:.1f} ms")
run("home", {s: at(cmd[s], 66.08) for s in arms}, {s: arms[s].q_safe for s in arms}, "home")
run("jump", {s: at(cmd[s], 4.4) for s in arms}, at(raw, 6.0), "run")
# 撞身体：从停靠姿态直接冲向一个插进躯干 5 cm 以上、离停靠约 60° 的姿态（固定种子随机找）。
rng = np.random.default_rng(0)
q_in = {}
for s in arms:
    a = arms[s]
    for _ in range(20000):
        q = a.q_safe + rng.uniform(-1.0, 1.0, 7) * np.radians([60, 60, 60, 60, 0, 0, 0])
        q = np.clip(q, a.ik.lower + JOINT_POS_MARGIN, a.ik.upper - JOINT_POS_MARGIN)
        if float(col.arm_violation(s, q[None]).max()) > 0.06:
            q_in[s] = q
            break
print("撞身体目标侵入 " + " ".join(f"{s} {col.arm_violation(s, q_in[s][None]).max() * 1e3:.0f} mm" for s in arms))
run("body", {s: arms[s].q_safe for s in arms}, q_in, "run", t_max=1.5)
