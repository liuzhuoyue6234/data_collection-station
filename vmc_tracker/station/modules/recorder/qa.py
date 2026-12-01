"""录完一段后的质检（STATION_DESIGN.md 11.1）：每个话题的条数、频率、最大断档。

后端用系统 python3 + ROS 环境把本文件当子进程跑（读 MCAP 要 rosbag2_py，大文件也不卡后端）：
    python3 station/modules/recorder/qa.py <bag 目录>     参数 JSON 从 stdin 读，结果 JSON 写 stdout
按文件路径跑、只依赖标准库和 rosbag2_py（系统 python3 没有 pydantic，导入 station 包会失败）。
判定逻辑 summarize() 是纯函数，测试直接调。
"""

from __future__ import annotations

import json
import sys
from typing import Any


def summarize(times: dict[str, list[int]], topics: list[str], expected_hz: dict[str, float],
              t_start: float, t_end: float, max_gap_s: float = 0.5, gap_factor: float = 5.0,
              edge_tolerance_s: float = 2.0) -> dict[str, Any]:
    """times：{话题: 接收时刻 ns（系统时钟）}；t_start / t_end：录制起止（time.time()）。

    只对有期望频率的话题查断档（期望频率来自 sensors.yaml，或开始录制时实测在发的话题）：
    间隔超过 max(max_gap_s, gap_factor / hz) 记一次断档；开头晚于 edge_tolerance_s 才有数据、
    结尾提前超过 edge_tolerance_s 没数据也记问题。事件类话题（没有期望频率）只统计条数。
    """
    per: dict[str, dict] = {}
    problems: list[str] = []
    duration = max(t_end - t_start, 1e-6)
    for topic in topics:
        ts = sorted(times.get(topic) or [])
        hz = expected_hz.get(topic)
        info: dict[str, Any] = {"count": len(ts), "expected_hz": hz}
        if ts:
            first, last = ts[0] / 1e9, ts[-1] / 1e9
            span = last - first
            info["rate_hz"] = round((len(ts) - 1) / span, 2) if span > 0 else None
            info["start_delay_s"] = round(first - t_start, 3)
            info["end_gap_s"] = round(t_end - last, 3)
            gaps = [(b - a) / 1e9 for a, b in zip(ts, ts[1:])]
            info["max_gap_s"] = round(max(gaps), 3) if gaps else None
        if hz:
            thr = max(max_gap_s, gap_factor / hz)
            info["gap_threshold_s"] = round(thr, 3)
            if not ts:
                problems.append(f"{topic} 没有消息（期望 {hz:g} Hz）")
            else:
                n = sum(1 for a, b in zip(ts, ts[1:]) if (b - a) / 1e9 > thr)
                info["gaps"] = n
                if n:
                    problems.append(f"{topic} 断档 {n} 次，最长 {info['max_gap_s']:.2f} s")
                if info["start_delay_s"] > edge_tolerance_s:
                    problems.append(f"{topic} 开始 {info['start_delay_s']:.1f} s 后才有数据")
                if info["end_gap_s"] > edge_tolerance_s:
                    problems.append(f"{topic} 结束前 {info['end_gap_s']:.1f} s 就没数据了")
                if info.get("rate_hz") and info["rate_hz"] < hz * 0.6:
                    problems.append(f"{topic} 平均 {info['rate_hz']:.1f} Hz，低于期望 {hz:g} Hz")
        per[topic] = info
    return {"ok": not problems, "problems": problems, "duration_s": round(duration, 2),
            "messages": sum(len(v) for v in times.values()), "topics": per,
            "max_gap_s": {t: v["max_gap_s"] for t, v in per.items() if v.get("max_gap_s") is not None}}


def read_times(bag_dir: str) -> dict[str, list[int]]:
    import rosbag2_py

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag_dir, storage_id="mcap"),
                rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"))
    out: dict[str, list[int]] = {}
    while reader.has_next():
        topic, _, t = reader.read_next()
        out.setdefault(topic, []).append(t)
    return out


def main() -> int:
    if len(sys.argv) < 2:
        print("用法：python3 qa.py <bag 目录>  （参数 JSON 从 stdin 读）", file=sys.stderr)
        return 2
    params = json.loads(sys.stdin.read() or "{}")
    times = read_times(sys.argv[1])
    res = summarize(times, params.get("topics") or sorted(times), params.get("expected_hz") or {},
                    float(params["t_start"]), float(params["t_end"]),
                    float(params.get("max_gap_s", 0.5)), float(params.get("gap_factor", 5.0)),
                    float(params.get("edge_tolerance_s", 2.0)))
    res["unexpected_topics"] = sorted(set(times) - set(params.get("topics") or times))
    print(json.dumps(res, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())