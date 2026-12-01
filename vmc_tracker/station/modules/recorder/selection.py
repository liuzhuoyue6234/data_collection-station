"""录制预设、勾选、预检判定（STATION_DESIGN.md 10.2、11.1、12.3）。纯函数，不依赖 ROS。"""

from __future__ import annotations

from pathlib import Path
from typing import Any

import yaml

PROFILES_DIR = Path(__file__).resolve().parents[2] / "config" / "profiles"


def load_profiles(directory: Path = PROFILES_DIR) -> dict[str, dict]:
    """{名字: {label, description, streams, topics}}，extends 已展开（去重保序）。"""
    raw: dict[str, dict] = {}
    for p in sorted(directory.glob("*.yaml")):
        raw[p.stem] = yaml.safe_load(p.read_text(encoding="utf-8")) or {}

    def resolve(name: str, stack: tuple[str, ...] = ()) -> dict:
        if name in stack:
            raise ValueError(f"录制预设 extends 成环：{' → '.join(stack + (name,))}")
        if name not in raw:
            raise ValueError(f"录制预设 {stack[-1] if stack else '?'} 引用了不存在的 {name}")
        p = raw[name]
        base = resolve(p["extends"], stack + (name,)) if p.get("extends") else {"streams": [], "topics": []}
        return {"name": name, "label": p.get("label", name), "description": p.get("description", ""),
                "streams": _uniq(base["streams"] + list(p.get("streams") or [])),
                "topics": _uniq(base["topics"] + list(p.get("topics") or []))}

    return {name: resolve(name) for name in raw}


def _uniq(items: list[str]) -> list[str]:
    seen: set[str] = set()
    return [x for x in items if not (x in seen or seen.add(x))]


def stream_topics(catalog: dict[str, dict], stream_id: str) -> list[str]:
    sid, _, name = stream_id.partition(".")
    return list(((catalog.get(sid) or {}).get("streams") or {}).get(name, {}).get("topics") or [])


def resolve_selection(catalog: dict[str, dict], streams: list[str], topics: list[str]) -> dict[str, Any]:
    """勾选 → 实际要录的话题。

    返回 {topics: [...], skipped: [{stream, reason}], expected_hz: {话题: hz}, owner: {话题: 数据流或 "topics"}}。
    传感器没启用的数据流跳过；期望频率只给数据流的监测话题（同 health 的规则），其余话题只看有没有数据。
    """
    out: list[str] = []
    skipped: list[dict] = []
    expected: dict[str, float] = {}
    owner: dict[str, str] = {}
    for stream_id in streams:
        sid, _, name = stream_id.partition(".")
        sensor = catalog.get(sid)
        stream = ((sensor or {}).get("streams") or {}).get(name)
        if sensor is None or stream is None:
            skipped.append({"stream": stream_id, "reason": "sensors.yaml 里没有这个数据流"})
            continue
        if not sensor.get("enabled", True):
            skipped.append({"stream": stream_id, "reason": f"{sensor.get('label', sid)} 没启用"})
            continue
        mon = monitor_topic(stream)
        for t in stream.get("topics") or []:
            if t not in owner:
                out.append(t)
                owner[t] = stream_id
        if mon and stream.get("hz"):
            expected[mon] = float(stream["hz"])
    for t in topics:
        if t not in owner:
            out.append(t)
            owner[t] = "topics"
    return {"topics": out, "skipped": skipped, "expected_hz": expected, "owner": owner}


def monitor_topic(stream: dict) -> str | None:
    """与 health.monitor_topic 同一规则（纯函数可以跨模块共用，但这里不 import health 模块）。"""
    topics = stream.get("topics") or []
    if stream.get("monitor") is False:
        return None
    if stream.get("monitor"):
        return stream["monitor"]
    for t in topics:
        if t.endswith("camera_info"):
            return t
    return topics[0] if topics else None


def topic_state(rate: float | None, publishers: int, expected_hz: float | None, low_ratio: float) -> str:
    """ok 有数据 / low 低于期望 / quiet 有发布者但这几秒没消息（事件、latched 话题正常） / missing 没有发布者。"""
    if rate is not None and rate > 0:
        if expected_hz and rate < expected_hz * low_ratio:
            return "low"
        return "ok"
    return "quiet" if publishers > 0 else "missing"


def disk_estimate(free_bytes: float, bw_bytes_s: float, reserve_gb: float, min_minutes: float) -> dict[str, Any]:
    """按实测码率估算还能录多久。码率用序列化后的大小（未计 zstd 压缩），偏保守。"""
    usable = free_bytes - reserve_gb * 1e9
    per_min = bw_bytes_s * 60.0
    minutes = (usable / per_min) if per_min > 0 else None
    ok = usable > 0 and (minutes is None or minutes >= min_minutes)
    return {"free_gb": round(free_bytes / 1e9, 1), "mb_per_min": round(per_min / 1e6, 1),
            "minutes_left": None if minutes is None else round(max(minutes, 0.0), 1),
            "reserve_gb": reserve_gb, "min_minutes": min_minutes, "ok": bool(ok)}