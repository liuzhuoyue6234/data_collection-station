"""手套标定的计算、检查和预览映射（STATION_DESIGN.md 8.5），纯函数。

规则与 ~/projects/1/teleop-udp.py 的 CalibrationManager 一致，写出的 JSON 脚本不用改就能读：
  序号 % 4 == 0 的通道是侧摆：min = 手指并拢，max = 手指张开；
  其余是屈伸：min = 手掌伸直，max = 握拳；calib_straight = 伸直时的均值。
拇指精细标定（可选）只改通道 0–3：1–3 的 min/max 用拇指伸直 / 弯曲，0 用拇指内收 / 外展。
预览映射照抄脚本里两只手各自的换算（不含 EMA 和死区），输出手的原始量：因时 0–1000、Linker 0–255。
"""

from __future__ import annotations

import math

ADC_COUNT = 20
STEPS = [
    {"id": "straight", "title": "手掌伸直", "instructions": "手掌完全摊平，手指自然向前伸直，保持不动。"},
    {"id": "fist", "title": "握拳", "instructions": "用力握紧拳头，保持不动。"},
    {"id": "yaw_in", "title": "手指并拢", "instructions": "手掌摊平，五指用力并拢（侧摆内收），保持不动。"},
    {"id": "yaw_out", "title": "手指张开", "instructions": "手掌摊平，五指用力张开（侧摆外展），保持不动。"},
]
THUMB_STEPS = [
    {"id": "thumb_straight", "title": "拇指伸直", "instructions": "拇指完全摊平、自然向前伸直。"},
    {"id": "thumb_fist", "title": "拇指弯曲", "instructions": "拇指用力往下弯曲。"},
    {"id": "thumb_yaw_in", "title": "拇指内收", "instructions": "拇指用力向掌心内收。"},
    {"id": "thumb_yaw_out", "title": "拇指外展", "instructions": "拇指用力向外张开。"},
]
GESTURES = [
    {"id": "fist", "title": "握拳 → 全部闭合"},
    {"id": "open", "title": "张开 → 全部张开"},
    {"id": "fingers", "title": "逐指弯曲（食指、中指、无名指、小指依次）→ 只有对应手指动"},
    {"id": "pinch", "title": "拇指对捏食指"},
]


def is_lateral(ch: int) -> bool:
    return ch % 4 == 0


def stats(frames: list[list[float]]) -> tuple[list[float], list[float]]:
    """→ (均值, 标准差)，各 20 个。"""
    n = len(frames)
    if n == 0:
        return [0.0] * ADC_COUNT, [0.0] * ADC_COUNT
    mean = [sum(f[i] for f in frames) / n for i in range(ADC_COUNT)]
    std = [math.sqrt(sum((f[i] - mean[i]) ** 2 for f in frames) / n) for i in range(ADC_COUNT)]
    return [round(v, 2) for v in mean], [round(v, 2) for v in std]


def compute(means: dict[str, list[float]], base: dict | None = None) -> dict:
    """四步均值 → 标定。有拇指四步时在其上覆盖通道 0–3。base 是只做拇指时的旧标定。"""
    if all(k in means for k in ("straight", "fist", "yaw_in", "yaw_out")):
        mn, mx = [0.0] * ADC_COUNT, [0.0] * ADC_COUNT
        for i in range(ADC_COUNT):
            if is_lateral(i):
                mn[i], mx[i] = means["yaw_in"][i], means["yaw_out"][i]
            else:
                mn[i], mx[i] = means["straight"][i], means["fist"][i]
        out = {"calib_min": mn, "calib_max": mx, "calib_straight": list(means["straight"])}
    elif base is not None:
        out = {k: list(base.get(k) or [0.0] * ADC_COUNT) for k in ("calib_min", "calib_max", "calib_straight")}
    else:
        raise ValueError("缺少四步标定数据")
    if all(k in means for k in ("thumb_straight", "thumb_fist", "thumb_yaw_in", "thumb_yaw_out")):
        for i in range(4):
            out["calib_straight"][i] = means["thumb_straight"][i]
        for i in (1, 2, 3):
            out["calib_min"][i] = means["thumb_straight"][i]
            out["calib_max"][i] = means["thumb_fist"][i]
        out["calib_min"][0] = means["thumb_yaw_in"][0]
        out["calib_max"][0] = means["thumb_yaw_out"][0]
    return out


def check(calib: dict, step_stds: dict[str, list[float]], channels: list[int], old: dict | None,
          cfg: dict, script_min: float) -> list[dict]:
    """8.5 的检查表。每项 {id, level: ok/warn/error, text}。"""
    out = []
    std_max = float(cfg.get("max_std_adc", 15.0))
    for step, std in step_stds.items():
        bad = [ch for ch in channels if std[ch] > std_max]
        out.append({"id": f"stable.{step}", "level": "error" if bad else "ok",
                    "text": (f"{step} 时通道 {bad} 抖动超过 {std_max:.0f} ADC，手没保持住，重做这一步"
                             if bad else f"{step} 稳定")})
    warn_span = cfg.get("warn_span", {"flex": 100, "lateral": 50})
    for ch in channels:
        span = abs(calib["calib_max"][ch] - calib["calib_min"][ch])
        kind = "lateral" if is_lateral(ch) else "flex"
        if span < script_min:
            out.append({"id": f"span.{ch}", "level": "error",
                        "text": f"通道 {ch} 行程 {span:.0f} ADC，低于脚本下限 {script_min:.0f}：这根手指不会动，检查佩戴或线路"})
        elif span < float(warn_span.get(kind, 0)):
            out.append({"id": f"span.{ch}", "level": "warn",
                        "text": f"通道 {ch}（{'侧摆' if kind == 'lateral' else '屈伸'}）行程只有 {span:.0f} ADC"})
        else:
            out.append({"id": f"span.{ch}", "level": "ok", "text": f"通道 {ch} 行程 {span:.0f} ADC"})
    if old and isinstance(old.get("calib_min"), list) and isinstance(old.get("calib_max"), list):
        for ch in channels:
            if is_lateral(ch):
                continue
            new_d = calib["calib_max"][ch] - calib["calib_min"][ch]
            old_d = float(old["calib_max"][ch]) - float(old["calib_min"][ch])
            if abs(old_d) > script_min and abs(new_d) > script_min and (new_d > 0) != (old_d > 0):
                out.append({"id": f"direction.{ch}", "level": "error",
                            "text": f"通道 {ch} 握拳相对伸直的变化方向和旧标定相反：可能做反了动作"})
    return out


def _inspire(adc: float, c_min: float, c_max: float, c_straight: float | None) -> float:
    span = c_max - c_min
    if abs(span) < 20.0:
        return 0.0
    lo, hi = min(c_min, c_max), max(c_min, c_max)
    p = (max(lo, min(adc, hi)) - c_min) / span
    p = max(0.0, min(1.0, p))
    if c_straight is not None and abs(c_straight - c_min) < abs(c_straight - c_max):
        return (1.0 - p) * 1000.0
    return p * 1000.0


def _linker(adc: float, ch: int, c_min: float, c_max: float) -> float:
    if abs(c_max - c_min) < 10.0:
        return 128.0 if is_lateral(ch) else 255.0
    lo, hi = min(c_min, c_max), max(c_min, c_max)
    p = (max(lo, min(adc, hi)) - c_min) / (c_max - c_min)
    p = max(0.0, min(1.0, p))
    return p * 255.0 if is_lateral(ch) else (1.0 - p) * 255.0


def preview(adc: list[float], calib: dict, channels: list[int], mapping: str) -> list[float]:
    """手套 ADC → 手的原始量（按 channels 顺序），与遥操脚本同一换算。"""
    mn, mx = calib["calib_min"], calib["calib_max"]
    st = calib.get("calib_straight")
    out = []
    for ch in channels:
        if mapping == "inspire":
            out.append(round(_inspire(adc[ch], mn[ch], mx[ch], st[ch] if st else None), 1))
        else:
            out.append(round(_linker(adc[ch], ch, mn[ch], mx[ch]), 1))
    return out