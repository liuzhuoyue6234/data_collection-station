"""SlimeVR 标定验证的判定（STATION_DESIGN.md 7.4），纯函数，只依赖 numpy。

样本 sample：{t, dirs: {部位: base_link 方向}, rot: {部位: 3×3 base_link 全局旋转},
             rel: {部位: 相对胸口的方向（①）}, recv: {"Left"/"Right": {"u", "f"}}（②，可能没有）}
结果：{id, side, pass, err_deg, detail}，err_deg 为 None 表示没采到有效数据。
"""

from __future__ import annotations

import math

import numpy as np

from station.modules.skeleton.geometry import angle_deg, unit

X, Y, Z = np.array([1.0, 0, 0]), np.array([0, 1.0, 0]), np.array([0, 0, 1.0])
ARMS = {"left": ("LEFT_UPPER_ARM", "LEFT_LOWER_ARM", "LEFT_HAND", "Left"),
        "right": ("RIGHT_UPPER_ARM", "RIGHT_LOWER_ARM", "RIGHT_HAND", "Right")}


def elevation_deg(d) -> float:
    return math.degrees(math.asin(max(-1.0, min(1.0, float(unit(d)[2])))))


def _result(id_: str, side: str, err: float | None, limit: float, detail: str = "") -> dict:
    ok = err is not None and err < limit
    return {"id": id_, "side": side, "pass": bool(ok),
            "err_deg": None if err is None else round(float(err), 1), "max_err_deg": limit, "detail": detail}


def static_targets(id_: str, dirs: dict, targets: dict, limit: float) -> list[dict]:
    out = []
    for part, target in targets.items():
        d = dirs.get(part)
        err = angle_deg(d, target) if d is not None else None
        out.append(_result(f"{id_}.{part.lower()}", part.split("_")[0].lower(), err, limit,
                           "" if d is not None else f"没有 {part} 的数据"))
    return out


PART_NAMES = {"LEFT_UPPER_ARM": "左大臂", "LEFT_LOWER_ARM": "左小臂",
              "RIGHT_UPPER_ARM": "右大臂", "RIGHT_LOWER_ARM": "右小臂", "CHEST": "胸口"}


def heading_deg(a, b) -> float | None:
    """两个方向水平投影之间的夹角；任一个太竖直（水平分量 < 0.3）时求不出，返回 None。"""
    ha, hb = np.array([a[0], a[1]], dtype=float), np.array([b[0], b[1]], dtype=float)
    na, nb = float(np.linalg.norm(ha)), float(np.linalg.norm(hb))
    if na < 0.3 or nb < 0.3:
        return None
    return math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(ha, hb)) / (na * nb)))))


def tpose_targets(id_: str, dirs: dict, targets: dict, max_heading: float, max_elev: float) -> list[dict]:
    """T 姿：水平朝向看 mounting 有没有生效（err_deg），仰角看姿势本身（超了也判不通过，但提示不同）。

    Mounting reset 只改绕竖直轴的 yaw，不改仰角；在做 reset 的那个姿势下，SlimeVR 会把每根骨骼的水平朝向
    对到侧向。所以 reset 后马上看，水平朝向偏了 = mounting 没生效；仰角偏了 = 手臂没抬平。
    """
    out = []
    for part, target in targets.items():
        d = dirs.get(part)
        side = part.split("_")[0].lower()
        if d is None:
            out.append(_result(f"{id_}.{part.lower()}", side, None, max_heading, f"没有 {part} 的数据"))
            continue
        el, el_t = elevation_deg(d), elevation_deg(target)
        h = heading_deg(d, target)
        if h is None:
            out.append(_result(f"{id_}.{part.lower()}", side, None, max_heading,
                               f"仰角 {el:.0f}°，太竖直，求不出水平朝向（手臂没抬平）"))
            continue
        res = _result(f"{id_}.{part.lower()}", side, h, max_heading, f"水平朝向偏 {h:.1f}°、仰角 {el:+.0f}°")
        if abs(el - el_t) >= max_elev:
            res["pass"] = False
            res["detail"] += f"（仰角超过 ±{max_elev:.0f}°，手臂没抬平）"
        out.append(res)
    return out


def elevation_gate(dirs: dict, max_elev: float) -> str | None:
    """T 姿门槛：各臂骨骼仰角都在 ±max_elev 内。Mounting 只改 yaw 不改仰角，所以 reset 之前也能判。"""
    bad = [f"{PART_NAMES.get(p, p)}仰角 {elevation_deg(d):+.0f}°" for p, d in dirs.items()
           if p != "CHEST" and abs(elevation_deg(d)) > max_elev]
    return "手臂没抬平：" + "，".join(bad) if bad else None


def window_drift_deg(samples: list[dict], parts) -> float:
    """一段采样里，各骨骼方向偏离自身均值的最大角度。"""
    mean = mean_dirs(samples, parts)
    return max((angle_deg(s["dirs"][p], mean[p]) for s in samples for p in mean if p in s["dirs"]), default=0.0)


def elevation_change_deg(before: dict, after: dict) -> float:
    """reset 前后仰角的最大变化。Mounting reset 不改仰角，变了说明人在 reset 后动了。"""
    return max((abs(elevation_deg(before[p]) - elevation_deg(after[p])) for p in before
                if p in after and p != "CHEST"), default=0.0)


def mean_dirs(samples: list[dict], parts) -> dict:
    out = {}
    for p in parts:
        vs = [s["dirs"][p] for s in samples if p in s["dirs"]]
        if vs:
            out[p] = unit(np.mean(vs, axis=0))
    return out


def arm_change_deg(before: dict, after: dict) -> float:
    return max((angle_deg(before[p], after[p]) for p in before if p in after), default=0.0)


def forward_raise(samples: list[dict], cfg: dict) -> list[dict]:
    out = []
    tol, need, limit = cfg["elevation_tol_deg"], cfg.get("min_samples", 10), cfg["max_err_deg"]
    for side, (upper, lower, _, _) in ARMS.items():
        good = [s for s in samples if upper in s["dirs"] and abs(elevation_deg(s["dirs"][upper])) < tol]
        if len(good) < need:
            out.append(_result(f"forward_raise.{side}", side, None, limit,
                               f"只有 {len(good)} 帧大臂接近水平，没检测到前平举"))
            continue
        eu = float(np.median([angle_deg(s["dirs"][upper], X) for s in good]))
        ef = float(np.median([angle_deg(s["dirs"][lower], X) for s in good if lower in s["dirs"]]))
        out.append(_result(f"forward_raise.{side}", side, max(eu, ef), limit,
                           f"大臂 {eu:.1f}°、小臂 {ef:.1f}°（与 +X）"))
    return out


def elbow_flex(samples: list[dict], cfg: dict) -> list[dict]:
    out = []
    tol, limit = cfg["elevation_tol_deg"], cfg["max_err_deg"]
    for side, (upper, lower, _, _) in ARMS.items():
        good = [s for s in samples if upper in s["dirs"] and lower in s["dirs"]
                and abs(elevation_deg(s["dirs"][upper])) < tol]
        if len(good) < 10:
            out.append(_result(f"elbow_flex.{side}", side, None, limit, "大臂没有保持水平"))
            continue
        bends = [angle_deg(s["dirs"][upper], s["dirs"][lower]) for s in good]
        span = max(bends) - min(bends)
        if span < cfg["min_elbow_range_deg"]:
            out.append(_result(f"elbow_flex.{side}", side, None, limit,
                               f"屈肘幅度只有 {span:.0f}°，少于 {cfg['min_elbow_range_deg']:.0f}°"))
            continue
        offs = []
        for s in good:
            n = np.cross(unit(s["dirs"][upper]), Z)
            if np.linalg.norm(n) < 1e-3:
                continue
            offs.append(math.degrees(math.asin(min(1.0, abs(float(np.dot(unit(s["dirs"][lower]), unit(n))))))))
        err = float(np.percentile(offs, 95)) if offs else None
        out.append(_result(f"elbow_flex.{side}", side, err, limit, f"屈肘幅度 {span:.0f}°"))
    return out


def _rot_axis_angle(r: np.ndarray) -> tuple[np.ndarray, float]:
    ang = math.acos(max(-1.0, min(1.0, (np.trace(r) - 1) / 2)))
    axis = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])
    return unit(axis), math.degrees(ang)


def forearm_twist(samples: list[dict], cfg: dict) -> list[dict]:
    out = []
    limit = cfg["max_err_deg"]
    for side, (_, lower, hand, _) in ARMS.items():
        good = [s for s in samples if hand in s["rot"] and lower in s["dirs"]]
        if len(good) < 10:
            out.append(_result(f"forearm_twist.{side}", side, None, limit, "没有手和小臂的数据"))
            continue
        f_mean = unit(np.mean([s["dirs"][lower] for s in good], axis=0))
        drift = max(angle_deg(s["dirs"][lower], f_mean) for s in good)
        r0 = good[0]["rot"][hand]
        errs, span = [], 0.0
        for s in good[1:]:
            axis, ang = _rot_axis_angle(s["rot"][hand] @ r0.T)
            span = max(span, ang)
            if ang > 30.0:
                a = angle_deg(axis, f_mean)
                errs.append(min(a, 180.0 - a))
        if span < cfg["min_twist_deg"]:
            out.append(_result(f"forearm_twist.{side}", side, None, limit,
                               f"手只转了 {span:.0f}°，少于 {cfg['min_twist_deg']:.0f}°"))
            continue
        err = float(np.median(errs)) if errs else None
        detail = f"转动 {span:.0f}°，小臂方向变化 {drift:.0f}°"
        res = _result(f"forearm_twist.{side}", side, err, limit, detail)
        if drift > cfg.get("max_forearm_drift_deg", 180.0):
            res["pass"] = False
            res["detail"] += f"（超过 {cfg['max_forearm_drift_deg']:.0f}°）"
        out.append(res)
    return out


def bow(samples: list[dict], cfg: dict) -> list[dict]:
    limit = cfg["max_err_deg"]
    ups = [-unit(s["dirs"]["CHEST"]) for s in samples if "CHEST" in s["dirs"]]
    tilted = [u for u in ups if angle_deg(u, Z) >= cfg["min_tilt_deg"]]
    if len(tilted) < 5:
        best = max((angle_deg(u, Z) for u in ups), default=0.0)
        return [_result("bow", "center", None, limit, f"胸口最多只前倾了 {best:.0f}°")]
    lat = []
    backward = 0
    for u in tilted:
        if u[0] <= 0:
            backward += 1
        lat.append(math.degrees(math.atan2(abs(float(u[1])), max(1e-6, float(u[0])))))
    err = float(np.median(lat))
    res = _result("bow", "center", err, limit, f"前倾最大 {max(angle_deg(u, Z) for u in tilted):.0f}°")
    if backward > len(tilted) / 2:
        res["pass"] = False
        res["detail"] += "；胸口朝后倒（胸部 mounting 可能反了）"
    return [res]


def compare(samples: list[dict], cfg: dict) -> list[dict]:
    """①（SlimeVR 相对胸口）与 ②（vmc_receiver human_dirs）的方向差，95 分位。"""
    out = []
    limit = cfg["max_err_deg"]
    for side, (upper, lower, _, key) in ARMS.items():
        diffs = []
        for s in samples:
            r = (s.get("recv") or {}).get(key)
            if not r or upper not in s["rel"] or lower not in s["rel"]:
                continue
            diffs.append(max(angle_deg(s["rel"][upper], r["u"]), angle_deg(s["rel"][lower], r["f"])))
        if len(diffs) < 10:
            out.append(_result(f"receiver_compare.{side}", side, None, limit,
                               "没有 /slimevr/human_dirs（vmc_receiver 没在运行？）"))
            continue
        out.append(_result(f"receiver_compare.{side}", side, float(np.percentile(diffs, 95)), limit,
                           f"{len(diffs)} 帧"))
    return out


EVALUATORS = {"forward_raise": forward_raise, "elbow_flex": elbow_flex, "forearm_twist": forearm_twist,
              "bow": bow, "compare": compare}
