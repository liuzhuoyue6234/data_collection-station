"""一段演示的目录、元数据（episode.json）和列表（STATION_DESIGN.md 11.2、11.3）。纯函数，不依赖 ROS。"""

from __future__ import annotations

import hashlib
import json
import re
import subprocess
from pathlib import Path
from typing import Any

EPISODE_FILE = "episode.json"
DISCARD_DIR = "_discarded"
_BAD = re.compile(r"[^\w\-.\u4e00-\u9fff]+")
_LAUNCH_ARG = re.compile(r"DeclareLaunchArgument\(\s*['\"]([\w\-]+)['\"]\s*,\s*default_value\s*=\s*['\"]([^'\"]*)['\"]")


def safe_name(text: str) -> str:
    """任务名 → 目录名：保留中文、字母数字、- _ .，其余换成 _。"""
    name = _BAD.sub("_", (text or "").strip()).strip("._")
    return name[:80]


def sha256_file(path: str | Path) -> str | None:
    try:
        h = hashlib.sha256()
        with open(path, "rb") as f:
            for chunk in iter(lambda: f.read(1 << 20), b""):
                h.update(chunk)
        return h.hexdigest()
    except OSError:
        return None


def launch_defaults(path: str | Path) -> dict[str, str]:
    """launch 文件里 DeclareLaunchArgument 的默认值。"""
    try:
        text = Path(path).read_text(encoding="utf-8")
    except OSError:
        return {}
    return {m.group(1): m.group(2) for m in _LAUNCH_ARG.finditer(text)}


def launch_params(launch_file: str | Path, cmd: list[str]) -> dict[str, str]:
    """默认值 + 命令行里的 name:=value 覆盖（station 实际传给 ros2 launch 的）。"""
    out = launch_defaults(launch_file)
    for arg in cmd or []:
        if ":=" in arg and not arg.startswith("-"):
            k, _, v = arg.partition(":=")
            out[k] = v
    return out


def git_version(repo: str | Path) -> dict[str, Any]:
    def git(*args: str) -> str | None:
        try:
            r = subprocess.run(["git", "-C", str(repo), *args], capture_output=True, text=True, timeout=5)
        except (OSError, subprocess.TimeoutExpired):
            return None
        return r.stdout.strip() if r.returncode == 0 else None

    commit = git("rev-parse", "HEAD")
    status = git("status", "--porcelain", "--untracked-files=no")
    return {"commit": commit, "dirty": bool(status) if status is not None else None}


def code_version(repo: str | Path, files: list[str]) -> dict[str, Any]:
    return {"git": git_version(repo),
            "files": {Path(f).name: sha256_file(f) for f in files}}


def glove_files(hands: dict[str, dict]) -> dict[str, dict]:
    out = {}
    for hand, h in hands.items():
        p = h.get("calib_file")
        if not p:
            continue
        st = Path(p).stat() if Path(p).is_file() else None
        out[hand] = {"path": p, "sha256": sha256_file(p) if st else None,
                     "mtime": st.st_mtime if st else None}
    return out


def latest_glove_calib(calib_dir: str | Path) -> str | None:
    """最近一次保存成功的手套标定记录（data/calibrations/glove_*.json，saved 为真）。"""
    for p in sorted(Path(calib_dir).glob("glove_*.json"), reverse=True):
        try:
            if json.loads(p.read_text(encoding="utf-8")).get("saved"):
                return p.stem
        except (OSError, ValueError):
            continue
    return None


def hands_summary(hands: dict[str, dict], transport: str | None) -> dict[str, Any]:
    keys = ("label", "model", "arm_side", "serial", "teleop_channel", "glove_dev_id", "glove_serial")
    return {"transport": transport, **{hand: {k: h.get(k) for k in keys if k in h} for hand, h in hands.items()}}


def devices_summary(catalog: dict[str, dict]) -> dict[str, Any]:
    out = {}
    for sid, s in catalog.items():
        dev = {k: v for k, v in (s.get("device") or {}).items() if k in ("kind", "serial", "host", "path", "vid", "pid")}
        out[sid] = {"label": s.get("label", sid), "enabled": s.get("enabled", True), **dev}
    return out


def bag_files(bag_dir: str | Path) -> dict[str, Any]:
    d = Path(bag_dir)
    files = [{"name": p.name, "size": p.stat().st_size} for p in sorted(d.glob("*.mcap"))] if d.is_dir() else []
    return {"dir": str(d), "files": files, "size_bytes": sum(f["size"] for f in files),
            "metadata_yaml": (d / "metadata.yaml").is_file()}


def dir_size(path: str | Path) -> int:
    d = Path(path)
    if not d.is_dir():
        return 0
    total = 0
    for p in d.iterdir():
        try:
            total += p.stat().st_size
        except OSError:
            pass
    return total


def write_episode(bag_dir: str | Path, data: dict) -> Path:
    p = Path(bag_dir) / EPISODE_FILE
    tmp = p.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2, default=str), encoding="utf-8")
    tmp.replace(p)
    return p


def read_episode(bag_dir: str | Path) -> dict | None:
    try:
        return json.loads((Path(bag_dir) / EPISODE_FILE).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def list_episodes(root: str | Path, limit: int = 20) -> list[dict]:
    """root/<任务>/<时间>/episode.json，按时间倒序。不含 _discarded。"""
    r = Path(root)
    if not r.is_dir():
        return []
    items = []
    for ep in r.glob(f"*/*/{EPISODE_FILE}"):
        if ep.parts[-3] == DISCARD_DIR:
            continue
        items.append(ep)
    items.sort(key=lambda p: p.parent.name, reverse=True)
    out = []
    for ep in items[:limit]:
        d = read_episode(ep.parent) or {}
        qa = d.get("qa") or {}
        out.append({"episode_id": d.get("episode_id"), "dir": str(ep.parent), "task": d.get("task"),
                    "label": d.get("label"), "t_start": d.get("t_start"), "duration_s": d.get("duration_s"),
                    "size_bytes": (d.get("bag") or {}).get("size_bytes"), "interrupted": d.get("interrupted"),
                    "events": len(d.get("events") or []), "qa_ok": qa.get("ok"),
                    "qa_problems": (qa.get("problems") or [])[:5]})
    return out