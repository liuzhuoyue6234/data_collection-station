"""组装 ROS 环境（STATION_DESIGN.md 4.5）。

在后端启动时执行一次：
    bash -c 'source /opt/ros/jazzy/setup.bash && source <ws>/local_setup.bash ... && env -0'
结果作为所有 ros_env 子进程的环境，也用于后端自身（station/__main__.py 会带着它重新 exec，
这样 ros_gateway 能 import rclpy 并认识各工作空间的消息类型）。
"""

from __future__ import annotations

import os
import shlex
import subprocess
from pathlib import Path

MARKER = "STATION_ROS_ENV"


class RosEnvError(Exception):
    pass


def build_ros_env(setup: str, workspaces: list[str], base: dict[str, str] | None = None,
                  timeout: float = 30.0) -> tuple[dict[str, str], list[str]]:
    """返回 (环境, 警告)。缺失的工作空间跳过并给出警告；ROS 本体缺失直接报错。"""
    if not Path(setup).is_file():
        raise RosEnvError(f"找不到 ROS setup 文件 {setup}")
    warnings = []
    parts = [f"source {shlex.quote(setup)}"]
    for ws in workspaces:
        local = Path(ws) / "local_setup.bash"
        if local.is_file():
            parts.append(f"source {shlex.quote(str(local))}")
        else:
            warnings.append(f"工作空间缺少 {local}，已跳过")
    # 各 setup 会读取可选变量，set -u 下会报错，这里不开 nounset。
    script = " && ".join(parts) + " && env -0"
    env = dict(base if base is not None else os.environ)
    try:
        out = subprocess.run(["bash", "-c", script], env=env, capture_output=True,
                             timeout=timeout, check=True).stdout
    except subprocess.CalledProcessError as exc:
        raise RosEnvError(f"source ROS 环境失败：{exc.stderr.decode(errors='replace')[-500:]}") from exc
    except subprocess.TimeoutExpired as exc:
        raise RosEnvError("source ROS 环境超时") from exc
    result = {}
    for item in out.split(b"\0"):
        if not item:
            continue
        key, sep, value = item.decode(errors="replace").partition("=")
        if sep:
            result[key] = value
    result.pop("_", None)
    result.pop("SHLVL", None)
    result[MARKER] = "1"
    return result, warnings


def find_package(env: dict[str, str], package: str) -> str | None:
    """在 AMENT_PREFIX_PATH 里找包的 share 目录，等价于 get_package_share_directory。"""
    for prefix in env.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
        if not prefix:
            continue
        marker = Path(prefix) / "share" / "ament_index" / "resource_index" / "packages" / package
        if marker.exists():
            return str(Path(prefix) / "share" / package)
    return None
