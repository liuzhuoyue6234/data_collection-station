"""station 后端入口：python -m station

先按 station.yaml 组装 ROS 环境（source ROS 和各工作空间），带着这个环境重新 exec 自己，
这样 ros_gateway 能 import rclpy、认识各工作空间的消息类型；然后起 FastAPI（默认 127.0.0.1:8790）。
"""

from __future__ import annotations

import argparse
import json
import logging
import os
import sys
from pathlib import Path

from station.core.config import Config, ConfigError
from station.core.env import MARKER, RosEnvError, build_ros_env

REPO = Path(__file__).resolve().parent.parent


def main() -> None:
    parser = argparse.ArgumentParser(prog="python -m station", description="数据采集系统后端")
    parser.add_argument("--host", default=None)
    parser.add_argument("--port", type=int, default=None)
    parser.add_argument("--keep-services", action="store_true",
                        help="后端退出时不停止服务（下次启动会以 orphan 状态接管）")
    parser.add_argument("--no-ros", action="store_true", help="不组装 ROS 环境（只用于调试界面）")
    args = parser.parse_args()

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    try:
        config = Config()
    except ConfigError as exc:
        print(f"配置错误：{exc}", file=sys.stderr)
        sys.exit(2)

    if not args.no_ros and os.environ.get(MARKER) != "1":
        try:
            env, warnings = build_ros_env(config.get("ros.setup"), config.get("ros.workspaces", []) or [])
        except RosEnvError as exc:
            print(f"组装 ROS 环境失败：{exc}", file=sys.stderr)
            sys.exit(2)
        env["STATION_ENV_WARNINGS"] = json.dumps(warnings, ensure_ascii=False)
        env["PYTHONPATH"] = os.pathsep.join([str(REPO), env.get("PYTHONPATH", "")]).rstrip(os.pathsep)
        os.execve(sys.executable, [sys.executable, "-m", "station", *sys.argv[1:]], env)

    ros_env = None if args.no_ros else dict(os.environ)
    warnings = json.loads(os.environ.get("STATION_ENV_WARNINGS", "[]") or "[]")

    import uvicorn

    from station.api.app import create_app
    from station.backend import Backend

    backend = Backend(config, ros_env, warnings, stop_services_on_exit=not args.keep_services)
    app = create_app(backend)
    uvicorn.run(app, host=args.host or config.get("api.host", "127.0.0.1"),
                port=args.port or int(config.get("api.port", 8790)), log_level="warning")


if __name__ == "__main__":
    main()
