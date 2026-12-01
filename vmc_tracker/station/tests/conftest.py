from __future__ import annotations

import asyncio
import socket
import sys
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[2]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

PY = sys.executable


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def run(coro):
    return asyncio.run(coro)


@pytest.fixture
def make_config(tmp_path):
    """写一套临时配置，返回 Config。services / sensors / hands 可覆盖。"""
    from station.core.config import Config

    def _make(services: dict | None = None, sensors: dict | None = None, hands: dict | None = None,
              extra: dict | None = None):
        station = {
            "api": {"host": "127.0.0.1", "port": free_port()},
            "ui": {"heartbeat": {"enabled": False}},
            "paths": {"data": str(tmp_path / "data"), "logs": str(tmp_path / "logs")},
            "interlock": {"rules": {"arm.run": ["arm.link_ok", "arm.seeded"]}},
            "services": services or {"dummy": {"cmd": [PY, "-c", "import time; time.sleep(30)"]}},
        }
        station.update(extra or {})
        (tmp_path / "station.yaml").write_text(yaml.safe_dump(station, allow_unicode=True))
        (tmp_path / "sensors.yaml").write_text(yaml.safe_dump(sensors or {}, allow_unicode=True))
        (tmp_path / "hands.yaml").write_text(yaml.safe_dump(hands or {"hands": {}, "gloves": {}},
                                                            allow_unicode=True))
        return Config(tmp_path)

    return _make
