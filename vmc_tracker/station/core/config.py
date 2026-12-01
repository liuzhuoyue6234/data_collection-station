"""加载、合并、校验 station 的 YAML 配置。

三份文件：station.yaml（服务、端口、工作空间、互锁）、sensors.yaml、hands.yaml。
每份都可以有同名的 *.local.yaml（不入库）按键深度合并覆盖。
运行中在界面上改的选择（传感器启用、手套连接方式）存在 data/state.json，加载时最后合并。

字符串里的 ${a.b.c} 按合并后的命名空间展开：station.yaml 的顶层键、hands.yaml 的
hands / gloves、sensors.yaml 整体挂在 sensors 下。
"""

from __future__ import annotations

import copy
import json
import os
import re
from pathlib import Path
from typing import Any

import yaml
from pydantic import BaseModel, Field

CONFIG_DIR = Path(__file__).resolve().parent.parent / "config"
_TEMPLATE = re.compile(r"\$\{([A-Za-z0-9_.\-]+)\}")


class ConfigError(Exception):
    pass


class ReadySpec(BaseModel):
    tcp: str | None = None
    topics_fresh: list[str] = Field(default_factory=list)
    delay_s: float = 0.0
    timeout_s: float = 30.0


class ServiceSpec(BaseModel):
    name: str
    label: str = ""
    cmd: list[str]
    cwd: str | None = None
    env: dict[str, str] = Field(default_factory=dict)
    env_unset: list[str] = Field(default_factory=list)
    path_prepend: list[str] = Field(default_factory=list)
    ros_env: bool = False
    depends_on: list[str] = Field(default_factory=list)
    requires: list[str] = Field(default_factory=list)
    ready: ReadySpec = Field(default_factory=ReadySpec)
    exclusive: list[str] = Field(default_factory=list)
    before_stop: str | None = None
    adopt_external: bool = False
    autostart: bool = True
    stop_timeouts: list[float] = Field(default_factory=lambda: [5.0, 3.0, 2.0])
    variant: str | None = None


def deep_merge(base: dict, over: dict) -> dict:
    out = copy.deepcopy(base)
    for k, v in over.items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = deep_merge(out[k], v)
        else:
            out[k] = copy.deepcopy(v)
    return out


def lookup(ns: dict, dotted: str) -> Any:
    cur: Any = ns
    for part in dotted.split("."):
        if isinstance(cur, dict) and part in cur:
            cur = cur[part]
        else:
            raise ConfigError(f"配置里找不到 ${{{dotted}}}")
    return cur


def expand(value: Any, ns: dict, _depth: int = 0) -> Any:
    """递归展开 ${...}。整串就是一个引用时保留原类型，否则按字符串拼接。"""
    if _depth > 8:
        raise ConfigError("配置引用嵌套过深（可能循环引用）")
    if isinstance(value, str):
        m = _TEMPLATE.fullmatch(value)
        if m:
            return expand(lookup(ns, m.group(1)), ns, _depth + 1)
        return _TEMPLATE.sub(lambda mm: str(expand(lookup(ns, mm.group(1)), ns, _depth + 1)), value)
    if isinstance(value, list):
        return [expand(v, ns, _depth) for v in value]
    if isinstance(value, dict):
        return {k: expand(v, ns, _depth) for k, v in value.items()}
    return value


def _load_yaml(path: Path) -> dict:
    if not path.is_file():
        return {}
    with path.open(encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data, dict):
        raise ConfigError(f"{path} 顶层必须是映射")
    return data


def _load_with_local(config_dir: Path, name: str) -> dict:
    base = _load_yaml(config_dir / f"{name}.yaml")
    local = _load_yaml(config_dir / f"{name}.local.yaml")
    return deep_merge(base, local) if local else base


class Config:
    def __init__(self, config_dir: Path | str = CONFIG_DIR, state_path: Path | str | None = None):
        self.config_dir = Path(config_dir)
        self.station = _load_with_local(self.config_dir, "station")
        self.sensors_raw = _load_with_local(self.config_dir, "sensors")
        hands = _load_with_local(self.config_dir, "hands")
        self.hands_raw = hands.get("hands", {})
        self.gloves_raw = hands.get("gloves", {})
        if state_path is None:
            data_dir = self.station.get("paths", {}).get("data")
            state_path = Path(data_dir) / "state.json" if data_dir else None
        self.state_path = Path(state_path) if state_path else None
        self.state: dict = self._load_state()
        if "services" not in self.station:
            raise ConfigError("station.yaml 缺少 services")

    # ---- 运行时选择（界面上改的） ----
    def _load_state(self) -> dict:
        if self.state_path and self.state_path.is_file():
            try:
                return json.loads(self.state_path.read_text(encoding="utf-8"))
            except (OSError, json.JSONDecodeError):
                return {}
        return {}

    def save_state(self) -> None:
        if not self.state_path:
            return
        self.state_path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.state_path.with_suffix(".tmp")
        tmp.write_text(json.dumps(self.state, ensure_ascii=False, indent=2), encoding="utf-8")
        os.replace(tmp, self.state_path)

    def set_state(self, key: str, value: Any) -> None:
        self.state[key] = value
        self.save_state()

    # ---- 命名空间与展开 ----
    def namespace(self) -> dict:
        gloves = dict(self.gloves_raw)
        if "glove_transport" in self.state:
            gloves["transport"] = self.state["glove_transport"]
        ns = dict(self.station)
        ns["hands"] = self.hands_raw
        ns["gloves"] = gloves
        ns["sensors"] = self.sensors_raw
        return ns

    def get(self, dotted: str, default: Any = None) -> Any:
        ns = self.namespace()
        try:
            return expand(lookup(ns, dotted), ns)
        except ConfigError:
            return default

    @property
    def hands(self) -> dict:
        return self.get("hands", {})

    @property
    def gloves(self) -> dict:
        return self.get("gloves", {})

    @property
    def sensors(self) -> dict:
        return self.get("sensors", {})

    def service_names(self) -> list[str]:
        return list(self.station["services"].keys())

    def service(self, name: str) -> ServiceSpec:
        raw = self.station["services"].get(name)
        if raw is None:
            raise ConfigError(f"未知服务 {name}")
        ns = self.namespace()
        raw = dict(raw)
        variants = raw.pop("variants", None)
        variant_from = raw.pop("variant_from", None)
        variant = None
        if variants:
            if not variant_from:
                raise ConfigError(f"服务 {name} 有 variants 但没有 variant_from")
            variant = str(expand(lookup(ns, variant_from), ns))
            if variant not in variants:
                raise ConfigError(f"服务 {name} 没有 {variant_from}={variant} 对应的 variant")
            raw = deep_merge(raw, variants[variant])
        raw = expand(raw, ns)
        raw["cmd"] = [str(c) for c in raw.get("cmd", [])]
        raw["exclusive"] = [str(c) for c in raw.get("exclusive", [])]
        try:
            return ServiceSpec(name=name, variant=variant, **raw)
        except Exception as exc:  # pydantic.ValidationError 的信息直接给用户看
            raise ConfigError(f"服务 {name} 配置有误：{exc}") from exc

    def validate(self) -> list[str]:
        """返回所有配置错误（空表示通过）。启动时调用，错误直接报给界面。"""
        errors = []
        names = set(self.service_names())
        for name in names:
            try:
                spec = self.service(name)
            except ConfigError as exc:
                errors.append(str(exc))
                continue
            for dep in spec.depends_on:
                if dep not in names:
                    errors.append(f"服务 {name} 依赖未知服务 {dep}")
        for sid, sensor in self.sensors.items():
            svc = sensor.get("service")
            if svc and svc not in names:
                errors.append(f"传感器 {sid} 指向未知服务 {svc}")
        return errors
