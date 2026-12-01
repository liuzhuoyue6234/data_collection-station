"""core：配置、事件总线、互锁、注册表。"""

from __future__ import annotations

import asyncio

import pytest
import yaml

from station.core.bus import EventBus
from station.core.config import Config, ConfigError, expand
from station.core.interlock import Interlock
from station.core.registry import ActionDenied, Context, Module, Registry

from .conftest import PY, run


# ------------------------------------------------------------------ 配置
def test_expand_keeps_type_and_interpolates():
    ns = {"a": {"port": 8080, "dev": "/dev/x"}}
    assert expand("${a.port}", ns) == 8080
    assert expand("udp:${a.port}", ns) == "udp:8080"
    assert expand(["${a.dev}", {"k": "${a.port}"}], ns) == ["/dev/x", {"k": 8080}]
    with pytest.raises(ConfigError):
        expand("${a.missing}", ns)


def test_service_variants_follow_runtime_state(make_config):
    cfg = make_config(
        services={"tele": {
            "cmd": ["echo"], "variant_from": "gloves.transport",
            "variants": {"udp": {"cmd": ["udp", "${gloves.udp_port}", "${hands.l.serial}"]},
                         "uart": {"cmd": ["uart", "${hands.l.glove_serial}"]}},
        }},
        hands={"hands": {"l": {"serial": "/dev/a", "glove_serial": "/dev/g"}},
               "gloves": {"transport": "udp", "udp_port": 8080}},
    )
    spec = cfg.service("tele")
    assert spec.cmd == ["udp", "8080", "/dev/a"] and spec.variant == "udp"
    cfg.set_state("glove_transport", "uart")
    spec = cfg.service("tele")
    assert spec.cmd == ["uart", "/dev/g"] and spec.variant == "uart"
    # 状态落盘，重新加载还在
    cfg2 = Config(cfg.config_dir)
    assert cfg2.service("tele").variant == "uart"


def test_local_override_merges(make_config, tmp_path):
    cfg = make_config()
    (tmp_path / "station.local.yaml").write_text(yaml.safe_dump({"api": {"port": 1234}}))
    cfg2 = Config(tmp_path)
    assert cfg2.get("api.port") == 1234
    assert cfg2.get("api.host") == "127.0.0.1"


def test_validate_reports_bad_dependency(make_config):
    cfg = make_config(services={"a": {"cmd": ["x"], "depends_on": ["nope"]}})
    assert any("nope" in e for e in cfg.validate())


def test_real_config_is_valid():
    cfg = Config()
    assert cfg.validate() == []
    tele = cfg.service("glove_teleop")
    assert "--calib-left" in tele.cmd
    assert all("${" not in c for c in tele.cmd + tele.exclusive)
    arm = cfg.service("arm_stack")
    assert "enable_inspire_hand:=false" in arm.cmd and "enable_inspire_hand_state:=false" in arm.cmd


# ------------------------------------------------------------------ 总线
def test_bus_pattern_and_async_callbacks():
    async def main():
        bus = EventBus()
        bus.bind_loop(asyncio.get_running_loop())
        got = []

        async def acb(ev):
            got.append(("async", ev.type))

        bus.subscribe("service.*", lambda ev: got.append(("sync", ev.type)))
        bus.subscribe("service.state", acb)
        bus.publish("service.state", {"x": 1})
        bus.publish("other", {})
        await asyncio.sleep(0.01)
        return got

    assert run(main()) == [("sync", "service.state"), ("async", "service.state")]


# ------------------------------------------------------------------ 互锁
def test_interlock_rules_and_unregistered():
    bus = EventBus()
    seen = []
    bus.subscribe("interlock.changed", lambda ev: seen.append(ev.data["name"]))
    il = Interlock({"arm.run": ["a", "b"], "x": ["ghost"]}, bus)
    il.register("a", "m", "条件 a", initial=True)
    il.register("b", "m", "条件 b")
    ok, failing = il.check("arm.run")
    assert not ok and [f["name"] for f in failing] == ["b"]
    il.set("b", True)
    assert il.check("arm.run") == (True, [])
    assert il.check("no.rule") == (True, [])
    ok, failing = il.check("x")
    assert not ok and failing[0]["description"] == "未登记"
    assert seen == ["b"]
    with pytest.raises(ValueError):
        il.register("a", "other", "dup")


# ------------------------------------------------------------------ 注册表
class _M(Module):
    def __init__(self, name, log):
        self.name = name
        self.log = log

    async def start(self, ctx):
        self.log.append(self.name)
        ctx.registry.provide(f"cap.{self.name}", lambda: self.name)

    def actions(self):
        return {f"{self.name}.go": lambda **kw: {"who": self.name, **kw}}


def test_registry_order_actions_and_interlock(make_config):
    from station.core.supervisor import Supervisor

    async def main():
        cfg = make_config()
        bus = EventBus()
        bus.bind_loop(asyncio.get_running_loop())
        il = Interlock({"b.go": ["ready"]}, bus)
        il.register("ready", "t", "就绪")
        reg = Registry()
        log: list[str] = []
        reg.add(_M("b", log), depends_on=["a"])
        reg.add(_M("a", log))
        ctx = Context(cfg, bus, reg, Supervisor(cfg, bus, il), il)
        await reg.start_all(ctx)
        assert log == ["a", "b"]
        assert reg.capability("cap.b")() == "b"
        assert await reg.call("a.go", k=1) == {"who": "a", "k": 1}
        with pytest.raises(ActionDenied):
            await reg.call("b.go")
        il.set("ready", True)
        assert (await reg.call("b.go"))["who"] == "b"

    run(main())


def test_registry_discovers_real_modules():
    reg = Registry()
    reg.discover()
    order = reg.order()
    assert set(order) >= {"ros_gateway", "sensors", "health", "slimevr", "glove", "teleop"}
    assert order.index("ros_gateway") < order.index("health")
    assert order.index("glove") < order.index("health")


def test_dummy_python_exists():
    assert PY
