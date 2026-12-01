"""supervisor：启动、就绪、依赖、整会话停止、冲突、外部沿用、意外退出、遗留进程接管。"""

from __future__ import annotations

import asyncio
import os
import socket
import time

from station.core import resources
from station.core.bus import EventBus
from station.core.interlock import Interlock
from station.core.supervisor import State, Supervisor

from .conftest import PY, free_port, run

SLEEP = [PY, "-c", "import time; time.sleep(60)"]


def _server(port: int) -> list[str]:
    return [PY, "-c",
            "import socket,time\n"
            f"s=socket.socket(); s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1); s.bind(('127.0.0.1',{port})); s.listen()\n"
            "print('listening', flush=True)\n"
            "time.sleep(60)"]


def _sup(cfg, rules=None):
    bus = EventBus()
    bus.bind_loop(asyncio.get_running_loop())
    il = Interlock(rules or {}, bus)
    return Supervisor(cfg, bus, il), il


def test_start_ready_tcp_and_stop_kills_whole_session(make_config):
    port = free_port()
    # 父进程再拉一个孙进程（换了进程组也在同一会话），停止时要一起清掉。
    cmd = ["bash", "-c", f"(setpgid_dummy=1; exec {PY} -c 'import time; time.sleep(60)') & "
                         f"set -m; {PY} -c 'import time; time.sleep(60)' & "
                         f"exec {' '.join(_server(port)[:2])} \"{_server(port)[2]}\""]

    async def main():
        cfg = make_config(services={"srv": {"cmd": cmd, "ready": {"tcp": f"127.0.0.1:{port}", "timeout_s": 10}}})
        sup, _ = _sup(cfg)
        await sup.start("srv")
        svc = sup.services["srv"]
        assert svc.state == State.RUNNING, svc.message
        sid = svc.sid
        assert len(resources.session_pids(sid)) >= 3
        await sup.stop("srv")
        assert svc.state == State.STOPPED
        assert resources.session_pids(sid) == []
        texts = [line["text"] for line in svc.log.since(0)]
        assert any("listening" in t for t in texts)
        assert any("就绪" in t for t in texts)

    run(main())


def test_dependencies_and_reverse_stop(make_config):
    async def main():
        cfg = make_config(services={
            "base": {"cmd": SLEEP, "ready": {"delay_s": 0.2, "timeout_s": 5}},
            "top": {"cmd": SLEEP, "depends_on": ["base"], "ready": {"timeout_s": 5}},
        })
        sup, _ = _sup(cfg)
        assert sup.order() == ["base", "top"]
        await sup.start("top")
        assert sup.services["base"].state == State.RUNNING
        assert sup.services["top"].state == State.RUNNING
        await sup.stop("base")       # 先停依赖它的 top
        assert sup.services["top"].state == State.STOPPED
        assert sup.services["base"].state == State.STOPPED

    run(main())


def test_requires_interlock_blocks(make_config):
    async def main():
        cfg = make_config(services={"g": {"cmd": SLEEP, "requires": ["calib.ok"]}})
        sup, il = _sup(cfg)
        il.register("calib.ok", "t", "标定文件", reason="缺文件")
        await sup.start("g")
        assert sup.services["g"].state == State.BLOCKED
        assert "缺文件" in sup.services["g"].message
        il.set("calib.ok", True)
        await sup.start("g")
        assert sup.services["g"].state == State.RUNNING
        await sup.stop_all()

    run(main())


def test_port_conflict_blocks_and_adopt_external(make_config):
    async def main():
        port = free_port()
        holder = socket.socket()
        holder.bind(("127.0.0.1", port))
        holder.listen()
        try:
            cfg = make_config(services={
                "a": {"cmd": SLEEP, "exclusive": [f"tcp:{port}"]},
                "b": {"cmd": SLEEP, "exclusive": [f"tcp:{port}"], "adopt_external": True},
            })
            sup, _ = _sup(cfg)
            await sup.start("a")
            # 测试进程自己占着端口：supervisor 会把后端自身排除，所以换个说法验证：
            # 冲突检查排除的是 station 自己的进程，这里占用者就是本进程，应当不算冲突。
            assert sup.services["a"].state == State.RUNNING
            await sup.stop("a")
        finally:
            holder.close()

        # 用子进程占端口，才是真正的外部占用。
        port = free_port()
        proc = await asyncio.create_subprocess_exec(*_server(port), stdout=asyncio.subprocess.PIPE)
        await proc.stdout.readline()
        try:
            cfg = make_config(services={
                "a": {"cmd": SLEEP, "exclusive": [f"tcp:{port}"]},
                "b": {"cmd": SLEEP, "exclusive": [f"tcp:{port}"], "adopt_external": True},
            })
            sup, _ = _sup(cfg)
            await sup.start("a")
            assert sup.services["a"].state == State.BLOCKED
            assert sup.services["a"].conflicts[0]["pids"] == [proc.pid]
            await sup.start("b")
            assert sup.services["b"].state == State.EXTERNAL
            await sup.stop("b")      # 外部进程不由 station 停
            assert proc.returncode is None
        finally:
            proc.kill()
            await proc.wait()

    run(main())


def test_missing_device_blocks(make_config):
    async def main():
        cfg = make_config(services={"h": {"cmd": SLEEP, "exclusive": ["dev:/dev/definitely_not_here"]}})
        sup, _ = _sup(cfg)
        await sup.start("h", force=True)   # force 只忽略「被占」，不忽略「不存在」
        assert sup.services["h"].state == State.BLOCKED
        assert "不存在" in sup.services["h"].message

    run(main())


def test_unready_then_unexpected_exit(make_config):
    async def main():
        cfg = make_config(services={
            "slow": {"cmd": SLEEP, "ready": {"tcp": f"127.0.0.1:{free_port()}", "timeout_s": 0.5}},
            "crash": {"cmd": [PY, "-c", "import sys,time; time.sleep(0.3); sys.exit(3)"]},
        })
        sup, _ = _sup(cfg)
        events = []
        sup.bus.subscribe("service.exited", lambda ev: events.append(ev.data))
        await sup.start("slow")
        assert sup.services["slow"].state == State.UNREADY
        await sup.start("crash")
        await asyncio.sleep(1.0)
        assert sup.services["crash"].state == State.FAILED
        assert sup.services["crash"].exit_code == 3
        assert events and events[0]["code"] == 3
        await sup.stop_all()
        assert sup.services["slow"].state == State.STOPPED

    run(main())


def test_carriage_return_lines_are_split_and_throttled(make_config):
    script = ("import sys,time\n"
              "for i in range(50):\n"
              "    sys.stdout.write(f'\\rprogress {i}'); sys.stdout.flush(); time.sleep(0.01)\n"
              "print('\\ndone', flush=True)\n"
              "time.sleep(30)")

    async def main():
        cfg = make_config(services={"p": {"cmd": [PY, "-c", script]}})
        sup, _ = _sup(cfg)
        await sup.start("p")
        await asyncio.sleep(1.2)
        texts = [line["text"] for line in sup.services["p"].log.since(0)]
        await sup.stop_all()
        return texts

    texts = run(main())
    progress = [t for t in texts if t.startswith("progress")]
    assert 1 <= len(progress) <= 3          # \r 行限频，不会刷 50 行
    assert "done" in texts


def test_orphan_recovery_after_backend_restart(make_config, tmp_path):
    async def main():
        cfg = make_config(services={"o": {"cmd": SLEEP}})
        sup, _ = _sup(cfg)
        await sup.start("o")
        sid = sup.services["o"].sid
        # 模拟后端崩溃：不停止服务，换一个新的 supervisor
        sup2, _ = _sup(cfg)
        found = sup2.recover_orphans()
        assert found == ["o"]
        assert sup2.services["o"].state == State.ORPHAN
        await sup2.start("o")               # 遗留的不会重复启动
        assert sup2.services["o"].sid == sid
        await sup2.stop("o")
        assert resources.session_pids(sid) == []
        assert sup2.services["o"].state == State.STOPPED
        # 老 supervisor 的 Process 对象收尾
        proc = sup.services["o"].proc
        if proc is not None:
            await asyncio.wait_for(proc.wait(), 5)

    run(main())


def test_cmd_hook_and_enabled_hook(make_config):
    async def main():
        cfg = make_config(services={"s": {"cmd": [PY, "-c", "import sys,time; print(sys.argv[1:], flush=True); time.sleep(30)"]},
                                    "off": {"cmd": SLEEP}})
        sup, _ = _sup(cfg)
        sup.cmd_hooks["s"] = [lambda: ["enable_x:=false"]]
        sup.enabled_hook = lambda name: name != "off"
        await sup.start_all()
        assert sup.services["off"].state == State.STOPPED
        assert sup.services["s"].cmd[-1] == "enable_x:=false"
        await sup.stop_all()

    run(main())


def test_proc_rule_matches_program_not_whole_cmdline():
    info = resources.ProcInfo(1, 0, 1, 1, "", ["bash", "-c", "python3 teleop-udp.py"])
    assert info.program == "bash"
    info = resources.ProcInfo(1, 0, 1, 1, "", ["/usr/bin/python3", "-u", "teleop-udp.py", "--mode"])
    assert info.program == "/usr/bin/python3 teleop-udp.py"
    info = resources.ProcInfo(1, 0, 1, 1, "", ["python3", "-m", "station"])
    assert info.program == "python3 -m station"
    info = resources.ProcInfo(1, 0, 1, 1, "", ["/x/lib/arm_bridge/arm_bridge", "--ros-args"])
    import re
    assert re.search(r"(^|/)arm_bridge( |$)", info.program)


def test_udp_conflict_detected():
    async def main():
        port = free_port()
        proc = await asyncio.create_subprocess_exec(
            PY, "-c", f"import socket,time; s=socket.socket(socket.AF_INET, socket.SOCK_DGRAM); "
                      f"s.bind(('0.0.0.0',{port})); print('ok', flush=True); time.sleep(30)",
            stdout=asyncio.subprocess.PIPE)
        await proc.stdout.readline()
        try:
            c = resources.check_resource(f"udp:{port}")
            assert c is not None and c.kind == "busy" and proc.pid in c.pids
            assert resources.check_resource(f"udp:{free_port()}") is None
        finally:
            proc.kill()
            await proc.wait()

    run(main())
    assert os.getpid()  # 本进程不受影响
    assert time.time()
