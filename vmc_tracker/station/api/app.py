"""对外唯一接口：REST 动作 + WebSocket 状态流（STATION_DESIGN.md 3.2、4.1）。

界面（NiceGUI 或以后的其他前端）只通过这里和后端打交道，不在界面里写业务判断。
"""

from __future__ import annotations

import asyncio
import contextlib
import json
import logging
from typing import Any

from fastapi import FastAPI, HTTPException, Query, WebSocket, WebSocketDisconnect
from fastapi.responses import JSONResponse

from station.backend import Backend
from station.core.registry import ActionDenied, UnknownAction

from . import models

log = logging.getLogger("station.api")


def _jsonable(value: Any) -> Any:
    return json.loads(json.dumps(value, default=str))


def create_app(backend: Backend) -> FastAPI:
    @contextlib.asynccontextmanager
    async def lifespan(_: FastAPI):
        await backend.startup()
        try:
            yield
        finally:
            await backend.shutdown()

    app = FastAPI(title="数据采集系统 API", version="0.4 (P3)", lifespan=lifespan,
                  description="启停、自检、互锁、机械臂与手套控制、SlimeVR 和手套标定向导、按演示录制、"
                              "显示转发、外参编辑、bag 分析。界面只是这个 API 的一个客户端。"
                              "动作列表见 GET /api/actions，每个动作的说明在各模块的 module.yaml。")
    sup = backend.supervisor
    reg = backend.registry
    background: set[asyncio.Task] = set()

    # ------------------------------------------------------------ 状态
    @app.get("/api/status", response_model=models.StatusSnapshot, summary="完整状态快照")
    async def status() -> Any:
        return _jsonable(backend.status())

    @app.get("/api/skeleton/bones", summary="火柴人骨骼（上位机 3D 用，已摆放）")
    async def skeleton_bones() -> Any:
        fn = reg.capability("skeleton.ui_bones")
        if fn is None:
            return {"connected": False, "fresh": False, "stale": True, "bones": [],
                    "error": "skeleton 模块未就绪"}
        return _jsonable(fn())

    @app.get("/api/interlock", response_model=models.InterlockSnapshot, summary="互锁条件与各动作是否允许")
    async def interlock() -> Any:
        return backend.interlock.snapshot()

    # ------------------------------------------------------------ 服务
    @app.get("/api/services", response_model=dict[str, models.ServiceInfo], summary="全部服务")
    async def services() -> Any:
        return sup.snapshot()

    def _svc(name: str) -> None:
        if name not in sup.services:
            raise HTTPException(404, f"未知服务 {name}")

    async def _run(coro: Any, wait: bool) -> None:
        """wait=false 时放到后台跑，稍等一下就返回当前状态（SlimeVR 就绪可能要两分钟）。"""
        task = asyncio.ensure_future(coro)
        background.add(task)
        task.add_done_callback(background.discard)
        if wait:
            await task
        else:
            await asyncio.wait({task}, timeout=0.3)

    @app.post("/api/services/{name}/start", response_model=models.ServiceInfo, summary="启动服务（连同依赖）")
    async def start_service(name: str, req: models.StartRequest | None = None,
                            wait: bool = Query(False, description="等到就绪（或失败）再返回")) -> Any:
        _svc(name)
        await _run(sup.start(name, force=bool(req and req.force)), wait)
        return sup.snapshot()[name]

    @app.post("/api/services/{name}/stop", response_model=models.ServiceInfo, summary="停止服务（先停依赖它的）")
    async def stop_service(name: str, wait: bool = Query(False, description="等到停完再返回")) -> Any:
        _svc(name)
        await _run(sup.stop(name), wait)
        return sup.snapshot()[name]

    @app.post("/api/services/{name}/restart", response_model=models.ServiceInfo, summary="重启服务")
    async def restart_service(name: str, wait: bool = Query(False)) -> Any:
        _svc(name)

        async def go() -> None:
            await sup.stop(name)
            await sup.start(name)

        await _run(go(), wait)
        return sup.snapshot()[name]

    @app.get("/api/services/{name}/logs", response_model=models.LogsResponse, summary="服务日志（增量）")
    async def logs(name: str, after: int = Query(0, ge=0), limit: int = Query(500, ge=1, le=3000)) -> Any:
        _svc(name)
        buf = sup.services[name].log
        return {"service": name, "lines": buf.since(after, limit), "last_seq": buf.seq}

    # ------------------------------------------------------------ 系统
    @app.post("/api/system/start_all", response_model=models.Accepted,
              summary="一键启动：先自检，再按依赖顺序启动全部已启用服务（后台执行）")
    async def start_all() -> Any:
        return backend.start_all()

    @app.post("/api/system/stop_all", response_model=models.Accepted, summary="一键关闭（后台执行）")
    async def stop_all() -> Any:
        return backend.stop_all()

    @app.post("/api/system/cleanup_orphans", summary="停止上次后端遗留的服务进程")
    async def cleanup_orphans() -> Any:
        return await backend.cleanup_orphans()

    @app.post("/api/precheck", response_model=models.PrecheckResult, summary="运行自检")
    async def precheck() -> Any:
        return await reg.call("health.precheck")

    @app.get("/api/precheck", response_model=models.PrecheckResult | None, summary="上一次自检结果")
    async def last_precheck() -> Any:
        st = reg.status().get("health", {}).get("status", {})
        return st.get("precheck") if isinstance(st, dict) else None

    # ------------------------------------------------------------ 动作
    @app.get("/api/actions", summary="可用动作及其互锁状态")
    async def actions() -> Any:
        out = {}
        for name in reg.action_names():
            ok, failing = backend.interlock.check(name)
            out[name] = {"allowed": ok, "failing": failing}
        out["system.cleanup_orphans"] = {"allowed": True, "failing": []}
        return out

    @app.post("/api/actions/{action}", response_model=models.ActionResult, summary="执行动作（先过互锁）")
    async def call_action(action: str, req: models.ActionRequest | None = None) -> Any:
        args = req.args if req else {}
        if action == "system.cleanup_orphans":
            return {"action": action, "ok": True, "result": await backend.cleanup_orphans()}
        try:
            result = await reg.call(action, **args)
        except UnknownAction:
            raise HTTPException(404, f"未知动作 {action}")
        except ActionDenied as exc:
            return JSONResponse(status_code=409, content={
                "action": action, "ok": False, "error": str(exc), "failing": exc.failing})
        except (ValueError, TypeError, RuntimeError) as exc:
            return JSONResponse(status_code=400, content={"action": action, "ok": False, "error": str(exc)})
        return {"action": action, "ok": True, "result": _jsonable(result)}

    # ------------------------------------------------------------ 心跳
    @app.post("/api/ui/heartbeat", summary="控制面板心跳")
    async def heartbeat(req: models.HeartbeatRequest | None = None) -> Any:
        backend.heartbeat(req.client if req else "")
        return {"ok": True}

    # ------------------------------------------------------------ WebSocket
    @app.websocket("/api/ws")
    async def ws(socket: WebSocket) -> None:
        """每秒推一次 {"type": "status"}，事件实时推 {"type": "event"}。
        客户端可以发 {"type": "heartbeat", "client": "..."}。"""
        await socket.accept()
        queue: asyncio.Queue = asyncio.Queue(maxsize=500)

        def on_event(ev: Any) -> None:
            if ev.type not in ("action.done",) and not queue.full():
                queue.put_nowait({"type": "event", "data": ev.as_dict()})

        unsubscribe = backend.bus.subscribe("*", on_event)

        async def sender() -> None:
            while True:
                await socket.send_json({"type": "status", "data": _jsonable(backend.status())})
                end = asyncio.get_running_loop().time() + 1.0
                while (left := end - asyncio.get_running_loop().time()) > 0:
                    try:
                        msg = await asyncio.wait_for(queue.get(), timeout=left)
                    except asyncio.TimeoutError:
                        break
                    await socket.send_json(_jsonable(msg))

        send_task = asyncio.ensure_future(sender())
        try:
            while True:
                msg = await socket.receive_json()
                if isinstance(msg, dict) and msg.get("type") == "heartbeat":
                    backend.heartbeat(str(msg.get("client", "ws")))
        except (WebSocketDisconnect, RuntimeError):
            pass
        finally:
            unsubscribe()
            send_task.cancel()

    return app
