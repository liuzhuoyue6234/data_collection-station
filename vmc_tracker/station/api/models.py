"""API 的数据结构。FastAPI 据此生成 OpenAPI 文档（http://127.0.0.1:8790/docs），新界面照着接。"""

from __future__ import annotations

from typing import Any

from pydantic import BaseModel, Field


class Conflict(BaseModel):
    resource: str
    kind: str = Field(description="busy / missing / error")
    detail: str
    pids: list[int] = []
    cmdlines: list[str] = []


class ServiceInfo(BaseModel):
    name: str
    label: str
    state: str = Field(description="stopped / starting / running / unready / stopping / failed / "
                                   "blocked / external / orphan")
    message: str = ""
    pid: int | None = None
    sid: int | None = None
    started_at: float | None = None
    ready_at: float | None = None
    uptime_s: float | None = None
    exit_code: int | None = None
    variant: str | None = None
    cmd: list[str] = []
    conflicts: list[Conflict] = []
    log_seq: int = 0
    autostart: bool = True
    enabled: bool = True


class LogLine(BaseModel):
    seq: int
    ts: float
    text: str


class LogsResponse(BaseModel):
    service: str
    lines: list[LogLine]
    last_seq: int


class CheckItem(BaseModel):
    id: str
    group: str
    label: str
    level: str = Field(description="ok / info / warn / error")
    detail: str = ""
    services: list[str] = []
    fix: str = ""
    action: str = ""


class PrecheckResult(BaseModel):
    t: float
    duration_s: float
    items: list[CheckItem]
    summary: dict[str, int]


class InterlockFailing(BaseModel):
    name: str
    description: str = ""
    reason: str = ""


class InterlockAction(BaseModel):
    allowed: bool
    failing: list[InterlockFailing] = []


class InterlockCondition(BaseModel):
    name: str
    owner: str
    description: str
    value: bool
    reason: str = ""
    since: float


class InterlockSnapshot(BaseModel):
    conditions: dict[str, InterlockCondition]
    actions: dict[str, InterlockAction]


class EventOut(BaseModel):
    type: str
    data: dict[str, Any] = {}
    source: str = ""
    ts: float


class StatusSnapshot(BaseModel):
    t: float
    busy: str | None = Field(None, description="正在进行的整体操作：start_all / stop_all")
    services: dict[str, ServiceInfo]
    modules: dict[str, Any]
    interlock: InterlockSnapshot
    actions: list[str]
    events: list[EventOut]
    heartbeat: dict[str, Any]
    config_errors: list[str] = []


class StartRequest(BaseModel):
    force: bool = Field(False, description="忽略「资源被占」的冲突强行启动（不忽略互锁和缺失的设备）")


class ActionRequest(BaseModel):
    args: dict[str, Any] = {}


class ActionResult(BaseModel):
    action: str
    ok: bool
    result: Any = None
    error: str = ""
    failing: list[InterlockFailing] = []


class Accepted(BaseModel):
    accepted: bool
    busy: str | None = None
    message: str = ""


class HeartbeatRequest(BaseModel):
    client: str = ""
