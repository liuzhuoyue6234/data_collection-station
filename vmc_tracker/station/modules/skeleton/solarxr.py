"""SolarXR 协议的最小封装：开数据流、解骨骼和 reset 通知（STATION_DESIGN.md 7.1）。"""

from __future__ import annotations

import flatbuffers

from station.third_party.solarxr_py import all_generated as S

BODY_PARTS: dict[int, str] = {v: k for k, v in vars(S.BodyPart).items()
                              if not k.startswith("_") and isinstance(v, int)}
RESET_TYPES = {S.ResetType.Yaw: "yaw", S.ResetType.Full: "full", S.ResetType.Mounting: "mounting"}
RESET_STATUS = {S.ResetStatus.STARTED: "started", S.ResetStatus.FINISHED: "finished"}


def start_feed_message(min_interval_ms: int) -> bytes:
    """MessageBundle{StartDataFeed{[DataFeedConfig{bone_mask}]}}。"""
    b = flatbuffers.Builder(256)
    S.DataFeedConfigStart(b)
    S.DataFeedConfigAddMinimumTimeSinceLast(b, int(min_interval_ms))
    S.DataFeedConfigAddBoneMask(b, True)
    cfg = S.DataFeedConfigEnd(b)
    S.StartDataFeedStartDataFeedsVector(b, 1)
    b.PrependUOffsetTRelative(cfg)
    feeds = b.EndVector()
    S.StartDataFeedStart(b)
    S.StartDataFeedAddDataFeeds(b, feeds)
    start = S.StartDataFeedEnd(b)
    S.DataFeedMessageHeaderStart(b)
    S.DataFeedMessageHeaderAddMessageType(b, S.DataFeedMessage.StartDataFeed)
    S.DataFeedMessageHeaderAddMessage(b, start)
    header = S.DataFeedMessageHeaderEnd(b)
    S.MessageBundleStartDataFeedMsgsVector(b, 1)
    b.PrependUOffsetTRelative(header)
    msgs = b.EndVector()
    S.MessageBundleStart(b)
    S.MessageBundleAddDataFeedMsgs(b, msgs)
    b.Finish(S.MessageBundleEnd(b))
    return bytes(b.Output())


def parse_bundle(data: bytes) -> tuple[list[dict] | None, list[dict]]:
    """→ (最新一组骨骼或 None, reset 通知列表)。

    骨骼：{part, q: (x, y, z, w), length, head: (x, y, z)}，SlimeVR 坐标（Y 上），全局。
    reset：{type: full / yaw / mounting, status: started / finished}。GUI、快捷键、敲击触发的
    reset 会广播给所有连接；WebSocket JSON 动作触发的不会（STATION_DESIGN.md 6.2）。
    """
    mb = S.MessageBundle.GetRootAs(data, 0)
    bones = None
    for i in range(mb.DataFeedMsgsLength()):
        h = mb.DataFeedMsgs(i)
        if h is None or h.MessageType() != S.DataFeedMessage.DataFeedUpdate:
            continue
        tab = h.Message()
        upd = S.DataFeedUpdate()
        upd.Init(tab.Bytes, tab.Pos)
        out = []
        for j in range(upd.BonesLength()):
            bone = upd.Bones(j)
            q = bone.RotationG()
            p = bone.HeadPositionG()
            if q is None or p is None:
                continue
            out.append({"part": BODY_PARTS.get(bone.BodyPart(), str(bone.BodyPart())),
                        "q": (q.X(), q.Y(), q.Z(), q.W()), "length": bone.BoneLength(),
                        "head": (p.X(), p.Y(), p.Z())})
        bones = out
    resets = []
    for i in range(mb.RpcMsgsLength()):
        h = mb.RpcMsgs(i)
        if h is None or h.MessageType() != S.RpcMessage.ResetResponse:
            continue
        tab = h.Message()
        rr = S.ResetResponse()
        rr.Init(tab.Bytes, tab.Pos)
        resets.append({"type": RESET_TYPES.get(rr.ResetType(), str(rr.ResetType())),
                       "status": RESET_STATUS.get(rr.Status(), str(rr.Status()))})
    return bones, resets