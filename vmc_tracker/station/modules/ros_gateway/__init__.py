"""ROS 网关：后端里唯一 import rclpy 的地方（STATION_DESIGN.md 4.2）。

- 独立线程里 spin 一个节点 "station"。
- 频率统计用 raw 订阅（不反序列化），相机图像也只记时间和字节数。
  话题类型从 ROS 图里查；话题还没出现时先挂起，每秒重试。
- 内容订阅的回调经 call_soon_threadsafe 回到 asyncio 主循环。
"""

from __future__ import annotations

import asyncio
import importlib
import logging
import threading
import time
from collections import deque
from typing import Any, Callable

from pydantic import BaseModel

from station.core.registry import Context, Module

log = logging.getLogger("station.ros_gateway")

RATE_WINDOW_S = 3.0


class TopicStat:
    __slots__ = ("times", "sizes", "last", "count", "bytes")

    def __init__(self) -> None:
        self.times: deque[float] = deque(maxlen=2000)
        self.sizes: deque[int] = deque(maxlen=2000)
        self.last: float | None = None
        self.count = 0
        self.bytes = 0

    def hit(self, size: int) -> None:
        now = time.monotonic()
        self.times.append(now)
        self.sizes.append(size)
        self.last = now
        self.count += 1
        self.bytes += size

    def bandwidth(self, now: float) -> float:
        """最近 RATE_WINDOW_S 内的字节率（序列化后的大小，B/s）。"""
        lo = now - RATE_WINDOW_S
        total = 0
        for t, s in zip(reversed(self.times), reversed(self.sizes)):
            if t < lo:
                break
            total += s
        return total / RATE_WINDOW_S

    def rate(self, now: float) -> float:
        lo = now - RATE_WINDOW_S
        n = 0
        for t in reversed(self.times):
            if t < lo:
                break
            n += 1
        if n < 2:
            return 0.0
        return n / RATE_WINDOW_S


class RosStatus(BaseModel):
    available: bool
    error: str = ""
    node: str = ""
    domain_id: str = ""
    watched: int = 0
    pending: list[str] = []


class RosGateway(Module):
    name = "ros_gateway"

    def __init__(self) -> None:
        self.available = False
        self.error = ""
        self._stats: dict[str, TopicStat] = {}
        self._watch_subs: dict[str, Any] = {}
        self._pending: set[str] = set()
        self._pubs: dict[tuple[str, str], Any] = {}
        self._clients: dict[tuple[str, str], Any] = {}
        self._lock = threading.Lock()
        self._loop: asyncio.AbstractEventLoop | None = None
        self._thread: threading.Thread | None = None
        self._resolver: asyncio.Task | None = None

    async def start(self, ctx: Context) -> None:
        self.ctx = ctx
        self._loop = asyncio.get_running_loop()
        try:
            import rclpy
            from rclpy.executors import SingleThreadedExecutor
        except ImportError as exc:
            self.error = f"import rclpy 失败（没有 source ROS？）：{exc}"
            log.error(self.error)
            self._provide()
            return
        self._rclpy = rclpy
        if not rclpy.ok():
            rclpy.init(args=None, signal_handler_options=_no_signal_handlers())
        self.node = rclpy.create_node("station")
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self._thread = threading.Thread(target=self._spin, name="ros_gateway", daemon=True)
        self._thread.start()
        self.available = True
        self._provide()
        self._resolver = asyncio.ensure_future(self._resolve_loop())

    def _provide(self) -> None:
        reg = self.ctx.registry
        reg.provide("ros.topic_age", self.topic_age)
        reg.provide("ros.topic_rate", self.topic_rate)
        reg.provide("ros.topic_bw", self.topic_bw)
        reg.provide("ros.watching", self.watching)
        reg.provide("ros.unwatch", self.unwatch)
        reg.provide("ros.publishers", self.publishers)
        reg.provide("ros.subscribe", self.subscribe)
        reg.provide("ros.publish", self.publish)
        reg.provide("ros.topics", self.topics)
        reg.provide("ros.message", self.message)
        reg.provide("ros.now", self.now)
        reg.provide("ros.call_service", self.call_service)

    def _spin(self) -> None:
        try:
            self.executor.spin()
        except Exception:  # 关闭时 executor 可能抛 ExternalShutdownException
            pass

    async def stop(self) -> None:
        if self._resolver:
            self._resolver.cancel()
        if not self.available:
            return
        self.available = False
        try:
            self.executor.shutdown(timeout_sec=1.0)
            self.node.destroy_node()
            if self._rclpy.ok():
                self._rclpy.shutdown()
        except Exception:
            log.exception("关闭 ROS 节点出错")
        if self._thread:
            self._thread.join(timeout=2.0)

    def status(self) -> RosStatus:
        import os
        with self._lock:
            pending = sorted(self._pending)
            watched = len(self._watch_subs)
        return RosStatus(available=self.available, error=self.error,
                         node="/station" if self.available else "",
                         domain_id=os.environ.get("ROS_DOMAIN_ID", "0"),
                         watched=watched, pending=pending)

    # ------------------------------------------------------------ 频率统计
    def watch(self, topic: str) -> None:
        with self._lock:
            if topic in self._watch_subs or topic in self._pending:
                return
            self._stats.setdefault(topic, TopicStat())
            self._pending.add(topic)

    def topic_age(self, topic: str) -> float | None:
        self.watch(topic)
        st = self._stats.get(topic)
        if st is None or st.last is None:
            return None
        return time.monotonic() - st.last

    def topic_rate(self, topic: str) -> float | None:
        """频率 Hz；话题还没出现在 ROS 图里时返回 None。"""
        self.watch(topic)
        with self._lock:
            if topic in self._pending:
                return None
        st = self._stats.get(topic)
        return st.rate(time.monotonic()) if st else None

    def topic_bw(self, topic: str) -> float | None:
        """字节率 B/s；话题还没出现时返回 None。"""
        self.watch(topic)
        with self._lock:
            if topic in self._pending:
                return None
        st = self._stats.get(topic)
        return st.bandwidth(time.monotonic()) if st else None

    def watching(self, topic: str) -> bool:
        with self._lock:
            return topic in self._watch_subs or topic in self._pending

    def unwatch(self, topic: str) -> None:
        """停止统计（释放 raw 订阅）。给录制这类临时统计大话题（图像、点云）的调用方用。"""
        with self._lock:
            sub = self._watch_subs.pop(topic, None)
            self._pending.discard(topic)
            self._stats.pop(topic, None)
        if sub is not None and self.available:
            try:
                self.node.destroy_subscription(sub)
            except Exception:
                log.exception("释放 %s 的订阅出错", topic)

    def publishers(self, topic: str) -> int:
        if not self.available:
            return 0
        return self.node.count_publishers(topic)

    def topics(self) -> dict[str, list[str]]:
        if not self.available:
            return {}
        return {name: types for name, types in self.node.get_topic_names_and_types()}

    async def _resolve_loop(self) -> None:
        while True:
            try:
                self._resolve_pending()
            except Exception:
                log.exception("解析话题类型出错")
            await asyncio.sleep(1.0)

    def _resolve_pending(self) -> None:
        if not self.available:
            return
        with self._lock:
            pending = list(self._pending)
        if not pending:
            return
        graph = self.topics()
        for topic in pending:
            types = graph.get(topic)
            if not types:
                continue
            try:
                msg_type = _message_class(types[0])
            except Exception as exc:
                log.warning("话题 %s 的类型 %s 加载失败：%s", topic, types[0], exc)
                continue
            stat = self._stats.setdefault(topic, TopicStat())
            sub = self.node.create_subscription(
                msg_type, topic, lambda data, st=stat: st.hit(len(data)), _qos_stats(), raw=True)
            with self._lock:
                self._watch_subs[topic] = sub
                self._pending.discard(topic)

    # ------------------------------------------------------------ 订阅 / 发布
    def subscribe(self, topic: str, type_name: str, callback: Callable[[Any], Any],
                  latched: bool = False, in_ros_thread: bool = False) -> Callable[[], None]:
        """订阅并在 asyncio 主循环里回调。返回取消订阅的函数。

        in_ros_thread=True 时直接在 ROS 线程里回调，给几百 Hz 的话题做轻量处理（只记时间戳之类），
        回调里不能碰 asyncio 对象。
        """
        if not self.available:
            raise RuntimeError(self.error or "ROS 不可用")
        msg_type = _message_class(type_name)
        loop = self._loop
        assert loop is not None

        def on_msg(msg: Any) -> None:
            if in_ros_thread:
                _safe_call(callback, msg)
            else:
                loop.call_soon_threadsafe(_safe_call, callback, msg)

        sub = self.node.create_subscription(msg_type, topic, on_msg,
                                            _qos_latched() if latched else _qos_default())

        def cancel() -> None:
            if self.available:
                self.node.destroy_subscription(sub)

        return cancel

    def publish(self, topic: str, type_name: str, fields: Any = None,
                latched: bool = False) -> None:
        """fields 是字段字典，或者已经构造好的消息对象（嵌套消息用 ros.message 取类构造）。"""
        if not self.available:
            raise RuntimeError(self.error or "ROS 不可用")
        key = (topic, type_name)
        msg_type = _message_class(type_name)
        with self._lock:
            pub = self._pubs.get(key)
            if pub is None:
                pub = self.node.create_publisher(msg_type, topic,
                                                 _qos_latched() if latched else _qos_default())
                self._pubs[key] = pub
        if isinstance(fields, msg_type):
            msg = fields
        else:
            msg = msg_type()
            for k, v in (fields or {}).items():
                setattr(msg, k, v)
        pub.publish(msg)

    def message(self, type_name: str) -> Any:
        """'visualization_msgs/msg/Marker' → 消息类。给要发嵌套消息的模块用，模块自己不 import ROS 包。"""
        return _message_class(type_name)

    def now(self) -> Any:
        """当前 ROS 时间（builtin_interfaces/Time），给 header.stamp 用。"""
        if not self.available:
            raise RuntimeError(self.error or "ROS 不可用")
        return self.node.get_clock().now().to_msg()

    async def call_service(self, name: str, type_name: str, fields: dict[str, Any] | None = None,
                           timeout_s: float = 3.0) -> Any:
        """调用服务，返回响应对象。服务不在或超时抛 RuntimeError。"""
        if not self.available:
            raise RuntimeError(self.error or "ROS 不可用")
        srv_type = _message_class(type_name if "/srv/" in type_name else type_name.replace("/", "/srv/", 1))
        with self._lock:
            client = self._clients.get((name, type_name))
            if client is None:
                client = self.node.create_client(srv_type, name)
                self._clients[(name, type_name)] = client
        deadline = time.monotonic() + timeout_s
        while not client.service_is_ready():
            if time.monotonic() > deadline:
                raise RuntimeError(f"服务 {name} 不可用")
            await asyncio.sleep(0.1)
        req = srv_type.Request()
        for k, v in (fields or {}).items():
            setattr(req, k, v)
        future = client.call_async(req)
        while not future.done():
            if time.monotonic() > deadline:
                future.cancel()
                raise RuntimeError(f"服务 {name} {timeout_s:.0f} s 没有响应")
            await asyncio.sleep(0.02)
        if future.exception() is not None:
            raise RuntimeError(f"服务 {name} 出错：{future.exception()}")
        return future.result()


def _safe_call(cb: Callable, msg: Any) -> None:
    try:
        res = cb(msg)
        if asyncio.iscoroutine(res):
            asyncio.ensure_future(res)
    except Exception:
        log.exception("ROS 回调出错")


def _message_class(type_name: str) -> Any:
    """'std_msgs/msg/String' → 类。"""
    pkg, _, rest = type_name.partition("/")
    kind, _, name = rest.partition("/")
    if not name:
        kind, name = "msg", rest
    module = importlib.import_module(f"{pkg}.{kind}")
    return getattr(module, name)


def _qos_stats() -> Any:
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    # best effort 能同时接 reliable 和 best effort 的发布者。
    return QoSProfile(depth=5, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)


def _qos_default() -> Any:
    from rclpy.qos import QoSProfile
    return QoSProfile(depth=10)


def _qos_latched() -> Any:
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    return QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)


def _no_signal_handlers() -> Any:
    # Ctrl+C 交给 uvicorn 处理，rclpy 不要抢 SIGINT。
    from rclpy.signals import SignalHandlerOptions
    return SignalHandlerOptions.NO
