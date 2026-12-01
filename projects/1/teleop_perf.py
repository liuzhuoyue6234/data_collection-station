"""有界窗口性能统计。热路径仅记录数值，排序与日志由主线程执行。"""
from collections import Counter, deque
from contextlib import contextmanager
import logging
import math
import threading
import time

LOGGER = logging.getLogger('teleop.health.perf')


class PerformanceStats:
    def __init__(self, interval=5.0, capacity=2048):
        self.interval = interval
        self.capacity = capacity
        self.lock = threading.Lock()
        self.samples = {}
        self.counts = Counter()
        self.started = time.perf_counter()
        self.previous_cycles = {}

    def observe(self, name, milliseconds):
        with self.lock:
            if name not in self.samples:
                self.samples[name] = [deque(maxlen=self.capacity), 0, 0.0, 0.0]
            values = self.samples[name]
            values[0].append(milliseconds)
            values[1] += 1
            values[2] += milliseconds
            values[3] = max(values[3], milliseconds)

    def elapsed(self, name, start_ns, end_ns=None):
        end_ns = time.perf_counter_ns() if end_ns is None else end_ns
        self.observe(name, (end_ns - start_ns) / 1e6)

    @contextmanager
    def stage(self, name):
        start = time.perf_counter_ns()
        try:
            yield
        finally:
            self.elapsed(name, start)

    def increment(self, name, amount=1):
        with self.lock:
            self.counts[name] += amount

    def cycle(self, name, now_ns, budget_ms):
        # 每个 name 由其对应控制线程独占；不随统计窗口清空。
        previous = self.previous_cycles.get(name)
        self.previous_cycles[name] = now_ns
        if previous is not None:
            period = (now_ns - previous) / 1e6
            self.observe(name + '.period_ms', period)
            self.observe(name + '.jitter_ms', abs(period - budget_ms))
            if period > budget_ms * 1.5:
                self.increment(name + '.late_cycles')

    def snapshot(self, force=False):
        now = time.perf_counter()
        with self.lock:
            duration = now - self.started
            if not force and duration < self.interval:
                return None
            samples, counts = self.samples, self.counts
            self.samples, self.counts = {}, Counter()
            self.started = now
        result = {}
        for name, (values, count, total, maximum) in samples.items():
            ordered = sorted(values)
            percentile = lambda q: ordered[max(0, math.ceil(len(ordered) * q) - 1)]
            result[name] = dict(n=count, retained=len(ordered), mean=total / count,
                                p95=percentile(.95), p99=percentile(.99), maximum=maximum)
        return duration, dict(counts), result

    def report(self, force=False):
        snapshot = self.snapshot(force)
        if snapshot is None:
            return
        duration, counts, stages = snapshot
        if not counts and not stages:
            return
        LOGGER.info('性能窗口 %.2fs；耗时单位ms；百分位基于最多%d个最近样本；'
                    '仅应用接收到本机输出，不含真实网络单向延迟/设备运动', duration, self.capacity)
        for name, count in sorted(counts.items()):
            LOGGER.info('%s count=%d rate=%.2f/s', name, count, count / max(duration, 1e-9))
        for name, item in sorted(stages.items()):
            LOGGER.info('%s n=%d retained=%d mean=%.3f p95=%.3f p99=%.3f max=%.3f',
                        name, item['n'], item['retained'], item['mean'],
                        item['p95'], item['p99'], item['maximum'])
