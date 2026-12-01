# -*- coding: utf-8 -*-
"""一欧元滤波 + 在线 S 曲线（Ruckig）。

一欧元在标准实现上多了三处，专门对付手套：
  - 速度低于死区时不抬高截止频率，静止抖动不会把滤波打开
  - 单拍速度先夹到物理上限，再拿去调截止频率，丢包尖峰不会把目标速度打爆
  - 截止频率上升立刻跟上，下降慢一拍，避免快慢交界处来回开关
Ruckig 按最大速度、加速度、加加速度走在线 S 曲线。各关节互不等待。
未安装 ruckig 时仍输出一欧元结果，并打印一次提示。
"""

import math
import time

try:
    from ruckig import InputParameter, OutputParameter, Result, Ruckig, Synchronization
    _HAS_RUCKIG = True
except ImportError:
    InputParameter = OutputParameter = Result = Ruckig = Synchronization = None
    _HAS_RUCKIG = False


def _ruckig_ok(result):
    if result in (Result.Working, Result.Finished):
        return True
    value = getattr(result, "value", result)
    try:
        return int(value) >= 0
    except (TypeError, ValueError):
        return False


def _alpha(cutoff_hz, dt):
    tau = 1.0 / (2.0 * math.pi * cutoff_hz)
    return 1.0 / (1.0 + tau / dt)


class OneEuroFilter:
    """带静止死区和缓慢收紧的一欧元滤波。"""

    def __init__(self, min_cutoff=1.0, beta=0.02, d_cutoff=1.0,
                 speed_deadband=40.0, max_deriv=2500.0):
        self.min_cutoff = float(min_cutoff)
        self.beta = float(beta)
        self.d_cutoff = float(d_cutoff)
        self.speed_deadband = float(speed_deadband)
        self.max_deriv = float(max_deriv)
        self.x_prev = None
        self.dx_prev = 0.0
        self.cutoff = self.min_cutoff

    def reset(self, x):
        self.x_prev = float(x)
        self.dx_prev = 0.0
        self.cutoff = self.min_cutoff

    def update(self, x, dt):
        x = float(x)
        if self.x_prev is None:
            self.reset(x)
            return x, 0.0

        dx = (x - self.x_prev) / dt
        if dx > self.max_deriv:
            dx = self.max_deriv
        elif dx < -self.max_deriv:
            dx = -self.max_deriv

        a_d = _alpha(self.d_cutoff, dt)
        dx_hat = a_d * dx + (1.0 - a_d) * self.dx_prev

        speed = abs(dx_hat) - self.speed_deadband
        if speed < 0.0:
            speed = 0.0
        cutoff_raw = self.min_cutoff + self.beta * speed
        if cutoff_raw >= self.cutoff:
            self.cutoff = cutoff_raw
        else:
            a_c = _alpha(2.0, dt)
            self.cutoff = a_c * cutoff_raw + (1.0 - a_c) * self.cutoff

        a = _alpha(max(self.cutoff, 1e-3), dt)
        x_hat = a * x + (1.0 - a) * self.x_prev
        self.x_prev = x_hat
        self.dx_prev = dx_hat
        return x_hat, dx_hat


class JointSmoother:
    """多关节：一欧元滤波之后接 Ruckig。行程夹在 [0, stroke]。"""

    MIN_DT = 0.005
    MAX_DT = 0.05

    def __init__(self, dofs, stroke,
                 min_cutoff=1.0, beta=0.02, d_cutoff=1.0, speed_deadband=40.0,
                 max_velocity=2500.0, max_acceleration=12000.0, max_jerk=80000.0,
                 name="关节"):
        self.dofs = int(dofs)
        self.stroke = float(stroke)
        self.v_max = float(max_velocity)
        self.a_max = float(max_acceleration)
        self.j_max = float(max_jerk)
        self.filters = [
            OneEuroFilter(min_cutoff, beta, d_cutoff, speed_deadband, self.v_max)
            for _ in range(self.dofs)
        ]
        self.position = [0.0] * self.dofs
        self.velocity = [0.0] * self.dofs
        self.acceleration = [0.0] * self.dofs
        self._last_t = None
        self._seeded = False
        self._warned = False
        self._otg = None
        self._inp = None
        self._out = None
        self.using_ruckig = False

        if _HAS_RUCKIG:
            self._otg = Ruckig(self.dofs, 0.02)
            self._inp = InputParameter(self.dofs)
            self._out = OutputParameter(self.dofs)
            self._inp.max_velocity = [self.v_max] * self.dofs
            self._inp.max_acceleration = [self.a_max] * self.dofs
            self._inp.max_jerk = [self.j_max] * self.dofs
            self._inp.synchronization = Synchronization.No
            self.using_ruckig = True
            print(
                f"[平滑/{name}] 一欧元滤波 + Ruckig，{self.dofs} 关节独立 "
                f"(速度 {self.v_max:g}/s, 加速度 {self.a_max:g}/s², 加加速度 {self.j_max:g}/s³)"
            )
        else:
            print(f"[平滑/{name}] 未安装 ruckig，只用优化后的一欧元滤波。安装: pip install ruckig")

    def seed(self, positions, now=None):
        now = time.time() if now is None else now
        pos = [min(self.stroke, max(0.0, float(p))) for p in positions]
        for filt, p in zip(self.filters, pos):
            filt.reset(p)
        self.position = pos
        self.velocity = [0.0] * self.dofs
        self.acceleration = [0.0] * self.dofs
        self._last_t = now
        self._seeded = True
        if self._inp is not None:
            self._inp.current_position = list(pos)
            self._inp.current_velocity = list(self.velocity)
            self._inp.current_acceleration = list(self.acceleration)
            self._inp.target_position = list(pos)
            self._inp.target_velocity = list(self.velocity)
            self._inp.target_acceleration = list(self.acceleration)

    def update(self, raw_positions, now=None):
        now = time.time() if now is None else now
        if not self._seeded:
            self.seed(raw_positions, now)
            return list(self.position)

        dt = now - self._last_t
        self._last_t = now
        if dt < self.MIN_DT:
            return list(self.position)
        if dt > self.MAX_DT:
            dt = self.MAX_DT

        x_hat = [0.0] * self.dofs
        v_hat = [0.0] * self.dofs
        for i in range(self.dofs):
            x_hat[i], v_hat[i] = self.filters[i].update(raw_positions[i], dt)
            if v_hat[i] > self.v_max:
                v_hat[i] = self.v_max
            elif v_hat[i] < -self.v_max:
                v_hat[i] = -self.v_max
            if x_hat[i] < 0.0:
                x_hat[i] = 0.0
            elif x_hat[i] > self.stroke:
                x_hat[i] = self.stroke

        if self.using_ruckig:
            try:
                self._step_ruckig(x_hat, v_hat, dt)
            except Exception as exc:
                if not self._warned:
                    print(f"[平滑] Ruckig 本拍计算失败，改走限速跟随: {exc}")
                    self._warned = True
                self._step_slew(x_hat, dt)
        else:
            self.position = x_hat
            self.velocity = v_hat
            self.acceleration = [0.0] * self.dofs
        return list(self.position)

    def _step_ruckig(self, x_hat, v_hat, dt):
        self._otg.delta_time = dt
        self._inp.current_position = list(self.position)
        self._inp.current_velocity = list(self.velocity)
        self._inp.current_acceleration = list(self.acceleration)
        self._inp.target_position = list(x_hat)
        self._inp.target_velocity = list(v_hat)
        self._inp.target_acceleration = [0.0] * self.dofs

        result = self._otg.update(self._inp, self._out)
        if not _ruckig_ok(result):
            if not self._warned:
                print(f"[平滑] Ruckig 返回 {result}，本拍改走限速跟随")
                self._warned = True
            self._step_slew(x_hat, dt)
            return

        pos = [min(self.stroke, max(0.0, float(p))) for p in self._out.new_position]
        vel = [float(v) for v in self._out.new_velocity]
        acc = [float(a) for a in self._out.new_acceleration]
        for i, p in enumerate(pos):
            if (p <= 0.0 and vel[i] < 0.0) or (p >= self.stroke and vel[i] > 0.0):
                vel[i] = 0.0
                acc[i] = 0.0
        self.position = pos
        self.velocity = vel
        self.acceleration = acc

    def _step_slew(self, x_hat, dt):
        step = self.v_max * dt
        pos = list(self.position)
        vel = [0.0] * self.dofs
        for i in range(self.dofs):
            delta = x_hat[i] - pos[i]
            if delta > step:
                delta = step
            elif delta < -step:
                delta = -step
            pos[i] = min(self.stroke, max(0.0, pos[i] + delta))
            vel[i] = delta / dt
        self.position = pos
        self.velocity = vel
        self.acceleration = [0.0] * self.dofs


def self_check():
    """不接手套：阶跃应平滑到位，静止噪声应被压低，两关节互不等待。"""
    import random

    failures = []
    smoother = JointSmoother(6, 1000.0, name="自检")
    t = 0.0
    smoother.seed([0.0] * 6, now=t)
    prev = 0.0
    series = []
    for _ in range(100):
        t += 0.02
        out = smoother.update([1000.0] * 6, now=t)
        series.append(out[0])
        if out[0] + 1e-3 < prev:
            failures.append(f"阶跃回退: {prev:.2f} -> {out[0]:.2f}")
            break
        if abs(smoother.velocity[0]) > smoother.v_max * 1.05:
            failures.append(f"速度超限: {smoother.velocity[0]:.1f}")
            break
        if out[0] < -1e-3 or out[0] > 1000.0 + 1e-3:
            failures.append(f"行程越界: {out[0]:.2f}")
            break
        prev = out[0]
    if series[-1] < 900.0:
        failures.append(f"2 秒后仍未接近终点: {series[-1]:.1f}")

    t = 0.0
    smoother.seed([0.0] * 6, now=t)
    raw = [1000.0, 200.0, 0.0, 0.0, 0.0, 0.0]
    arrive = [None, None]
    for step in range(100):
        t += 0.02
        out = smoother.update(raw, now=t)
        if arrive[0] is None and out[0] >= 900.0:
            arrive[0] = step
        if arrive[1] is None and out[1] >= 180.0:
            arrive[1] = step
    if smoother.using_ruckig:
        if arrive[0] is None or arrive[1] is None:
            failures.append(f"分关节未到位: {arrive}")
        elif arrive[1] + 5 >= arrive[0]:
            failures.append(f"短行程被长行程拖住: 关节1第{arrive[1]}拍, 关节0第{arrive[0]}拍")

    t = 0.0
    smoother.seed([500.0] * 6, now=t)
    rng = random.Random(1)
    raws = []
    outs = []
    for _ in range(80):
        t += 0.02
        sample = 500.0 + rng.uniform(-8.0, 8.0)
        raws.append(sample)
        outs.append(smoother.update([sample] * 6, now=t)[0])

    def _var(xs):
        mean = sum(xs) / len(xs)
        return sum((x - mean) ** 2 for x in xs) / len(xs)

    if _var(outs) >= _var(raws):
        failures.append(f"静止噪声未被压低: 输出方差 {_var(outs):.2f}, 输入 {_var(raws):.2f}")

    if failures:
        print("[自检] 未通过")
        for item in failures:
            print(f"  - {item}")
        return 1
    backend = "Ruckig" if smoother.using_ruckig else "仅一欧元"
    print(f"[自检] 通过 ({backend})。阶跃终点 {series[-1]:.1f}，静止输出方差 {_var(outs):.2f} < 输入 {_var(raws):.2f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(self_check())
