# 归一化推力到电调脉宽的换算、上电解锁等待与命令超时判定；纯 Python，不依赖 ROS 和硬件。
"""Pulse-width mapping and command freshness for two ESC channels.

Every path that is not a fresh, finite command ends at the neutral pulse, so a
stale publisher, a NaN or an unconfigured reverse range can never spin a motor.
"""
import math
from dataclasses import dataclass


# 一路电调的脉宽设置（微秒）：中位停转，正向到 forward_max_us，允许倒车时反向到 reverse_min_us。
@dataclass(frozen=True)
class PulseConfig:
    neutral_us: float = 1500.0
    forward_max_us: float = 2000.0
    reverse_min_us: float = 1000.0
    allow_reverse: bool = False
    # 电调起转死区：非零命令直接从中位 ± deadband_us 起步。
    deadband_us: float = 0.0
    # 绝对值不超过此值的命令视为零，避免浮点噪声让电机抖动。
    command_epsilon: float = 1e-3

    # 校验脉宽先后关系与死区范围；配错时启动即报错，而不是让电机按错误行程转。
    def __post_init__(self):
        values = (self.neutral_us, self.forward_max_us, self.reverse_min_us,
                  self.deadband_us, self.command_epsilon)
        if not all(isinstance(value, (int, float)) and math.isfinite(value) for value in values):
            raise ValueError("pulse settings must be finite numbers")
        if not 500.0 <= self.reverse_min_us < self.neutral_us < self.forward_max_us <= 2500.0:
            raise ValueError("pulses must satisfy 500 <= reverse_min_us < neutral_us < forward_max_us <= 2500")
        span = min(self.forward_max_us - self.neutral_us, self.neutral_us - self.reverse_min_us)
        if not 0.0 <= self.deadband_us < span:
            raise ValueError("deadband_us must lie in [0, smallest stroke)")
        if not 0.0 <= self.command_epsilon < 1.0:
            raise ValueError("command_epsilon must lie in [0, 1)")


# 把 [-1, 1] 的归一化命令换成脉宽；非有限值、近零值和未允许的倒车都回中位。
def command_to_pulse(command, config, inverted=False):
    """Return the ESC pulse width in microseconds for one normalized command."""
    try:
        value = float(command)
    except (TypeError, ValueError):
        return config.neutral_us
    if not math.isfinite(value):
        return config.neutral_us
    value = max(-1.0, min(1.0, -value if inverted else value))
    if abs(value) <= config.command_epsilon:
        return config.neutral_us
    if value > 0.0:
        start = config.neutral_us + config.deadband_us
        return start + value * (config.forward_max_us - start)
    if not config.allow_reverse:
        # A forward-only ESC must not receive a pulse below neutral.
        return config.neutral_us
    start = config.neutral_us - config.deadband_us
    return start + value * (start - config.reverse_min_us)


# 限制一路脉宽每拍的变化量：要停（目标为中位）或要换转向时直接回中位，其余每拍最多改 max_step_us。
def ramp_pulse(previous, target, neutral, max_step_us):
    """Move one channel from ``previous`` towards ``target`` by at most ``max_step_us``.

    Stopping is never slowed down: a neutral target is applied at once, and a
    change of direction drops to neutral first and ramps up from there.
    """
    if max_step_us <= 0.0 or target == neutral:
        return target
    if (previous - neutral) * (target - neutral) < 0.0:
        return neutral
    return previous + max(-max_step_us, min(max_step_us, target - previous))


# 两路命令的时效与解锁状态：上电先保持中位 arm_time 秒，任一路超时或从未收到都两路回中位。
class PulseScheduler:
    """Combine the latest left/right commands into a safe pulse pair."""

    SIDES = ("left", "right")

    # 记录配置与启动时刻；时间统一用调用方给的单调时钟秒数。max_step_us 为每次输出的脉宽变化上限，0 不限。
    def __init__(self, config, command_timeout, arm_time, start_time,
                 left_inverted=False, right_inverted=False, max_step_us=0.0):
        if not (math.isfinite(command_timeout) and command_timeout > 0.0):
            raise ValueError("command_timeout must be positive")
        if not (math.isfinite(arm_time) and arm_time >= 0.0):
            raise ValueError("arm_time must be nonnegative")
        if not (math.isfinite(max_step_us) and max_step_us >= 0.0):
            raise ValueError("max_step_us must be nonnegative (0 disables the limit)")
        self.config = config
        self.command_timeout = float(command_timeout)
        self.arm_until = float(start_time) + float(arm_time)
        self.inverted = {"left": bool(left_inverted), "right": bool(right_inverted)}
        self.max_step_us = float(max_step_us)
        self.latest = {side: None for side in self.SIDES}
        self.last = {side: config.neutral_us for side in self.SIDES}

    # 保存某一路的最新命令及收到时刻。
    def command(self, side, value, now):
        if side not in self.latest:
            raise ValueError(f"unknown thruster side: {side}")
        self.latest[side] = (value, float(now))

    # 返回 (左脉宽, 右脉宽, 状态)；状态为 ARMING / WAITING / STALE / ACTIVE。每次调用算一拍，变化量按 max_step_us 限制。
    def output(self, now):
        neutral = self.config.neutral_us
        if now < self.arm_until:
            state = "ARMING"
        elif any(self.latest[side] is None for side in self.SIDES):
            state = "WAITING"
        elif any(now - self.latest[side][1] > self.command_timeout for side in self.SIDES):
            # Both motors stop together so a single dead topic cannot spin the boat in place.
            state = "STALE"
        else:
            state = "ACTIVE"
        for side in self.SIDES:
            target = neutral if state != "ACTIVE" else command_to_pulse(
                self.latest[side][0], self.config, self.inverted[side])
            self.last[side] = ramp_pulse(self.last[side], target, neutral, self.max_step_us)
        return self.last["left"], self.last["right"], state
