# 脉宽换算与解锁/超时判定的纯 Python 测试。
"""Pulse mapping must fail safe to neutral."""
import math

import pytest

from usv_thruster_pwm.pulse import PulseConfig, PulseScheduler, command_to_pulse


# 正向线性映射：0 为中位，1 为满行程，超出范围被截断。
def test_forward_commands_map_linearly_and_saturate():
    config = PulseConfig()
    assert command_to_pulse(0.0, config) == 1500.0
    assert command_to_pulse(0.5, config) == pytest.approx(1750.0)
    assert command_to_pulse(1.0, config) == pytest.approx(2000.0)
    assert command_to_pulse(3.0, config) == pytest.approx(2000.0)


# 未允许倒车时负命令回中位；允许后按反向行程线性映射。
def test_reverse_is_neutral_unless_enabled():
    assert command_to_pulse(-0.8, PulseConfig()) == 1500.0
    config = PulseConfig(allow_reverse=True, reverse_min_us=1100.0)
    assert command_to_pulse(-0.5, config) == pytest.approx(1300.0)
    assert command_to_pulse(-2.0, config) == pytest.approx(1100.0)


# 死区：非零命令从中位加死区起步，满命令仍到满行程；近零命令保持中位。
def test_deadband_offsets_the_start_but_keeps_full_stroke():
    config = PulseConfig(deadband_us=75.0, allow_reverse=True)
    assert command_to_pulse(1e-4, config) == 1500.0
    assert command_to_pulse(0.01, config) == pytest.approx(1575.0 + 0.01 * 425.0)
    assert command_to_pulse(1.0, config) == pytest.approx(2000.0)
    assert command_to_pulse(-1.0, config) == pytest.approx(1000.0)


# 非有限值、无法转换的值都回中位；取反只翻转符号。
@pytest.mark.parametrize("value", [math.nan, math.inf, -math.inf, None, "bad"])
def test_invalid_commands_are_neutral(value):
    assert command_to_pulse(value, PulseConfig(allow_reverse=True)) == 1500.0


def test_inverted_channel_flips_the_sign():
    config = PulseConfig(allow_reverse=True)
    assert command_to_pulse(0.4, config, inverted=True) == pytest.approx(1300.0)


# 脉宽顺序或死区配错时构造即报错。
@pytest.mark.parametrize("kwargs", [
    {"neutral_us": 2100.0}, {"reverse_min_us": 1600.0}, {"forward_max_us": 2600.0},
    {"deadband_us": 600.0}, {"deadband_us": -1.0}, {"command_epsilon": 1.0}, {"neutral_us": math.nan},
])
def test_invalid_config_is_rejected(kwargs):
    with pytest.raises(ValueError):
        PulseConfig(**kwargs)


# 解锁期间、缺任一路、任一路超时都两路中位；两路新鲜时才输出命令。
def test_scheduler_arms_waits_and_times_out_both_sides():
    scheduler = PulseScheduler(PulseConfig(), command_timeout=0.5, arm_time=3.0, start_time=100.0)
    scheduler.command("left", 1.0, 100.5)
    scheduler.command("right", 1.0, 100.5)
    assert scheduler.output(101.0) == (1500.0, 1500.0, "ARMING")
    scheduler = PulseScheduler(PulseConfig(), command_timeout=0.5, arm_time=0.0, start_time=100.0)
    scheduler.command("left", 0.5, 100.0)
    assert scheduler.output(100.1) == (1500.0, 1500.0, "WAITING")
    scheduler.command("right", 1.0, 100.0)
    left, right, state = scheduler.output(100.2)
    assert (state, left, right) == ("ACTIVE", pytest.approx(1750.0), pytest.approx(2000.0))
    scheduler.command("left", 0.5, 100.6)
    assert scheduler.output(100.7) == (1500.0, 1500.0, "STALE")


def test_scheduler_rejects_unknown_side_and_bad_timing():
    scheduler = PulseScheduler(PulseConfig(), 0.5, 0.0, 0.0)
    with pytest.raises(ValueError):
        scheduler.command("lateral", 1.0, 0.0)
    with pytest.raises(ValueError):
        PulseScheduler(PulseConfig(), 0.0, 0.0, 0.0)
    with pytest.raises(ValueError):
        PulseScheduler(PulseConfig(), 0.5, -1.0, 0.0)


# 变化量限制：起步每拍最多加 50 us，减速也逐拍；目标为中位（停、刹车、超时）时一拍到位。
def test_ramp_limits_each_tick_but_stops_at_once():
    scheduler = PulseScheduler(PulseConfig(), command_timeout=0.5, arm_time=0.0, start_time=0.0, max_step_us=50.0)
    scheduler.command("left", 1.0, 0.0)
    scheduler.command("right", 0.2, 0.0)
    outputs = [scheduler.output(0.01 * tick)[:2] for tick in range(1, 4)]
    assert outputs == [(1550.0, 1550.0), (1600.0, 1600.0), (1650.0, 1600.0)]
    scheduler.command("left", 0.5, 0.04)
    scheduler.command("right", 0.2, 0.04)
    assert scheduler.output(0.05)[:2] == (1700.0, 1600.0)
    assert scheduler.output(0.06)[:2] == (1750.0, 1600.0)
    scheduler.command("left", 0.2, 0.07)
    scheduler.command("right", 0.2, 0.07)
    assert scheduler.output(0.08)[:2] == (1700.0, 1600.0)
    # Cancel / brake: zero (or, without reverse, negative) commands drop to neutral in one tick.
    scheduler.command("left", 0.0, 0.09)
    scheduler.command("right", -1.0, 0.09)
    assert scheduler.output(0.1) == (1500.0, 1500.0, "ACTIVE")


# 命令超时同样一拍回中位；之后恢复命令从中位重新爬升。
def test_ramp_stale_stops_at_once_and_restarts_from_neutral():
    scheduler = PulseScheduler(PulseConfig(), command_timeout=0.5, arm_time=0.0, start_time=0.0, max_step_us=50.0)
    for tick in range(10):
        scheduler.command("left", 1.0, 0.05 * tick)
        scheduler.command("right", 1.0, 0.05 * tick)
        scheduler.output(0.05 * tick)
    assert scheduler.output(0.5)[:2] == (2000.0, 2000.0)
    assert scheduler.output(1.2) == (1500.0, 1500.0, "STALE")
    scheduler.command("left", 1.0, 1.3)
    scheduler.command("right", 1.0, 1.3)
    assert scheduler.output(1.3)[:2] == (1550.0, 1550.0)


# 允许倒车时，正转切反转先回中位，再从中位按步长往下走；max_step_us 为 0 时不限。
def test_ramp_direction_change_passes_through_neutral():
    from usv_thruster_pwm.pulse import ramp_pulse
    assert ramp_pulse(1700.0, 1300.0, 1500.0, 50.0) == 1500.0
    assert ramp_pulse(1500.0, 1300.0, 1500.0, 50.0) == 1450.0
    assert ramp_pulse(1500.0, 2000.0, 1500.0, 0.0) == 2000.0
    with pytest.raises(ValueError):
        PulseScheduler(PulseConfig(), 0.5, 0.0, 0.0, max_step_us=-1.0)
