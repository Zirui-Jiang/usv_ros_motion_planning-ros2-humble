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
