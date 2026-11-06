"""Heading controller with fixed ADRC-style feedback gains for the CN interface."""

import math

try:
    from .heading_linear_regression_filter import HeadingLinearRegressionFilter
except ImportError:
    from heading_linear_regression_filter import HeadingLinearRegressionFilter


def _wrap_angle(angle):
    return math.atan2(math.sin(float(angle)), math.cos(float(angle)))


def _saturate(value, lower, upper):
    return min(max(float(value), float(lower)), float(upper))


class ADRCController:
    """Fixed-gain heading controller for a 30 kg surface USV.

    Both heading inputs are radians. The error is filtered internally to
    obtain a smooth error rate; no neural-network tuning is used.
    """

    DEFAULTS = {
        "sample_time": 0.1,
        "k_p_heading": 1.5,
        "k_d_heading": 0.5,
        "k_i_heading": 0.03,
        "k_i_heading_add": 0.0,       # 新增：误差变化率对积分的贡献增益
        "moment_min": -2.0,
        "moment_max": 2.0,
        "integral_min": -0.25,
        "integral_max": 0.25,
        "error_reset_deg": 20.0,
        "filter_window_length": 10,
        "filter_history_length": 50,
    }

    def __init__(self, config=None):
        self.config = dict(self.DEFAULTS)
        self.update_config(config or {})
        cfg = self.config

        self.error_filter = HeadingLinearRegressionFilter(
            cfg["sample_time"], cfg["filter_window_length"],
            cfg["filter_history_length"]
        )
        self.reset()

    def update_config(self, config):
        candidate = {**self.config, **dict(config or {})}
        unknown = set(candidate) - set(self.DEFAULTS)
        if unknown:
            raise ValueError(f"Unknown ADRC config: {sorted(unknown)}")
        for key, value in candidate.items():
            value = float(value)
            if not math.isfinite(value):
                raise ValueError(f"{key} must be finite")
            candidate[key] = value
        if candidate["sample_time"] <= 0:
            raise ValueError("sample_time must be positive")
        if candidate["moment_min"] >= candidate["moment_max"]:
            raise ValueError("moment_min must be smaller than moment_max")
        if candidate["filter_window_length"] < 2:
            raise ValueError("filter_window_length must be at least 2")
        if (candidate["k_p_heading"] < 0
                or candidate["k_d_heading"] < 0
                or candidate["k_i_heading"] < 0
                or candidate["k_i_heading_add"] < 0):
            raise ValueError("heading gains must be nonnegative")
        self.config = candidate

    def reset(self):
        self.integral_heading = 0.0
        self.yaw_moment = 0.0
        if hasattr(self, "error_filter"):
            self.error_filter.reset()

    def compute(self, desire_psi, measured_psi, desire_speed,
                measured_speed, dt=None):
        del desire_speed, measured_speed
        cfg = self.config
        step = cfg["sample_time"] if dt is None else float(dt)
        if not math.isfinite(step) or step <= 0.0:
            raise ValueError("dt must be finite and positive")

        desire_psi = float(desire_psi)
        measured_psi = float(measured_psi)
        if not math.isfinite(desire_psi) or not math.isfinite(measured_psi):
            raise ValueError("heading inputs must be finite")

        # 1. 直接使用 measured_psi 计算误差
        error = _wrap_angle(measured_psi - desire_psi)

        # 2. 误差进滤波器，输出斜率作为误差变化率
        self.error_filter.update(error)
        _, error_rate, _ = self.error_filter.output()

        # 3. 积分项计算（增加了 k_i_heading_add * error_rate * step）
        integral_candidate = _saturate(
            self.integral_heading
            + cfg["k_i_heading"] * error * step
            + cfg["k_i_heading_add"] * error_rate * step,
            cfg["integral_min"], cfg["integral_max"]
        )

        # 4. 控制力矩计算
        moment_candidate = -(
            cfg["k_p_heading"] * error
            + cfg["k_d_heading"] * error_rate
            + integral_candidate
        )

        moment = _saturate(moment_candidate, cfg["moment_min"], cfg["moment_max"])

        # 5. 抗积分饱和
        saturated_against_error = (
            (moment_candidate > cfg["moment_max"] and error < 0.0)
            or (moment_candidate < cfg["moment_min"] and error > 0.0)
        )
        if not saturated_against_error:
            self.integral_heading = integral_candidate

        # 6. 大误差复位积分
        if abs(error) > math.radians(cfg["error_reset_deg"]):
            self.integral_heading = 0.0

        self.yaw_moment = float(moment)
        return self.yaw_moment


ADRCControllerUSV = ADRCController