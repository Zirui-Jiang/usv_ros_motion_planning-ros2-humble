# 目标多模式预测：匀速（CV）与左右两个协调转弯（CTRV）模式；各模式用确定性西格玛点把目标状态的不确定度
# （位置、航速、航向，含数据龄期）传播到各预测时刻，得到位置均值与协方差（报告 4.7.2 (2)：IMM 模式 + 西格玛点）。
"""Multi-mode target prediction with deterministic sigma-point propagation.

Modes are constant velocity and two coordinated turns (left and right) that
turn at ``prediction_turn_rate_deg`` until the course has changed by
``prediction_turn_angle_deg`` and then continue straight. The decision layer
has no IMM tracker yet (that belongs to perception), so the mode
probabilities are configured priors; a tracker publishing mode probabilities
and covariances can replace them without changing the consumers.

The target state ``(x, y, speed, course)`` with diagonal standard deviations
is propagated through each mode with the symmetric unscented sigma set
(``2n`` points at ``±sqrt(n)`` standard deviations, equal weights), giving the
mean and covariance of the position at every time. Prediction runs from the
target's measurement stamp, so stale data automatically has a wider spread.
With all deviations zero and no turning mode the result equals the plain
constant-velocity extrapolation exactly.
"""
from dataclasses import dataclass
import math

import numpy as np


# 各目标、各模式、各时刻的位置均值与协方差，模式概率，以及目标半径与是否在运动。数组形状 (M, Q, N)、(M, Q)、(M,)。
@dataclass(frozen=True)
class Prediction:
    x: np.ndarray
    y: np.ndarray
    sxx: np.ndarray
    sxy: np.ndarray
    syy: np.ndarray
    course: np.ndarray
    weight: np.ndarray
    radius: np.ndarray
    moving: np.ndarray
    uncertain: bool

    @property
    def modes(self):
        return self.x.shape[1]

    # 匀速模式（第 0 个）的位置均值 (M, N)：规则判断、最近点与显示都按它。
    @property
    def nominal(self):
        return self.x[:, 0], self.y[:, 0]


# 模式的转艏角速度（弧度/秒）与概率：[匀速, 左转, 右转]；转弯概率为 0 时只有匀速。
def _modes(config):
    rate = math.radians(config.prediction_turn_rate_deg)
    p = config.prediction_turn_probability
    if p <= 0.0 or rate <= 0.0 or config.prediction_turn_angle_deg <= 0.0:
        return np.zeros(1), np.ones(1)
    return np.array([0.0, rate, -rate]), np.array([1.0 - p, 0.5 * p, 0.5 * p])


# 位置随时间：先以 omega 转到 turn_time（秒）再直航；omega 为 0 时是匀速。dt 可为负（测量时刻晚于预测时刻，按匀速回推）。
def _propagate(x, y, vx, vy, omega, turn_time, dt):
    speed = np.hypot(vx, vy)
    course = np.arctan2(vy, vx)
    if np.all(omega == 0.0):
        return x + vx * dt, y + vy * dt, np.broadcast_to(course, np.broadcast_shapes(course.shape, dt.shape))
    tau = np.clip(dt, 0.0, turn_time)
    turning = omega != 0.0
    safe_omega = np.where(turning, omega, 1.0)
    end = course + omega * tau
    # 转弯段的位移：(v/ω)(sin(c+ωτ) − sin c, cos c − cos(c+ωτ))；ω=0 时取极限 vτ(cos c, sin c)。
    arc_x = np.where(turning, speed / safe_omega * (np.sin(end) - np.sin(course)), speed * np.cos(course) * tau)
    arc_y = np.where(turning, speed / safe_omega * (np.cos(course) - np.cos(end)), speed * np.sin(course) * tau)
    rest = dt - tau
    return (x + arc_x + speed * np.cos(end) * rest, y + arc_y + speed * np.sin(end) * rest, end)


# 预测一组目标在各时刻（绝对时间，秒）的多模式位置分布。static_speed 以下的目标只有匀速模式（静止物不转弯）。
def predict_modes(targets, times, config):
    """Return a :class:`Prediction` for ``targets`` at absolute ``times``."""
    times = np.asarray(times, dtype=float)
    count, steps = len(targets), len(times)
    omegas, priors = _modes(config)
    modes = len(omegas)
    if not count:
        empty = np.empty((0, modes, steps))
        return Prediction(empty, empty, empty, empty, empty, empty, np.empty((0, modes)), np.empty(0),
                          np.empty(0, bool), False)
    x0 = np.array([t.x for t in targets])
    y0 = np.array([t.y for t in targets])
    vx0 = np.array([t.vx for t in targets])
    vy0 = np.array([t.vy for t in targets])
    radius = np.array([t.radius for t in targets])
    moving = np.hypot(vx0, vy0) >= config.static_speed
    dt = times[None, :] - np.array([t.stamp for t in targets])[:, None]               # (M, N)
    weight = np.where(moving[:, None], priors[None, :], np.r_[1.0, np.zeros(modes - 1)][None, :])
    turn_time = math.radians(config.prediction_turn_angle_deg) / max(math.radians(config.prediction_turn_rate_deg), 1e-9)
    sigma = np.array([config.position_sigma, config.position_sigma, config.speed_sigma,
                      math.radians(config.course_sigma_deg)])
    uncertain = bool(np.any(sigma > 0.0))
    if not uncertain:
        # 确定值：每个模式一条轨迹，协方差为 0。
        px, py, course = _propagate(x0[:, None, None], y0[:, None, None], vx0[:, None, None], vy0[:, None, None],
                                    omegas[None, :, None], turn_time, dt[:, None, :])
        zeros = np.zeros_like(px)
        return Prediction(px, py, zeros, zeros, zeros, course, weight, radius, moving, False)
    # 对称西格玛点：状态 (x, y, 航速, 航向) 各维 ±sqrt(4) 倍标准差，共 8 点、等权。
    n = 4
    offsets = np.zeros((2 * n, n))
    for i in range(n):
        offsets[2 * i, i], offsets[2 * i + 1, i] = math.sqrt(n), -math.sqrt(n)
    offsets *= sigma[None, :]
    speed0, course0 = np.hypot(vx0, vy0), np.arctan2(vy0, vx0)
    sx = x0[:, None] + offsets[None, :, 0]                                               # (M, S)
    sy = y0[:, None] + offsets[None, :, 1]
    sspeed = speed0[:, None] + offsets[None, :, 2]
    scourse = course0[:, None] + offsets[None, :, 3]
    svx, svy = sspeed * np.cos(scourse), sspeed * np.sin(scourse)
    px, py, course = _propagate(sx[:, None, :, None], sy[:, None, :, None], svx[:, None, :, None],
                                svy[:, None, :, None], omegas[None, :, None, None], turn_time, dt[:, None, None, :])
    mx, my = px.mean(axis=2), py.mean(axis=2)                                             # (M, Q, N)
    ex, ey = px - mx[:, :, None, :], py - my[:, :, None, :]
    sxx, sxy, syy = (ex * ex).mean(axis=2), (ex * ey).mean(axis=2), (ey * ey).mean(axis=2)
    # 均值航向取未扰动的那条（第 0 个西格玛点集合的平均会被 ±π 附近的回绕拉偏）。
    _, _, mean_course = _propagate(x0[:, None, None], y0[:, None, None], vx0[:, None, None], vy0[:, None, None],
                                   omegas[None, :, None], turn_time, dt[:, None, :])
    return Prediction(mx, my, sxx, sxy, syy, mean_course, weight, radius, moving, True)
