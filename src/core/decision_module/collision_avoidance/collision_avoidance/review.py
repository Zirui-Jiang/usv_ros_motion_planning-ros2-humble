# 独立安全复核（报告 4.5、4.7.9、4.8）：对要发布的参考轨迹本身逐时刻复核，不用规划的代价函数和推演结果——
# 主要预测模式在若干倍标准差下不进入碰撞净距、轨迹末端按减速度刹停的一段同样不碰、航速与转艏角速度不超过船的能力、
# 所用目标数据没有过期。不通过的轨迹不发布；全部候选都不通过时由选择环节进入紧急处置。
"""Independent release review of a reference trajectory.

The review is evaluated on the trajectory that would be published (the
8-column LOS output), not on the tactical rollout, and its thresholds are
not weights: ``hard_distance`` between bounding circles for every prediction
mode whose probability is at least ``review_mode_weight``, widened by
``review_sigma`` standard deviations; the same along the straight braking
tail from the trajectory's last state at ``deceleration`` (terminal margin);
speed and yaw-rate limits of the vessel; target data no older than
``target_timeout``. The static map is checked separately by the swept
footprint check that every trajectory already goes through.
"""
from dataclasses import dataclass, field
import math

import numpy as np

from .prediction import predict_modes

# 数值容差：航速（米/秒）与转艏角速度（相对上限的比例）。轨迹的曲率由离散点求得，留一点余量。
_SPEED_TOLERANCE = 0.05
_YAW_RATE_TOLERANCE = 1.5


# 复核结果：是否通过、失败项、轨迹与刹停段上的最小净距（米，按主要模式减去 review_sigma 倍标准差；没有目标为 None）。
@dataclass(frozen=True)
class Review:
    passed: bool
    failures: tuple = ()
    clearance: float | None = None
    terminal: float | None = None


# 门禁结果：选择环节为候选调用 gate(execution) 得到它；trajectory 为生成的参考轨迹（生成或扫掠失败为 None）。
@dataclass(frozen=True)
class GateResult:
    ok: bool
    trajectory: object = None
    failures: tuple = ()
    clearance: float | None = None
    detail: dict = field(default_factory=dict)


# 刹停段：从 (x, y, 艏向, 航速) 按减速度直线刹停，每 step 秒一个点，返回相对时间与位置（不含起点）。
def braking_tail(x, y, heading, speed, deceleration, step=0.5):
    if speed <= 1e-3 or deceleration <= 0:
        return np.zeros(0), np.zeros((0, 2))
    duration = speed / deceleration
    t = np.arange(step, duration + step, step)
    t = np.minimum(t, duration)
    travelled = speed * t - 0.5 * deceleration * t * t
    return t, np.column_stack((x + travelled * math.cos(heading), y + travelled * math.sin(heading)))


# 各点到各目标主要模式的最小净距（米）：两船外接圆之间的距离减去 review_sigma 倍视线方向标准差。
def _clearance(points, times, targets, config, own_radius):
    prediction = predict_modes(targets, times, config)
    dx = points[None, None, :, 0] - prediction.x
    dy = points[None, None, :, 1] - prediction.y
    distance = np.hypot(dx, dy)
    if prediction.uncertain:
        with np.errstate(invalid="ignore", divide="ignore"):
            variance = (prediction.sxx * dx * dx + 2 * prediction.sxy * dx * dy + prediction.syy * dy * dy)
            sigma = np.sqrt(np.maximum(variance, 0.0)) / np.maximum(distance, 1e-9)
        distance = distance - config.review_sigma * sigma
    major = prediction.weight >= config.review_mode_weight - 1e-12                      # (M, Q)
    gap = distance - own_radius - prediction.radius[:, None, None]
    gap = np.where(major[:, :, None], gap, np.inf)
    return float(gap.min()) if gap.size else None


# 目标在 time 时刻是否位于轨迹点 row（8 列）的船首方向（相对位置在艏向上的投影为正）。
def _ahead_of(row, target, time):
    x, y = target.position_at(time)
    return (x - row[2]) * math.cos(row[4]) + (y - row[3]) * math.sin(row[4]) > 0.0


# 复核一条参考轨迹。points 为 8 列轨迹 (t, s, x, y, 艏向, 曲率, 航速, 加速度)，stamp 为其起点时刻（与目标同一时钟）；
# limits 为 (velocity_max 米/秒, yaw_rate_max 弧度/秒)。
def review_trajectory(points, stamp, targets, config, own_radius, limits):
    """Return a :class:`Review` of the trajectory ``points`` starting at ``stamp``."""
    points = np.asarray(points, dtype=float)
    failures = []
    if points.ndim != 2 or points.shape[1] < 8 or not len(points) or not np.isfinite(points).all():
        return Review(False, ("invalid trajectory",))
    velocity_max, yaw_rate_max = limits
    speed = points[:, 6]
    if np.any(speed > velocity_max + _SPEED_TOLERANCE) or np.any(speed < -_SPEED_TOLERANCE):
        failures.append("speed limit")
    if len(points) > 1:
        dt = np.diff(points[:, 0])
        turn = np.abs(np.diff(np.unwrap(points[:, 4])))
        rate = np.where(dt > 1e-6, turn / np.where(dt > 1e-6, dt, 1.0), 0.0)
        if np.any(rate > yaw_rate_max * _YAW_RATE_TOLERANCE + 1e-3):
            failures.append("yaw rate limit")
    stale = [t.id for t in targets if stamp - t.stamp > config.target_timeout]
    if stale:
        failures.append(f"stale targets {sorted(stale)}")
    clearance = terminal = None
    if targets:
        clearance = _clearance(points[:, 2:4], stamp + points[:, 0], targets, config, own_radius)
        if clearance is not None and clearance < config.hard_distance:
            failures.append(f"target clearance {clearance:.2f} m < {config.hard_distance:g} m")
        last = points[-1]
        tail_t, tail = braking_tail(last[2], last[3], last[4], max(float(last[6]), 0.0), config.deceleration)
        # 刹停段只对末端时刻在本船船首方向的目标复核：从船尾追上来的目标，停船本身就不安全，对它的安全由整条轨迹的
        # 逐时刻净距负责（否则被快船追越时任何方案都过不了这一项）。
        ahead = [t for t in targets if _ahead_of(last, t, stamp + last[0])]
        if len(tail) and ahead:
            terminal = _clearance(tail, stamp + last[0] + tail_t, ahead, config, own_radius)
            if terminal is not None and terminal < config.hard_distance:
                failures.append(f"terminal braking clearance {terminal:.2f} m < {config.hard_distance:g} m")
    return Review(not failures, tuple(failures), clearance, terminal)
