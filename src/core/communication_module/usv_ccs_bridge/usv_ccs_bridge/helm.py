# CCS 平台的本船操纵：从决策参考轨迹取期望艏向和航速，换成 $OSJET 的方位角（舵令）和油门（车钟）；与 ROS 无关。
"""Helm and telegraph orders for the CCS platform.

The platform's ``$OSJET`` takes azimuth orders (-45..45 degrees, one
decimal) and integer throttle (engine-speed) orders (0..100 percent, astern by the bucket); they
play the part of the former rudder and stepless-telegraph orders. Rudder
orders here are starboard positive like a rudder; the adapter multiplies them
by ``protocol.AZIMUTH_SIGN`` into the platform's port-positive azimuth. The
platform reports the vessel once per second, so both loops run at 1 Hz.

Heading uses the steady-state Nomoto gain of the hull: a rudder angle delta
(degrees) turns the vessel at K(U) * delta degrees per second with
K(U) = rudder_gain_per_speed * U. The default gain comes from the Transas
rescue-vessel manoeuvring booklet (10 degrees of rudder at 37.5 kn gives
318.5 degrees per minute). The order asks for a heading-error decay with time
constant ``heading_time_constant``: delta = error / (K(U) * tau), which keeps
the sampled loop stable while tau is several sample periods.

Speed uses the platform's speed table (percent -> knots) as feedforward and a
PI correction on speed over ground.
"""
from dataclasses import dataclass
import math
from typing import Optional

from .protocol import AZIMUTH_LIMIT, KNOT, POWER_LIMIT


# 角度差归一到 (-180, 180] 度。
def wrap_degrees(angle):
    angle = math.fmod(angle, 360.0)
    if angle > 180.0:
        angle -= 360.0
    elif angle <= -180.0:
        angle += 360.0
    return angle


# ROS 地图系偏航角（弧度，东为 0、逆时针为正）换成真北顺时针的航向度。
def compass_from_yaw(yaw):
    return (90.0 - math.degrees(yaw)) % 360.0


# 期望艏向（真北顺时针度）、期望航速（米/秒）与所追的轨迹点（地图坐标）。
@dataclass(frozen=True)
class Guidance:
    heading: float
    speed_mps: float
    target: tuple


# 纯追踪：取离船最近的轨迹点，沿弧长向前 lookahead 米处的点作为追踪点，指向它的方位即期望艏向；
# 期望航速取追踪点的参考航速。不能取最近点：轨迹从规划时的船位和航速起步，最近点的航速就是船当时的航速，
# 拿它当目标等于让船保持现速，参考里的加减速永远传不到车钟。points 行为 (t, s, x, y, theta, kappa, v, ...)。
def pursue(points, x, y, lookahead):
    """Pure pursuit on a decision reference trajectory."""
    if not points:
        return None
    nearest = min(range(len(points)), key=lambda i: math.hypot(points[i][2] - x, points[i][3] - y))
    goal_s = points[nearest][1] + max(lookahead, 0.0)
    target = next((row for row in points[nearest:] if row[1] >= goal_s), points[-1])
    dx, dy = target[2] - x, target[3] - y
    if math.hypot(dx, dy) < 1e-6:
        heading = compass_from_yaw(target[4])
    else:
        heading = compass_from_yaw(math.atan2(dy, dx))
    return Guidance(heading, max(target[6], 0.0), (target[2], target[3]))


# 舵令参数：舵令上限（度）、期望艏向误差衰减时间常数（秒）、单位航速的舵效（度/秒每度舵角每米/秒）、算舵效的最低航速。
# 舵令上限默认仍为 35 度（控制器按它调过）；$OSJET 允许到 45 度。
@dataclass(frozen=True)
class HelmConfig:
    rudder_limit: int = 35
    heading_time_constant: float = 5.0
    rudder_gain_per_speed: float = 0.0275
    min_gain_speed: float = 2.0

    def __post_init__(self):
        if not 0 < self.rudder_limit <= AZIMUTH_LIMIT:
            raise ValueError(f"rudder_limit must be in (0, {AZIMUTH_LIMIT}]")
        if min(self.heading_time_constant, self.rudder_gain_per_speed, self.min_gain_speed) <= 0:
            raise ValueError("helm time constant, gain and minimum speed must be positive")


# 舵令（度，1 位小数，右正）：艏向误差除以 K(U)·τ 并限幅；期望艏向在右舷时出右舵。
def rudder_order(desired_heading, heading, speed_mps, config):
    """Return the rudder (azimuth) order that steers towards ``desired_heading``."""
    error = wrap_degrees(desired_heading - heading)
    gain = config.rudder_gain_per_speed * max(abs(speed_mps), config.min_gain_speed)
    rudder = error / (gain * config.heading_time_constant)
    return round(min(max(rudder, -config.rudder_limit), config.rudder_limit), 1)


# 无级车钟：速度表前馈加对地航速的比例积分修正；期望航速为零时车钟归零并清积分。
# 积分只在航速误差不超过 integral_band 节时累积：停船后重新起步那段大误差由前馈负责，否则积分攒满，追上后会冲过头。
class Telegraph:
    """Stepless telegraph order from the speed table plus a PI correction."""

    def __init__(self, entries, kp=2.0, ki=0.2, integral_limit=20.0, limit=POWER_LIMIT, integral_band=2.0):
        ahead = sorted((float(p), float(k)) for p, k in entries if p > 0 and k > 0)
        if not ahead:
            raise ValueError("the speed table needs at least one ahead entry with positive speed")
        if any(b[1] <= a[1] for a, b in zip(ahead, ahead[1:])):
            raise ValueError("ahead speeds must increase with the telegraph order")
        if not 0 < limit <= POWER_LIMIT or min(kp, ki, integral_limit, integral_band) < 0:
            raise ValueError("telegraph gains must be nonnegative and the limit within (0, 100]")
        self.table = [(0.0, 0.0)] + ahead
        self.kp, self.ki, self.integral_limit, self.limit = kp, ki, integral_limit, limit
        self.integral_band = integral_band
        self.integral = 0.0

    # 没有速度表时的线性兜底：100% 对应 max_knots。
    @classmethod
    def linear(cls, max_knots, **kwargs):
        return cls([(100.0, max_knots)], **kwargs)

    @property
    def max_knots(self):
        return self.table[-1][1]

    # 按速度表线性插值，求达到 knots 所需的车钟百分比。
    def feedforward(self, knots):
        if knots <= 0.0:
            return 0.0
        for (p0, k0), (p1, k1) in zip(self.table, self.table[1:]):
            if knots <= k1:
                return p0 + (p1 - p0) * (knots - k0) / (k1 - k0)
        return self.table[-1][0]

    def reset(self):
        self.integral = 0.0

    # dt 为距上次更新的秒数；输出限幅在 [0, limit] 内（只前进，不倒车）。
    def update(self, desired_knots, measured_knots, dt):
        if desired_knots <= 0.05:
            self.reset()
            return 0
        error = desired_knots - measured_knots
        if abs(error) <= self.integral_band:
            self.integral = min(max(self.integral + self.ki * error * max(dt, 0.0), -self.integral_limit),
                                self.integral_limit)
        order = self.feedforward(desired_knots) + self.kp * error + self.integral
        return int(round(min(max(order, 0.0), self.limit)))


# 期望航速（节）：没有参考时保持场景初始航速。
def desired_knots(guidance: Optional[Guidance], fallback_knots):
    if guidance is None:
        return fallback_knots
    return guidance.speed_mps / KNOT
