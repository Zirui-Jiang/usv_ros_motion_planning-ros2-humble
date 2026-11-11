# 绕圆值守、随漂值守：值守任务的阶段记录和绕圆航点的几何，与 ROS 无关。
"""Orbit and drift guarding after the final mandatory waypoint of a route."""
from dataclasses import dataclass
import math

from common.math_helper import wrap_angle


# 值守方式，取值与 NavigateRoute 请求的 guard_mode 一致；定点保持（HOLD）仍由航控的终点值守完成，不建 GuardTask。
GUARD_HOLD, GUARD_ORBIT, GUARD_DRIFT = 0, 1, 2
GUARD_MODES = {GUARD_HOLD: 'HOLD', GUARD_ORBIT: 'ORBIT', GUARD_DRIFT: 'DRIFT'}
# 一圈的航点数上下限；按 navigation.guard_orbit_spacing 的弧长间距取点。
ORBIT_MIN_POINTS, ORBIT_MAX_POINTS = 12, 72
# 进入绕圆时一次给两圈航点，剩下不足一圈时再接一圈，必经点总数不超过 RouteProgress 的 255 个。
ORBIT_LAPS = 2
# 各阶段：ROUTE 走原航路去值守中心；ORBITING 绕圆；DRIFTING 零推力随漂；RETURNING 漂出半径后开回值守中心。
PHASE_REASONS = {
    'ROUTE': 'Navigating to the guard centre',
    'ORBITING': 'Orbiting the guard centre',
    'DRIFTING': 'Drifting inside the guard radius',
    'RETURNING': 'Drifted out of the guard radius; returning to the centre',
}


# 一次绕圆或随漂值守：center 为值守中心（最后一个必经点，地图坐标），radius 为绕圆半径或随漂允许半径（米），
# speed 为绕圆、回位航速（米/秒）；angle 为已生成的最后一个绕圆航点的方位角（ROS 弧度，自圆心量起）。
@dataclass
class GuardTask:
    mode: int
    center: tuple
    radius: float
    speed: float
    clockwise: bool = True
    phase: str = 'ROUTE'
    angle: float = 0.
    lap_points: int = ORBIT_MIN_POINTS

    @property
    def name(self):
        return GUARD_MODES[self.mode]

    @property
    def reason(self):
        return PHASE_REASONS[self.phase]

    def distance(self, x, y):
        return math.hypot(x - self.center[0], y - self.center[1])

    def summary(self):
        return dict(mode=self.name, phase=self.phase, center=list(self.center), radius=self.radius,
                    speed=self.speed, clockwise=self.clockwise)


# 一圈取多少个航点：弧长间距约为 spacing 米，限在 ORBIT_MIN_POINTS～ORBIT_MAX_POINTS 之间。
def orbit_point_count(radius, spacing):
    if not (math.isfinite(radius) and radius > 0. and math.isfinite(spacing) and spacing > 0.):
        raise ValueError('Orbit radius and spacing must be finite and positive')
    return max(ORBIT_MIN_POINTS, min(ORBIT_MAX_POINTS, math.ceil(2. * math.pi * radius / spacing)))


def orbit_points(center, radius, start_angle, clockwise, count, laps, speed):
    """Return ``laps * count`` waypoints (x, y, tangent yaw, speed), the first one step past ``start_angle``.

    Angles are ROS map angles measured at the centre (counter-clockwise from +x);
    a clockwise orbit steps the angle down and travels along angle - pi/2.
    """
    step = (-1. if clockwise else 1.) * 2. * math.pi / count
    tangent = -.5 * math.pi if clockwise else .5 * math.pi
    points = []
    for k in range(1, laps * count + 1):
        angle = start_angle + k * step
        points.append((center[0] + radius * math.cos(angle), center[1] + radius * math.sin(angle),
                       wrap_angle(angle + tangent), speed))
    return points


# 船位在圆心上时（停在值守中心后才开始绕圆）以船头方向为切入方位，否则取船相对圆心的方位。
def entry_angle(center, x, y, heading):
    dx, dy = x - center[0], y - center[1]
    return heading if math.hypot(dx, dy) < 1e-6 else math.atan2(dy, dx)
