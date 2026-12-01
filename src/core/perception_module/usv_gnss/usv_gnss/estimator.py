# 把 RMC 定位与 TRA 艏向合成本船平面状态：经纬度转地图 ENU、扣天线杆臂、对地速度转船体系，并在两次测量之间按匀速外推。
"""Combine GNSS fixes and dual-antenna headings into a planar vessel state.

Pure Python; times are monotonic seconds supplied by the caller. The receiver
outputs 1 Hz while navigation treats a state older than
``navigation.state_timeout`` (0.5 s) as lost, so ``state(now)`` extrapolates the
latest measurements at constant velocity and yaw rate, but never beyond
``max_age`` seconds: after that the state is withheld and navigation stops.
"""
from dataclasses import dataclass
import math
from typing import Optional

from common.geodesy import GeoReference, heading_to_yaw

# 相邻两次艏向间隔超过此秒数时不做差分，角速度记 0。
RATE_MAX_GAP = 2.0
# 没有航迹向时，对地速度低于此值（米/秒）按静止处理。
COURSE_MIN_SPEED = 0.05


def _wrap(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


# 输出给 odom 的平面状态：地图 ENU 坐标（米）、ROS yaw（弧度）、船体系 u/v（米/秒）与 r（弧度/秒）。
@dataclass(frozen=True)
class VesselEstimate:
    x: float
    y: float
    yaw: float
    u: float
    v: float
    r: float
    fix_age: float
    heading_age: float


@dataclass(frozen=True)
class _Fix:
    time: float
    east: float
    north: float
    velocity_east: float
    velocity_north: float


@dataclass(frozen=True)
class _Heading:
    time: float
    yaw: float
    rate: float


# 估计器配置：origin 为空时以第一个有效定位为地图原点；antenna_x/y 为主天线在船体系（前、左）中的位置。
@dataclass(frozen=True)
class EstimatorConfig:
    origin: Optional[GeoReference] = None
    antenna_x: float = 0.0
    antenna_y: float = 0.0
    heading_offset_deg: float = 0.0
    heading_qualities: tuple = (4,)
    max_age: float = 1.5

    def __post_init__(self):
        if not all(math.isfinite(value) for value in (self.antenna_x, self.antenna_y, self.heading_offset_deg)):
            raise ValueError("antenna offsets and heading offset must be finite")
        if not 0.0 < self.max_age <= 10.0:
            raise ValueError("max_age must lie in (0, 10] s")
        if not self.heading_qualities:
            raise ValueError("heading_qualities must accept at least one TRA quality value")


# 有状态的估计器：分别记最新定位与最新艏向，任一失效即不给状态，并在 reason 里写明原因。
class GnssEstimator:
    def __init__(self, config: EstimatorConfig):
        self.config = config
        self.origin = config.origin
        self._fix: Optional[_Fix] = None
        self._heading: Optional[_Heading] = None
        self.fix_reason = "no RMC received"
        self.heading_reason = "no GPTRA received"

    # 有效 RMC 更新定位；无效（status V、模式 N 等）立即作废旧定位，不再外推。
    def update_fix(self, rmc, now: float) -> bool:
        if not rmc.valid:
            self._fix = None
            self.fix_reason = f"RMC invalid (status {rmc.status or '-'}, mode {rmc.mode or '-'})"
            return False
        if self.origin is None:
            self.origin = GeoReference(rmc.latitude, rmc.longitude)
        east, north, _ = self.origin.to_local(rmc.latitude, rmc.longitude)
        speed = rmc.speed or 0.0
        if rmc.course is None or speed < COURSE_MIN_SPEED:
            velocity = (0.0, 0.0)
        else:
            course = math.radians(rmc.course)
            velocity = (speed * math.sin(course), speed * math.cos(course))
        self._fix = _Fix(now, east, north, *velocity)
        self.fix_reason = ""
        return True

    # 解状态在接受集合内的 TRA 更新艏向，并与上一条艏向差分出角速度；否则作废旧艏向。
    def update_heading(self, tra, now: float) -> bool:
        if tra.quality not in self.config.heading_qualities:
            self._heading = None
            self.heading_reason = (f"GPTRA quality {tra.quality} not in accepted "
                                   f"{list(self.config.heading_qualities)}")
            return False
        yaw = heading_to_yaw((tra.heading + self.config.heading_offset_deg) % 360.0)
        rate = 0.0
        previous = self._heading
        if previous is not None and 0.0 < now - previous.time <= RATE_MAX_GAP:
            rate = _wrap(yaw - previous.yaw) / (now - previous.time)
        self._heading = _Heading(now, yaw, rate)
        self.heading_reason = ""
        return True

    # 当前时刻的状态；缺定位/艏向或测量超过 max_age 时返回 None，原因见 reason。
    def state(self, now: float) -> Optional[VesselEstimate]:
        fix, heading = self._fix, self._heading
        if fix is None or heading is None:
            return None
        fix_age, heading_age = now - fix.time, now - heading.time
        if max(fix_age, heading_age) > self.config.max_age:
            return None
        fix_dt, heading_dt = max(0.0, fix_age), max(0.0, heading_age)
        yaw = _wrap(heading.yaw + heading.rate * heading_dt)
        cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
        # 杆臂：主天线在地图系中相对船体原点的偏移，位置和速度都要扣掉（天线速度 = 船速 + r × 杆臂）。
        arm_east = cos_yaw * self.config.antenna_x - sin_yaw * self.config.antenna_y
        arm_north = sin_yaw * self.config.antenna_x + cos_yaw * self.config.antenna_y
        velocity_east = fix.velocity_east + heading.rate * arm_north
        velocity_north = fix.velocity_north - heading.rate * arm_east
        x = fix.east + fix.velocity_east * fix_dt - arm_east
        y = fix.north + fix.velocity_north * fix_dt - arm_north
        u = cos_yaw * velocity_east + sin_yaw * velocity_north
        v = -sin_yaw * velocity_east + cos_yaw * velocity_north
        return VesselEstimate(x, y, yaw, u, v, heading.rate, fix_age, heading_age)

    # 不给状态时的原因，供日志与状态话题使用。
    def reason(self, now: float) -> str:
        if self._fix is None:
            return self.fix_reason
        if self._heading is None:
            return self.heading_reason
        fix_age, heading_age = now - self._fix.time, now - self._heading.time
        if fix_age > self.config.max_age:
            return f"RMC fix is {fix_age:.1f} s old (max_age {self.config.max_age:g} s)"
        if heading_age > self.config.max_age:
            return f"GPTRA heading is {heading_age:.1f} s old (max_age {self.config.max_age:g} s)"
        return ""
