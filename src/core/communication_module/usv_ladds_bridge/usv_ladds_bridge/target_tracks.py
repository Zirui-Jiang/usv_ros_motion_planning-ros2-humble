# 0141 目标报文转成避碰用的目标列表：经纬度按与 0411 相同的原点换成地图坐标，绝对航速/航向换成地图系速度；
# 报文不给速度（为 0 或无效）时按同一批号前后两帧的位置差估计，估出之前（第一帧）缺省不发这个目标。与 ROS 无关。
"""Convert decoded 0141 targets into tracked targets for collision avoidance.

Assumptions, configurable because the feed is produced by another system:
``absSpeed`` is knots (``speed_scale`` converts to m/s), ``absCourse`` is
degrees from north, clockwise; ``batch`` is a per-platform unique target id
(``MMSI`` is used when ``batch`` is missing). The map frame is east/north as
for 0411 decoding. The radius is the larger of half the hull diagonal
(``shipLength``/``shipWidth``) and ``threatingRadius`` times
``threat_radius_scale``; ``default_radius`` is used when neither is known.
With ``hold_unknown`` a target whose velocity is not known yet (no moving
report and no previous frame to estimate from) is withheld until the next
frame instead of being passed on as stationary.
"""
from dataclasses import dataclass
import math

from common.geodesy import heading_to_yaw

from .obstacle_grid import is_obstacle_target

KNOT = 1852.0 / 3600.0
VELOCITY_SOURCES = ("auto", "report", "estimate")


def _number(value):
    return type(value) in (int, float) and math.isfinite(value)


# 一个批号最近一次的位置与速度估计。
@dataclass
class _Track:
    x: float
    y: float
    stamp: float
    vx: float = 0.0
    vy: float = 0.0
    estimated: bool = False


# 逐包转换并保留各批号的历史，用于估计速度；超过 max_gap 秒没出现的批号被忘掉。
class TrackConverter:
    def __init__(self, origin, *, speed_scale=KNOT, velocity_source="auto", default_radius=5.0,
                 threat_radius_scale=1.0, smoothing=0.5, max_gap=5.0, hold_unknown=True):
        if velocity_source not in VELOCITY_SOURCES:
            raise ValueError(f"velocity_source must be one of {VELOCITY_SOURCES}")
        values = (speed_scale, default_radius, threat_radius_scale, smoothing, max_gap)
        if not all(_number(v) for v in values) or speed_scale <= 0 or default_radius <= 0 \
                or threat_radius_scale < 0 or not 0 < smoothing <= 1 or max_gap <= 0:
            raise ValueError("invalid 0141 track conversion parameters")
        self.origin = origin
        self.speed_scale = float(speed_scale)
        self.velocity_source = velocity_source
        self.default_radius = float(default_radius)
        self.threat_radius_scale = float(threat_radius_scale)
        self.smoothing = float(smoothing)
        self.max_gap = float(max_gap)
        self.hold_unknown = bool(hold_unknown)
        self.tracks = {}

    # content 为已校验的 0141 业务对象（count/targets），stamp 为收到的时刻（秒）。返回 (目标字典列表, 跳过数)。
    def convert(self, content, stamp):
        result, skipped, seen = [], 0, set()
        for index, target in enumerate(content["targets"]):
            if not is_obstacle_target(target):
                continue
            latitude, longitude = target.get("latitude"), target.get("longitude")
            if not (_number(latitude) and _number(longitude) and -90 <= latitude <= 90 and -180 <= longitude <= 180):
                skipped += 1
                continue
            x, y, _ = self.origin.to_local(float(latitude), float(longitude))
            batch, mmsi = target.get("batch"), target.get("MMSI")
            if _number(batch) and batch >= 0:
                ident = f"b{int(batch)}"
            elif _number(mmsi) and mmsi > 0:
                ident = f"m{int(mmsi)}"
            else:
                ident = f"i{index}"
            if ident in seen:
                skipped += 1
                continue
            seen.add(ident)
            reported = self._reported(target)
            estimate = self._estimate(ident, x, y, stamp)
            moving = reported is not None and math.hypot(*reported) > 0
            if (self.hold_unknown and self.velocity_source != "report" and estimate is None
                    and not (self.velocity_source == "auto" and moving)):
                # 速度还不知道（报文没给航速、也还没有前一帧可估计）：这一帧先不发。按静止物发出去会让避碰按静止障碍
                # 选舷别，随后判成对遇也改不回来（11-01 CCS 对遇先向左转）。
                continue
            if self.velocity_source == "report":
                vx, vy = reported or (0.0, 0.0)
            elif self.velocity_source == "estimate":
                vx, vy = estimate or (0.0, 0.0)
            else:
                vx, vy = reported if reported and math.hypot(*reported) > 0 else (estimate or reported or (0.0, 0.0))
            length, width = target.get("shipLength"), target.get("shipWidth")
            length = float(length) if _number(length) and length > 0 else 0.0
            width = float(width) if _number(width) and width > 0 else 0.0
            size = 0.5 * math.hypot(length, width) if length > 0 else 0.0
            threat = target.get("threatingRadius")
            threat = float(threat) * self.threat_radius_scale if _number(threat) and threat > 0 else 0.0
            radius = max(size, threat) or self.default_radius
            # 艏向（正北起顺时针，度；负数或无效为未知）换成地图系 yaw，目标跟踪用它定静止目标的船头方向。
            heading = target.get("heading")
            known = _number(heading) and 0 <= heading <= 360
            result.append(dict(id=ident, x=float(x), y=float(y), vx=float(vx), vy=float(vy), radius=radius,
                               length=length, width=width, heading=heading_to_yaw(float(heading)) if known else 0.0,
                               heading_known=bool(known)))
        self.tracks = {key: track for key, track in self.tracks.items() if stamp - track.stamp <= self.max_gap}
        return result, skipped

    # 报文里的速度：absSpeed（乘 speed_scale 得米/秒）与 absCourse（正北起顺时针，度）都有效时才算数。
    def _reported(self, target):
        speed, course = target.get("absSpeed"), target.get("absCourse")
        if not (_number(speed) and _number(course)) or speed < 0:
            return None
        speed *= self.speed_scale
        course = math.radians(course)
        return speed * math.sin(course), speed * math.cos(course)

    # 同一批号与上一帧的位置差除以时间差，再做一阶平滑；第一帧或间隔过长时没有估计。
    def _estimate(self, ident, x, y, stamp):
        track = self.tracks.get(ident)
        estimate = None
        if track is not None and 0.05 <= stamp - track.stamp <= self.max_gap:
            dt = stamp - track.stamp
            raw = ((x - track.x) / dt, (y - track.y) / dt)
            if track.estimated:
                raw = (track.vx + self.smoothing * (raw[0] - track.vx), track.vy + self.smoothing * (raw[1] - track.vy))
            estimate = raw
        if track is None or stamp - track.stamp >= 0.05:
            vx, vy = estimate or (0.0, 0.0)
            self.tracks[ident] = _Track(x, y, stamp, vx, vy, estimate is not None)
        return estimate
