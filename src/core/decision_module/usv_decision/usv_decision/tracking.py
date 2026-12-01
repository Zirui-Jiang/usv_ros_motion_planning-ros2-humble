# 目标跟踪：按目标的位置、航向算出阵位，再给出本船要走的航点和航速，与 ROS 无关。
"""Station keeping relative to a moving target (0221 目标跟踪).

The station is a point fixed in the target's own frame (relative tracking):
``forward`` metres ahead of it and ``left`` metres to its port side; or, for
absolute tracking (``north_up``), in a frame whose bow always points north:
``forward`` metres north and ``left`` metres west of the target, so the station
keeps a constant true bearing from the target and does not swing when the
target turns. While the target moves the station moves along a straight line
parallel to the target's course; the own vessel is steered onto that line
through a carrot point ahead and its speed is regulated around the target's
speed by the along-line error. A stationary target leaves a fixed station that
is approached like an ordinary goal.

Angles are ROS map yaw (radians, counter-clockwise from +x); positions are
map metres and times are in the clock of the target stamps.
"""
from dataclasses import dataclass
import math

from common.math_helper import wrap_angle


# 阶段：FOLLOW 跟着阵位走（目标在走时永不到点；目标静止时开到阵位停下）；HOLDING 目标静止、已到阵位，零推力等着。
PHASE_REASONS = {
    'FOLLOW': 'Following the target station',
    'HOLDING': 'On station beside a stationary target',
}


# 跟踪用的参数，取自决策参数 navigation.track_*；static_speed 与避碰判断静止目标的门限相同。
@dataclass(frozen=True)
class TrackSettings:
    # 航速调节的时间常数，秒：阵位在前方每远 1 米，航速比目标多 1/time_constant 米每秒。
    time_constant: float = 8.
    # 跟踪时的最低航速，米/秒（船在阵位前面时降到它，等阵位追上来）。
    min_speed: float = .5
    # 引导点在船（或拦截点）前方的距离：不小于 lead_min 米，也不小于 lead_time 秒的航程。
    lead_time: float = 6.
    lead_min: float = 15.
    # 目标静止时船离阵位不超过这么多米就算在位；漂出去再开回来。
    hold_radius: float = 5.
    # 目标船头方向的平滑时间常数，秒。
    direction_time: float = 3.
    # 目标航速低于它按静止处理，米/秒。
    static_speed: float = .3
    # 远端点减速用的减速度，米/秒²：远端点离引导点足够远，船不会因为要在它那里停下而提前减速。
    brake: float = .3


# 这一拍的跟踪结果：points 为要交给航路规划的航点 (x, y, yaw, speed)，目标在走时是两个（引导点、远端点），
# 静止时只有阵位一个；station 为阵位，error 为阵位沿目标航向在船前方的距离（米，负为船在阵位前面），
# cross 为船离阵位航线的横向距离（米，左正），distance 为船到阵位的距离，separation 为船到目标的距离。
@dataclass(frozen=True)
class TrackPlan:
    points: tuple
    speed: float
    moving: bool
    station: tuple
    direction: float
    target: tuple
    target_speed: float
    error: float
    cross: float
    distance: float
    separation: float


# 一次目标跟踪任务：target_id 为目标编号，forward、left 为阵位偏移（米）：相对跟踪在目标船体系里量（前、左），
# 绝对跟踪（north_up）在以正北为船头的坐标系里量（北、西）。duration 为跟踪时长（秒，0 不限时），speed_limit 为本船航速
# 上限（米/秒），accepted 为受理时刻。其余是随目标快照更新的估计。
@dataclass
class TrackTask:
    target_id: str
    forward: float
    left: float
    duration: float
    speed_limit: float
    accepted: float
    north_up: bool = False
    phase: str = 'FOLLOW'
    # 最近一份目标快照的位置、速度和时刻；direction 为平滑后的船头方向，None 表示还不知道。
    x: float = 0.
    y: float = 0.
    vx: float = 0.
    vy: float = 0.
    stamp: float = -math.inf
    direction: float | None = None
    moving: bool = False
    # 阵位到目标外接圆之间至少要留的距离不由本类判断；safe_distance 为船心到目标中心的最小允许距离，米。
    safe_distance: float = 0.
    # 进入在位等待（HOLDING）的时刻；不在等待时为 None。
    holding_since: float | None = None
    last: TrackPlan | None = None

    @property
    def reason(self):
        return PHASE_REASONS[self.phase]

    @property
    def distance(self):
        return math.hypot(self.forward, self.left)

    # 吸收一份目标快照（时刻不比上一份新的忽略）。heading 为目标报的艏向（没有时为 None）。
    # 船头方向：目标在走时取对地航向，静止时取报的艏向，都没有就保持上一次的；按 direction_time 做一阶平滑。
    # 走/停的判断带回差：航速到 static_speed 算在走，降到它的 0.7 倍以下才算停。
    def observe(self, x, y, vx, vy, stamp, heading, settings):
        if not all(map(math.isfinite, (x, y, vx, vy, stamp))) or stamp <= self.stamp:
            return False
        dt = stamp - self.stamp
        self.x, self.y, self.vx, self.vy, self.stamp = float(x), float(y), float(vx), float(vy), float(stamp)
        speed = math.hypot(vx, vy)
        self.moving = speed >= settings.static_speed * (.7 if self.moving else 1.)
        if self.moving:
            measured = math.atan2(vy, vx)
        elif heading is not None and math.isfinite(heading):
            measured = heading
        else:
            measured = None
        if measured is not None:
            if self.direction is None or not math.isfinite(dt):
                self.direction = measured
            else:
                gain = dt / (settings.direction_time + dt) if settings.direction_time > 0. else 1.
                self.direction = wrap_angle(self.direction + gain * wrap_angle(measured - self.direction))
        return True

    # 目标外推到时刻 now 的位置（静止时不外推，免得把测量噪声放大成漂移）。
    def target_at(self, now):
        if not self.moving:
            return self.x, self.y
        dt = max(0., now - self.stamp)
        return self.x + self.vx * dt, self.y + self.vy * dt

    # 船头方向还不知道（目标一直静止又没报艏向）时按正北算。
    @property
    def bow(self):
        return .5 * math.pi if self.direction is None else self.direction

    # 量阵位偏移的坐标系的船头方向（地图 yaw）：相对跟踪是目标船头方向，绝对跟踪固定为正北。
    @property
    def frame_heading(self):
        return .5 * math.pi if self.north_up else self.bow

    # 时刻 now 的阵位。
    def station_at(self, now):
        tx, ty = self.target_at(now)
        heading = self.frame_heading
        c, s = math.cos(heading), math.sin(heading)
        return tx + self.forward * c - self.left * s, ty + self.forward * s + self.left * c

    # 这一拍的航点和航速。ship 为本船位置 (x, y)。
    def plan(self, ship, now, settings):
        tx, ty = self.target_at(now)
        sx, sy = self.station_at(now)
        direction = self.bow
        c, s = math.cos(direction), math.sin(direction)
        dx, dy = ship[0] - sx, ship[1] - sy
        along, cross = dx * c + dy * s, -dx * s + dy * c
        distance = math.hypot(dx, dy)
        separation = math.hypot(ship[0] - tx, ship[1] - ty)
        target_speed = math.hypot(self.vx, self.vy) if self.moving else 0.
        limit = self.speed_limit
        common = dict(station=(sx, sy), direction=direction, target=(tx, ty), target_speed=target_speed,
                      error=-along, cross=cross, distance=distance, separation=separation)
        if not self.moving:
            # 静止目标：阵位是个定点，按普通终点开过去停下。离得近时放慢，免得冲过头。
            speed = max(settings.min_speed, min(limit, distance / settings.time_constant + settings.min_speed))
            self.last = TrackPlan(((sx, sy, direction, speed),), speed, False, **common)
            return self.last
        # 航速：目标航速加上按“阵位在前方多远”给的修正；船在阵位航线旁边时把横向距离也算进要追的路程。
        speed = target_speed + (-along + abs(cross)) / settings.time_constant
        speed = max(settings.min_speed, min(limit, speed))
        if separation < self.safe_distance:
            # 离目标太近：降到最低航速，让目标先走开。
            speed = settings.min_speed
        # 拦截点：按航速上限直奔阵位航线时，与阵位相遇处沿航线的坐标（相对此刻的阵位）；追不上时不用它。
        meet = _intercept(along, cross, target_speed, limit) * target_speed
        lead = max(settings.lead_min, settings.lead_time * max(speed, target_speed))
        carrot = max(along + lead, meet)
        far = carrot + lead + speed * speed / (2. * settings.brake) + 4. * settings.lead_min
        points = tuple((sx + offset * c, sy + offset * s, direction, speed) for offset in (carrot, far))
        self.last = TrackPlan(points, speed, True, **common)
        return self.last

    def summary(self):
        plan = self.last
        data = dict(target_id=self.target_id, phase=self.phase, offset_forward=self.forward, offset_left=self.left,
                    offset_frame='north' if self.north_up else 'target',
                    duration=self.duration, accepted=self.accepted, speed_limit=self.speed_limit,
                    moving=self.moving, target_stamp=self.stamp if math.isfinite(self.stamp) else None)
        if plan is not None:
            data.update(station=list(plan.station), target=list(plan.target), target_speed=plan.target_speed,
                        direction=plan.direction, speed=plan.speed, error=plan.error, cross=plan.cross,
                        distance=plan.distance, separation=plan.separation)
        return data


# 本船从阵位坐标系里的 (along, cross) 出发、以 own_speed 直线航行，追上以 target_speed 沿 +along 方向走的阵位所需的时间，秒。
# 本船不比阵位快时追不上，返回 0（调用方退回到“船前方的引导点”）。
def _intercept(along, cross, target_speed, own_speed):
    if own_speed <= target_speed + 1e-6:
        return 0.
    # |(-along + target_speed * t, -cross)| = own_speed * t
    a = own_speed * own_speed - target_speed * target_speed
    b = 2. * along * target_speed
    c = -(along * along + cross * cross)
    root = math.sqrt(max(0., b * b - 4. * a * c))
    return max(0., (-b + root) / (2. * a))


# 0221 的跟踪距离、方位（度，顺时针）换成偏移 (forward, left)，米。相对跟踪的方位以目标正前方为 0，得到目标船体系里的
# 前、左；绝对跟踪的方位以正北为 0（真方位），得到以正北为船头的坐标系里的北、西，换算公式相同。
def station_offset(distance, bearing_deg):
    bearing = math.radians(bearing_deg)
    return distance * math.cos(bearing), -distance * math.sin(bearing)
