"""Ordered mandatory-point progress from actual odometry, independent of planning."""
from dataclasses import dataclass
import math


# 循环寻迹：points 为一遍的必经点；total 为总遍数，0 表示一直循环；appended 为已经排进航路进度的遍数；
# dropped 为重建航路进度时丢掉的已过点数（已过点总数 = dropped + RouteProgress.index）。
@dataclass
class RouteLoop:
    points: tuple
    total: int
    appended: int = 1
    dropped: int = 0

    @property
    def more(self):
        return self.total == 0 or self.appended < self.total

    # 对外的进度：(第几遍（从 1 起）, 这一遍里已过的点数)；finished 为最后一遍已走完。
    def position(self, index, finished):
        count = len(self.points)
        if finished:
            return self.appended, count
        return divmod(self.dropped + index, count)[0] + 1, (self.dropped + index) % count


class RouteProgress:
    def __init__(self, points, radius=1.5, max_speed=3., frame_id='otter/map', origin=None):
        self.points = tuple(tuple(float(value) for value in point) for point in points)
        # 第一段航线的起点：接受任务时的船位；没给时取第一次有效的里程计位置。
        self.origin = None if origin is None else (float(origin[0]), float(origin[1]))
        self.radius, self.max_speed = float(radius), float(max_speed)
        if not 1 <= len(self.points) <= 255:
            raise ValueError('A route requires 1..255 waypoints')
        if (not math.isfinite(self.radius) or self.radius <= 0.
                or not math.isfinite(self.max_speed) or self.max_speed <= 0.):
            raise ValueError('Radius and maximum speed must be finite and positive')
        if any(len(point) != 4 or not all(map(math.isfinite, point)) or point[3] <= 0.
               for point in self.points):
            raise ValueError('Waypoints require finite x/y/heading and positive speed')
        self.frame_id = frame_id
        self.index = 0
        self._previous = None

    @property
    def remaining(self):
        return self.points[self.index:]

    @property
    def terminal(self):
        return self.index == len(self.points) - 1

    @property
    def passed_count(self):
        return self.index

    # 当前航段的起点 (x, y)：上一个已经过的航点，第一段为 origin（还没有时为 None）。
    @property
    def leg_start(self):
        return self.points[self.index-1][:2] if self.index else self.origin

    def finish(self):
        if not self.terminal:
            raise ValueError('Previous mandatory waypoints have not all been passed')
        self.index = len(self.points)

    def _crossing(self, start, end, point, after):
        """Earliest segment fraction in a waypoint disk, after the previous hit."""
        dx, dy = end.x - start.x, end.y - start.y
        ox, oy = start.x - point[0], start.y - point[1]
        a = dx * dx + dy * dy
        if a <= 1e-12:
            return after if ox * ox + oy * oy <= self.radius ** 2 else None
        b = 2. * (ox * dx + oy * dy)
        c = ox * ox + oy * oy - self.radius ** 2
        discriminant = b * b - 4. * a * c
        if discriminant < 0.:
            return None
        root = math.sqrt(discriminant)
        entry, leave = (-b - root) / (2. * a), (-b + root) / (2. * a)
        hit = max(0., after, entry)
        return hit if hit <= min(1., leave) + 1e-12 else None

    def update(self, state):
        """Advance intermediate points only; final low-speed arrival needs finish()."""
        if not state.is_finite() or state.frame_id != self.frame_id:
            return False
        previous = self._previous
        if previous is not None and state.stamp <= previous.stamp:
            return False
        self._previous = state
        if self.origin is None:
            self.origin = (float(state.x), float(state.y))
        interpolate = False
        if previous is not None:
            dt = state.stamp - previous.stamp
            distance = math.hypot(state.x - previous.x, state.y - previous.y)
            # A reset/teleport supplies a new baseline but cannot confirm a point.
            if distance > self.max_speed * dt + 1.:
                return False
            interpolate = dt <= 1.
        before, fraction = self.index, 0.
        while self.index < len(self.points) - 1:
            point = self.points[self.index]
            if interpolate:
                hit = self._crossing(previous, state, point, fraction)
                if hit is None:
                    break
                fraction = hit
            elif math.hypot(state.x - point[0], state.y - point[1]) > self.radius:
                break
            self.index += 1
        return self.index != before
