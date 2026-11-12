"""Pure waypoint timetable for a timed transit; the decision node owns the clock."""
import math


# 时间航渡里航速的下限（米/秒）：船比时刻表提前时减到这个航速为止，不在航线上停船等。
MIN_SPEED = 0.5


# 时间航渡的时刻表：各必经点的应到时刻（决策时钟的绝对秒数，None 表示该点不限定）。每次规划按剩余航程和剩余时间
# 给后面各航段算航速，船慢了、绕了路，下一次规划自动提速补回来；赶不上时顶着最大航速走，不跳航点。
# 航时不只是“航程 ÷ 航速”：拐角前要减到过点限速、过点后再加速，终点要停船，这些多花的时间都算进去，
# 否则每个拐角晚十来秒（2026-11-11 WAM-V 仿真实测），而且晚在航段末尾，来不及补。
class RouteSchedule:
    def __init__(self, deadlines, max_speed, brake, fallback_speed, min_speed=MIN_SPEED,
                 acceleration=math.inf, preview=0., corner=None):
        """``deadlines`` holds one absolute arrival time or None per mandatory waypoint.

        ``brake`` and ``acceleration`` (m/s^2, positive) are the limits of the
        route rollout; ``preview`` is the controller lookahead time, which makes
        the vessel slow down that much earlier; ``corner`` maps a turning angle
        (rad) to the passing speed at a waypoint (None: corners are not slowed).
        ``fallback_speed`` applies when no later point carries a time.
        """
        self.deadlines = tuple(None if value is None else float(value) for value in deadlines)
        self.max_speed, self.brake = float(max_speed), float(brake)
        self.acceleration, self.preview = float(acceleration), float(preview)
        self.corner = corner
        self.min_speed = min(float(min_speed), self.max_speed)
        self.fallback = min(max(float(fallback_speed), self.min_speed), self.max_speed)
        known = [value for value in self.deadlines if value is not None]
        if not known or not all(map(math.isfinite, known)):
            raise ValueError('A timed route requires at least one finite arrival time')
        if any(later <= earlier for earlier, later in zip(known, known[1:])):
            raise ValueError('Arrival times must increase along the route')
        if not (math.isfinite(self.max_speed) and self.max_speed > 0.
                and math.isfinite(self.brake) and self.brake > 0.
                and self.acceleration > 0. and math.isfinite(self.preview) and self.preview >= 0.):
            raise ValueError('Speed, acceleration and preview limits must be finite and positive')

    # 以巡航航速 speed 走完几段的航时。每段为 (长度, 段末过点限速)，entry 是进第一段时的航速。每段：
    # 匀速航时 + 从进段航速加到 speed 多花的时间 + 段末减到过点限速多花的时间（航控按预瞄提前减速，再多 preview 秒左右）。
    def _duration(self, speed, legs, entry):
        total = 0.
        for length, cap in legs:
            total += length / speed
            if speed > entry:
                total += (speed - entry) ** 2 / (2. * self.acceleration * speed)
            if speed > cap:
                total += (speed - cap) ** 2 / (2. * self.brake * speed) + self.preview * (speed - cap) / speed
            entry = min(speed, cap)
        return total, entry

    # 在 available 秒内走完这几段要用的巡航航速：够用的最小航速；最低航速都嫌快就用最低航速，怎么都赶不上用最大航速。
    def _speed(self, legs, entry, available):
        if available <= 0.:
            return self.max_speed
        duration = lambda speed: self._duration(speed, legs, entry)[0]
        low, high = self.min_speed, self.max_speed
        if duration(low) <= available:
            return low
        # 航速再高，加减速多花的时间反而更多：先找航时最短的航速，再在它左边二分。
        left, right = low, high
        for _ in range(60):
            first, second = left + (right - left) / 3., right - (right - left) / 3.
            if duration(first) <= duration(second):
                right = second
            else:
                left = first
        fastest = .5 * (left + right)
        if duration(fastest) > available:
            return self.max_speed
        high = fastest
        for _ in range(60):
            middle = .5 * (low + high)
            if duration(middle) > available:
                low = middle
            else:
                high = middle
        return high

    # 必经点 number 的过点限速：最后一个点要停船（0）；转角由“上一点（或船位）→ 该点 → 下一点”的直线算。
    def _cap(self, previous, points, number):
        if number == len(points) - 1:
            return 0.
        if self.corner is None:
            return math.inf
        point, following = points[number], points[number + 1]
        inbound = math.atan2(point[1] - previous[1], point[0] - previous[0])
        outbound = math.atan2(following[1] - point[1], following[0] - point[0])
        angle = abs((outbound - inbound + math.pi) % (2. * math.pi) - math.pi)
        return self.corner(angle)

    # 船在 position、航速 speed、正前往第 index 个必经点时，后面各必经点入航段的航速，以及下一个限时点的预计滞后
    # （秒，正为晚到，后面没有限时点时为 None）。相邻限时点之间各段同速；航程按直线算，绕障多出来的路程靠重复计算补回。
    def speeds(self, now, position, points, index, speed=None):
        """Return (inbound speed per remaining waypoint, lag at the next timed one)."""
        speeds, lag = [], None
        clock, legs, cruise = float(now), [], self.fallback
        entry = self.max_speed if speed is None else max(0., float(speed))
        previous = position
        for number in range(index, len(points)):
            point, deadline = points[number], self.deadlines[number]
            legs.append((math.hypot(point[0] - previous[0], point[1] - previous[1]),
                         self._cap(previous, points, number)))
            previous = point
            if deadline is None:
                continue
            cruise = self._speed(legs, entry, deadline - clock)
            # 后面的限时点从预计到达这一点的时刻起算：这一段赶不上时，下一段接着追。
            spent, entry = self._duration(cruise, legs, entry)
            clock += spent
            if lag is None:
                lag = clock - deadline
            speeds.extend([cruise] * len(legs))
            legs = []
        speeds.extend([cruise] * len(legs))
        return speeds, lag
