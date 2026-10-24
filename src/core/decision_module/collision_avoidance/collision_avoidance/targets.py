# 被跟踪目标的数值快照与匀速预测、最近会遇点（CPA/TCPA）计算，以及按时效和距离筛选目标。
"""Tracked-target snapshots, constant-velocity prediction and CPA/TCPA.

All positions are in the own vessel's map frame (metres) and velocities are
map-frame m/s. ``stamp`` is the measurement time in the same clock as the
vessel state, so a target is predicted to time ``t`` as
``position + velocity * (t - stamp)``.
"""
from dataclasses import dataclass
import math

import numpy as np


# 船舶类别（规则 18 用）：空串或 power 为一般机动船；下面几类是本船（机动船）应给它让路的船；
# anchored / aground 按静止物处理。其他值按一般机动船处理。
PRIVILEGED_CATEGORIES = frozenset({"not_under_command", "restricted", "constrained", "fishing", "sailing"})
STATIC_CATEGORIES = frozenset({"anchored", "aground"})


# 单个目标：编号、地图系位置与对地速度、外接圆半径（米）、测量时刻、来源和船舶类别；对象不可变，可跨进程传递。
@dataclass(frozen=True)
class Target:
    id: str
    x: float
    y: float
    vx: float
    vy: float
    radius: float
    stamp: float
    source: str = ""
    category: str = ""

    def __post_init__(self):
        values = (self.x, self.y, self.vx, self.vy, self.radius, self.stamp)
        if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in values) or self.radius < 0:
            raise ValueError("target state must be finite with a nonnegative radius")
        if not isinstance(self.id, str) or not self.id:
            raise ValueError("target id must be a nonempty string")

    @property
    def speed(self):
        return math.hypot(self.vx, self.vy)

    # 地图系航向（弧度，东为 0、逆时针为正）；静止目标返回 0。
    @property
    def course(self):
        return math.atan2(self.vy, self.vx) if self.speed > 1e-9 else 0.0

    # 匀速外推到时刻 time（与 stamp 同一时钟，秒）。
    def position_at(self, time):
        dt = time - self.stamp
        return self.x + self.vx * dt, self.y + self.vy * dt


# 相对运动下的最近会遇：返回 (tcpa 秒, dcpa 米)。相对静止时 tcpa 为 0、dcpa 为当前距离；tcpa 可为负（已驶过）。
def cpa(own_position, own_velocity, target_position, target_velocity):
    """Closest point of approach of two constant-velocity points."""
    rx, ry = target_position[0] - own_position[0], target_position[1] - own_position[1]
    vx, vy = target_velocity[0] - own_velocity[0], target_velocity[1] - own_velocity[1]
    speed2 = vx * vx + vy * vy
    if speed2 < 1e-12:
        return 0.0, math.hypot(rx, ry)
    tcpa = -(rx * vx + ry * vy) / speed2
    return tcpa, math.hypot(rx + vx * tcpa, ry + vy * tcpa)


# 丢弃过期（超过 timeout 秒）或明显来自未来的快照、超出 consider_range 的目标；同编号只留最新一条，再按距离取最近的若干个。
def select_targets(targets, own_position, now, *, timeout, consider_range, limit):
    """Fresh targets within range, nearest first, at most ``limit``."""
    latest = {}
    for target in targets:
        age = now - target.stamp
        if not -1.0 <= age <= timeout:
            continue
        previous = latest.get(target.id)
        if previous is None or target.stamp > previous.stamp:
            latest[target.id] = target
    ranked = []
    for target in latest.values():
        x, y = target.position_at(now)
        distance = math.hypot(x - own_position[0], y - own_position[1])
        if distance <= consider_range:
            ranked.append((distance, target.id, target))
    ranked.sort(key=lambda item: (item[0], item[1]))
    return tuple(item[2] for item in ranked[:limit])


# 预测一组目标在各时刻（绝对时间，秒）的位置，返回 (M, N) 的 x、y 两个数组。
def predict(targets, times):
    """Return ``(xs, ys)`` arrays of shape (len(targets), len(times))."""
    times = np.asarray(times, dtype=float)
    if not targets:
        return np.empty((0, len(times))), np.empty((0, len(times)))
    x = np.array([t.x for t in targets])[:, None]
    y = np.array([t.y for t in targets])[:, None]
    vx = np.array([t.vx for t in targets])[:, None]
    vy = np.array([t.vy for t in targets])[:, None]
    dt = times[None, :] - np.array([t.stamp for t in targets])[:, None]
    return x + vx * dt, y + vy * dt
