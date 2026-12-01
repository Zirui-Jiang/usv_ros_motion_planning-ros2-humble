"""Continuous ordered-route rollout; mandatory anchors never use nearest pruning.

Each leg ends at an exact mandatory anchor. Only this prediction advances its
local node index; the decision node owns actual measured waypoint progress.
"""
import math
import time

import numpy as np

from common.math_helper import wrap_angle
from common.models import AlgorithmStatus
from .los_trajectory_planner import LosTrajectoryPlanner
from .trajectory import Trajectory, TrajectoryResult


# 刚走完的一步 start→end 上，从比例 after 起第一次落进以 point 为圆心、radius 为半径的圆的位置；没落进返回 None。
def _disk_entry(start, end, point, radius, after=0.):
    """Earliest fraction of the step ``start -> end`` inside the disk, not before ``after``.

    One integration step covers 0.1 s of travel, which exceeds the 0.6 m
    switching disk above 6 m/s. A check at step ends alone can jump over the
    disk; pure pursuit then turns back to orbit the node it has just passed.
    """
    delta, offset = end-start, start-point
    a = float(delta @ delta)
    c = float(offset @ offset)-radius*radius
    if a <= 1e-18:
        return after if c <= 0. else None
    b = 2.*float(offset @ delta)
    discriminant = b*b-4.*a*c
    if discriminant < 0.:
        return None
    root = math.sqrt(discriminant)
    hit = max(after, (-b-root)/(2.*a))
    return hit if hit <= min(1., (-b+root)/(2.*a))+1e-12 else None


# 航路预测的减速度上限，米/秒²（船模的 acceleration_min 更小时取船模的）；时间航渡估算终点停船耗时也用它。
ROUTE_BRAKE_LIMIT = .3


# 航路拐角的过点限速（米/秒）：转角 angle（弧度）不超过 0.1 时不限速（返回无穷大）；否则留出航点到达圆的一半
# 给预瞄和转弯。航路预测和时间航渡的时刻表共用这一条。
def corner_speed(angle, radius, yaw_rate_max, preview):
    """Conservative passing speed at a route corner; sharp corners are slow but nonzero."""
    if angle <= .1:
        return math.inf
    return .45*radius/(angle/yaw_rate_max + preview)


# 沿航段 start → end 回航线的视线追踪点：船位在航段上的投影往前 max(预瞄距离, 横距 / tan(最大切入角)) 处，不越过 end。
# 船偏离航段时朝它走，以不超过最大切入角的角度切回航段；离 end 不到这段距离时就是 end 本身（直奔航点）。
def line_carrot(start, end, position, lookahead, intercept):
    """Line-of-sight aim point on the segment ``start -> end``.

    The point lies ``max(lookahead, |cross track| / tan(intercept))`` beyond
    the projection of ``position``, clamped to the segment, so the approach to
    the line never exceeds ``intercept`` radians.
    """
    start, end = np.asarray(start, dtype=float)[:2], np.asarray(end, dtype=float)[:2]
    delta = end-start
    length = float(np.linalg.norm(delta))
    if length <= 1e-9:
        return end
    unit = delta/length
    offset = np.asarray(position, dtype=float)[:2]-start
    along = float(offset @ unit)
    cross = abs(float(unit[0]*offset[1]-unit[1]*offset[0]))
    ahead = along+max(lookahead, cross/math.tan(intercept))
    return end if ahead >= length else start+max(ahead, 0.)*unit


class RouteTrajectoryPlanner:
    def __init__(self, model, config=None, waypoint_radius=1.5, preview_time=2.6):
        self.model = model
        self.config = LosTrajectoryPlanner(model, config).config
        self.radius = float(waypoint_radius)
        self.preview = float(preview_time)
        # 回航线的最大切入角（弧度）；0 为不回航线。
        self.intercept = math.radians(float(self.config.get('route_intercept_angle_deg', 0.)))
        if not math.isfinite(self.radius) or self.radius <= 0:
            raise ValueError('waypoint radius must be finite and positive')
        if not math.isfinite(self.preview) or self.preview < 0:
            raise ValueError('preview time must be finite and nonnegative')
        if not 0. <= self.intercept < .5*math.pi:
            raise ValueError('route intercept angle must be within [0, 90) degrees')
        if model.acceleration_min >= 0:
            raise ValueError('continuous route requires a negative deceleration limit')

    def plan(self, legs, speeds, state, *, goal=None, deadline=math.inf, line_start=None):
        """Roll out a validated route prefix, stopping at its known endpoint.

        A prefix endpoint is a safety stop if later geometry is not yet known.
        ``goal`` is supplied only in the actual final-leg phase, independently
        of whether this finite prediction can see the end of the whole route.
        ``line_start`` (a point on the current leg's original line, not the
        vessel position) makes every segment line-of-sight guided: the rollout
        rejoins the line from the previous node to the next one instead of
        heading straight for the next node.
        """
        begun = time.perf_counter()
        def result(status, trajectory=None, message=''):
            return TrajectoryResult(status, trajectory or Trajectory(), message,
                                    time.perf_counter()-begun)
        if not state.is_finite() or not legs or len(legs) != len(speeds):
            return result(AlgorithmStatus.INVALID_INPUT, message='invalid ordered route or state')
        nodes, limits = [np.asarray(state.pose[:2], float)], []
        for leg, speed in zip(legs, speeds):
            values = np.asarray(leg, dtype=float)
            if (values.ndim != 2 or values.shape[1] != 3 or not len(values)
                    or not np.isfinite(values).all() or not math.isfinite(speed)
                    or not 0 < speed <= self.model.velocity_max):
                return result(AlgorithmStatus.INVALID_INPUT, message='invalid route leg or speed')
            for point in values[:, :2]:
                if np.linalg.norm(point-nodes[-1]) > 1e-9:
                    nodes.append(point)
                    limits.append(float(speed))
        cfg = self.config
        dt, horizon = cfg['trajectory_time_interval'], cfg['trajectory_time']
        xy, yaw = np.asarray(state.pose[:2], float), float(state.psi)
        speed = math.hypot(state.u, state.v)
        rows = [[0., 0., *xy, yaw, 0., speed, 0.]]
        # Use a smaller prediction switching disk, reserving space for the
        # real controller's preview, tracking lag and finite turning radius.
        switch = min(.3, .2*self.radius)
        stop_radius = min(.5, .5*cfg['goal_tolerance'])
        brake = min(-self.model.acceleration_min, ROUTE_BRAKE_LIMIT)
        accel = self.model.acceleration_max
        nodes = np.asarray(nodes)
        if len(nodes) == 1:
            nodes = np.vstack((nodes, nodes[-1]))
            limits = [float(speeds[-1])]
        # 回航线：各段的航线起点，第一段是原航段上的 line_start 而不是船位，之后各段是上一个节点。
        lines = None
        if line_start is not None and self.intercept > 0.:
            lines = nodes.copy()
            lines[0] = np.asarray(line_start, dtype=float)[:2]
        delta = np.diff(nodes, axis=0)
        lengths = np.linalg.norm(delta, axis=1)
        headings = np.arctan2(delta[:, 1], delta[:, 0])
        # A conservative corner speed reserves half the passing disk for
        # preview travel and turning. Sharp corners are slow but nonzero.
        caps = np.array(limits, dtype=float)
        for i in range(len(caps)-1):
            angle = abs(wrap_angle(headings[i+1]-headings[i]))
            caps[i] = min(caps[i], corner_speed(angle, self.radius, cfg['yaw_rate_max'], self.preview))
            caps[i] = min(caps[i], limits[i+1])
        caps[-1] = 0.
        index, elapsed, travelled = 0, 0., 0.
        # 上一步的起点；首步前与当前位置重合，退化为原来的点距离判断。
        last = xy.copy()
        acceleration_holds = []
        for n in range(1, int(math.ceil(horizon/dt))+1):
            if time.perf_counter() >= deadline:
                return result(AlgorithmStatus.TIMEOUT, message='route rollout exceeded planning budget')
            output_time = min(n*dt, horizon)
            previous_speed, rate = speed, 0.
            while elapsed < output_time-1e-12:
                step = min(.1, output_time-elapsed)
                # 按刚走过的整段判断是否经过切换圆，连续经过的几个节点须按先后落进各自的圆。
                fraction = 0.
                while index < len(limits)-1:
                    node = nodes[index+1]
                    hit = _disk_entry(last, xy, node, switch, fraction)
                    if hit is None:
                        # 没进切换圆，但已越过节点（过节点、垂直于来向航段的线）且这一步在航点到达圆内：
                        # 实际航点进度到这里已算经过，预测也接着去下一个节点，不再掉头绕回来。
                        if (float((xy-node) @ delta[index]) < 0.
                                or _disk_entry(last, xy, node, self.radius, fraction) is None):
                            break
                        hit = fraction
                    fraction = hit
                    if limits[index+1] > limits[index]:
                        # The controller previews velocity as well as heading.
                        # Delay a predicted increase so it cannot accelerate
                        # the real boat to the next leg's speed before passage.
                        acceleration_holds.append((elapsed+self.preview, limits[index]))
                    index += 1
                distance = float(np.linalg.norm(nodes[index+1]-xy))
                aim = nodes[index+1] if lines is None else line_carrot(
                    lines[index], nodes[index+1], xy, cfg['lookahead_distance'], self.intercept)
                desired_yaw = math.atan2(aim[1]-xy[1], aim[0]-xy[0])
                error = wrap_angle(desired_yaw-yaw)
                rate = float(np.clip(cfg['kp_yaw']*error, -cfg['yaw_rate_max'], cfg['yaw_rate_max']))
                desired_speed = limits[index]
                for until, ceiling in acceleration_holds:
                    if elapsed < until:
                        desired_speed = min(desired_speed, ceiling)
                ahead = distance
                for j in range(index, len(limits)):
                    allowance = max(0., ahead-(stop_radius if j == len(limits)-1 else self.radius))
                    # Previewed velocity makes deceleration occur earlier in
                    # the actual PID, while this envelope keeps rollout feasible.
                    desired_speed = min(desired_speed, math.sqrt(caps[j]**2+2*brake*allowance))
                    if j+1 < len(limits):
                        ahead += lengths[j+1]
                if abs(error) > .2:
                    desired_speed = min(desired_speed, max(.06, .3*self.radius*cfg['yaw_rate_max']/abs(error)))
                if index == len(limits)-1 and distance <= stop_radius:
                    desired_speed, rate = 0., 0.
                new_speed = float(np.clip(desired_speed, max(0., speed+self.model.acceleration_min*step), speed+accel*step))
                motion = .5*(speed+new_speed)*step
                last = xy.copy()
                xy += motion*np.array([math.cos(yaw+.5*rate*step), math.sin(yaw+.5*rate*step)])
                yaw = wrap_angle(yaw+rate*step)
                speed = new_speed
                travelled += motion
                elapsed += step
            rows.append([output_time, travelled, *xy, yaw,
                         rate/speed if speed > 1e-9 else 0., speed,
                         (speed-previous_speed)/(output_time-rows[-1][0])])
            if index == len(limits)-1 and np.linalg.norm(nodes[-1]-xy) <= stop_radius and speed <= 1e-9:
                break
        return result(AlgorithmStatus.SUCCESS, Trajectory(rows, state.stamp, state.frame_id, goal))
