# 报告 4.5 的局部规划（local_planner: dwa，默认）：VO 预筛 + 预测型动态窗口（Predictive DWA）。
# 候选是本船可达的“航速—转艏角速度”窗口里的整段机动：以可达转艏角速度转出到偏出角、沿与原航线平行的航向直航、目标驶过让清
# 后平滑转回原航线（最小偏置平行航线），另有沿原航线降速；偏出横距在网格上找到可行值后二分到刚好够。每个候选按目标多模式
# 预测推演，依次过：VO 预筛第一段 → 海事规则（rules.evaluate_rules）→ 机会约束（安全域被突破的概率）→ 经济代价最小（多走的
# 航程 + 耽误的时间 + 转艏量，米）→ 静态障碍与独立安全复核。会遇局面、责任与风险等级沿用 encounters / risk。机动选定后整段
# 执行、每拍按最新预测复核，仍满足放宽的约束就保持（规则 8(b)、GB/T 46851 7.3.1 f：避免航向航速一连串改动）。
"""Report-chain local planner: velocity-obstacle screening + predictive dynamic window.

Candidates are whole manoeuvres sampled in the reachable speed / yaw-rate
window: turn out at a reachable yaw rate to an offset course, run parallel to
the route at a lateral offset, and once the targets are predicted past and
clear turn back onto the route (minimum-offset parallel track); plus slowing
down along the route. Lateral offsets are searched on a grid and refined by
bisection to the smallest one that satisfies the constraints. Every candidate
is rolled out with the own vessel's kinematics and checked against the
multi-mode target prediction: velocity-obstacle screening of the first leg,
the COLREGs flags of ``rules.evaluate_rules``, a chance constraint on
breaching the safety domain, then the cheapest by an economy cost in metres
(extra distance + delay + heading change) that passes the static map and the
independent review. Constraints are relaxed in tiers only when nothing
passes, as in the other planners. A chosen manoeuvre is executed as a whole
and re-checked every cycle against the latest prediction; it is kept while
it still satisfies relaxed constraints (rule 8(b): no succession of small
alterations).
"""
from dataclasses import replace
import math
import time as _time

import numpy as np

from .encounters import (CROSSING_GIVE_WAY, GIVE_WAY, HEAD_ON, NONE, OVERTAKEN, OVERTAKING, PRIVILEGED_VESSEL,
                         STAND_ON, STATIC, update_encounters)
from .gb_risk import NEVER, latest_turn, level_of, range_at
from .geometry import Polyline, simplify
from .prediction import predict_modes
from .reachability import PlanarMotion
from .risk import SAFE, exceed_probability, update_risks
from .rules import STAND_ON_MANEUVER, STEERING, describe, evaluate_rules
from .tactical import (Decision, Execution, Maneuver, Memory, _clearances, _clearly_free, _hull_clearance,
                       _risk_levels)
from .targets import select_targets
from .velocity_obstacle import in_velocity_obstacle
from .vo_planner import _cpa_risky

OFFSET, RETURN = "offset", "dwa_return"
# 时间步长、点间距等尺度量是参数（config 的 dwa_step、dwa_point_spacing、dwa_return_offset 等），默认按 WAM-V 小场景。


def _wrap(a):
    return (a + np.pi) % (2.0 * np.pi) - np.pi


# 原航线本身：原始航线点去掉首点（船位）后的折线，船位到航线首点的一段是接回航线的连线。要在去掉首点之后再去共线点：
# 船正好在航线上时，先去共线点会把船位后面的那个点并掉，再去首点就丢了真正的第一段航线（例如转向点前的整段）。
# 返回 (原航线, 连线长度)。
def _route_of(points, path):
    if len(points) <= 2:
        return path, 0.0
    rest = simplify(points[1:])
    route = Polyline(rest)
    if route.length < 1e-3:
        return path, 0.0
    return route, float(math.hypot(*(points[1] - points[0])))


# 打算的航向：原航线上船位投影处往前 max(10, 5 × 航速) 米的方向（与 tactical._route_course 相同，但用去掉连线的原航线）。
def _course_along(route, position, speed, fallback):
    arc, _ = route.project(position)
    here = route.point_at(arc)
    ahead = route.point_at(min(route.length, arc + max(10.0, 5.0 * speed)))
    delta = ahead - here
    if np.linalg.norm(delta) < 1e-6:
        return route.heading_at(min(arc, route.length), fallback)
    return math.atan2(delta[1], delta[0])


# 船位在原航线弗勒内坐标里的 (弧长, 横距（左正）, 该处航线方向)。
def _frenet(route, position):
    s0, _ = route.project(position)
    s0 = min(s0, max(route.length - 1e-3, 0.0))
    h = route.heading_at(s0)
    q = route.point_at(s0)
    d0 = math.cos(h) * (position[1] - q[1]) - math.sin(h) * (position[0] - q[0])
    return s0, d0, h


# 从 start 以每步 turn（弧度）转到 goal，各步的中点艏向。
def _turn(start, goal, turn):
    total = goal - start
    count = int(math.ceil(abs(total) / turn - 1e-9))
    if count <= 0:
        return np.zeros(0)
    angles = start + math.copysign(1.0, total) * np.minimum(turn * np.arange(1, count + 1), abs(total))
    previous = np.empty(count)
    previous[0] = start
    previous[1:] = angles[:-1]
    return 0.5 * (previous + angles)


# 弗勒内坐标里的一段（每 step 米一个艏向）：以半径 radius 从 psi0 转到 peak → 直航 hold 米 → 转回与航线平行，艏向再按
# smooth × radius 的窗口滑动平均（曲率由阶跃变成渐变）。返回 (沿航线距离, 横距, 平滑后的最大偏角 弧度)。
# coarse 给出时（海里量级的场景），直航段只在两端各留够平滑窗口的细步，中间按约 coarse 米一步（艏向恒为 peak，形状不变，
# 点数大减）。
def _profile(d0, psi0, peak, hold, radius, smooth, step=1.0, coarse=None):
    turn = step / radius
    width = int(round(smooth * radius / step))
    entry = _turn(psi0, peak, turn)
    count = int(round(hold / step))
    extra = 0.0
    if coarse is not None and coarse > step and count > 2 * width + 4:
        extra, count = (count - (2 * width + 4)) * step, 2 * width + 4
    headings = np.concatenate((entry, np.full(count, peak), _turn(peak, 0.0, turn)))
    if width > 1 and len(headings):
        padded = np.concatenate((np.full(width, psi0), headings, np.zeros(width)))
        headings = np.convolve(padded, np.full(width, 1.0 / width), mode="valid")
    steps = np.full(len(headings), step)
    if extra > 0.0:
        # 平滑后直航段中部的艏向仍正好是 peak，在那里插入其余的直航距离。
        middle = len(entry) + width + 2 if width > 1 else len(entry) + count // 2
        pieces = int(math.ceil(extra / coarse))
        headings = np.concatenate((headings[:middle], np.full(pieces, headings[middle]), headings[middle:]))
        steps = np.concatenate((steps[:middle], np.full(pieces, extra / pieces), steps[middle:]))
    xs, ds = np.empty(len(headings) + 1), np.empty(len(headings) + 1)
    xs[0], ds[0] = 0.0, d0
    np.cumsum(steps * np.cos(headings), out=xs[1:])
    np.cumsum(steps * np.sin(headings), out=ds[1:])
    ds[1:] += d0
    return xs, ds, float(np.max(np.abs(headings))) if len(headings) else 0.0


# 从横距 d0、相对航线的艏向 psi0 到横距 D 并与航线平行的一段：峰值角取 theta（转到它、直航、转回）；转到 theta 再转回
# 已经超过所需横距时降低峰值角；横距已经够时只把艏向转回与航线平行。返回同 _profile。
def turn_segment(d0, psi0, D, theta, radius, smooth, step=1.0, coarse=None):
    delta = D - d0
    # 船正斜着航行、单是转回平行就会越过 D（D 在此刻横距与转回平行后的横距之间）时只转回平行，平行段放在实际到达的横距上
    # （_Shape 取末端横距）；原来硬拉回 D，折线横向跳变几十米，船照着走出 S 形急转折返。
    if abs(psi0) >= math.radians(2.0):
        xs, ds, peak = _profile(d0, psi0, 0.0, 0.0, radius, smooth, step)
        overshoot = ds[-1] - d0
        if abs(delta) < 0.5 or (delta * overshoot > 0 and abs(delta) <= abs(overshoot)):
            return xs, ds, peak
    elif abs(delta) < 0.5:
        return np.array([0.0]), np.array([d0]), 0.0
    sign = 1.0 if delta > 0 else -1.0
    xs, ds, peak = _profile(d0, psi0, sign * theta, 0.0, radius, smooth, step)
    if sign * (D - ds[-1]) >= 0:
        hold = sign * (D - ds[-1]) / math.sin(theta)
        for _ in range(2):
            xs, ds, peak = _profile(d0, psi0, sign * theta, hold, radius, smooth, step, coarse)
            hold = max(0.0, hold + sign * (D - ds[-1]) / math.sin(theta))
    else:
        # 末端横距随峰值角单调不减，但每多一步转艏就有约一步航程的台阶，试位法不比二分省（实测），用二分。
        low, high = 0.0, theta
        for _ in range(14):
            middle = 0.5 * (low + high)
            _, trial, _ = _profile(d0, psi0, sign * middle, 0.0, radius, smooth, step)
            if sign * (D - trial[-1]) >= 0:
                low = middle
            else:
                high = middle
        xs, ds, peak = _profile(d0, psi0, sign * low, 0.0, radius, smooth, step)
    # 平滑与离散留下的末端误差按比例消掉，末端正好在横距 D 上（与后面的平行段或航线无缝相接）。
    if abs(ds[-1] - d0) > 1e-9:
        ds = d0 + (ds - d0) * (D - d0) / (ds[-1] - d0)
    return xs, ds, peak


# 一个偏置机动的形状：偏出段（相对船位）与回归段（从横距 D 回到 0）在弗勒内坐标里的剖面，与航速无关，可以缓存。
# 回归段只与横距和转弯半径有关，可由调用方传入（同一拍内各偏出角共用）；spacing 为平行段的点间距（米）。
class _Shape:
    def __init__(self, frame, psi0, D, theta, back, radius, smooth, back_segment=None, spacing=2.0, coarse=None):
        s0, d0, _ = frame
        self.s0 = s0
        self.spacing = spacing
        self.ox, self.od, peak = turn_segment(d0, psi0, D, theta, radius, smooth, coarse=coarse)
        # 平行段用转弯段实际到达的横距（只转回平行时与 D 不同）。
        self.D = float(self.od[-1])
        if back_segment is None or abs(self.D - D) > 0.5:
            back_segment = turn_segment(self.D, 0.0, 0.0, back, radius, smooth, coarse=coarse)[:2]
        self.bx, self.bd = back_segment
        self.peak_deg = math.degrees(peak)
        self.s_out = s0 + self.ox[-1]

    # 弗勒内坐标里的机动本身（回到航线之后接原航线其余部分）：平行段到航线弧长 s_ret 为止（回到航线处不越过 s_limit）。
    # 放不下时返回 None，否则返回 (各点弧长, 各点横距, 开始回归处的航线弧长, 回到航线处的航线弧长, 开始回归处的点序号)。
    def frenet(self, s_ret, s_limit, route_length):
        back_length = self.bx[-1]
        s_back = min(max(s_ret, self.s_out), route_length, s_limit - back_length)
        if s_back < self.s_out - 1e-6:
            return None
        parts_s, parts_d = [self.s0 + self.ox], [self.od]
        if s_back > self.s_out + self.spacing:
            middle = np.arange(self.s_out + self.spacing, s_back, self.spacing)
            parts_s.append(middle)
            parts_d.append(np.full(middle.shape, float(self.D)))
        index = sum(len(part) for part in parts_s)
        parts_s.append(s_back + self.bx)
        parts_d.append(self.bd)
        s_all, d_all = np.concatenate(parts_s), np.concatenate(parts_d)
        inside = s_all <= route_length + 1e-6
        return s_all[inside], d_all[inside], s_back, min(s_back + back_length, route_length), index

    # 地图坐标的执行折线：返回 (折线, 开始回归处的航线弧长, 回到航线处的航线弧长, 开始回归处的点, 回到航线处的点)，
    # 放不下时为 None。
    def polyline(self, route, frame, position, s_ret, s_limit):
        built = self.frenet(s_ret, s_limit, route.length)
        if built is None:
            return None
        s_all, d_all, s_back, end, _ = built
        points = _offset_points(route, s_all, d_all)
        points[0] = position
        tail = route.points[route.cumulative > end + 1e-6] if end < route.length - 1e-6 else np.empty((0, 2))
        back_point = _offset_points(route, np.array([s_back]), np.array([float(self.D)]))[0]
        end_point = route.point_at(end)
        return np.vstack((points, tail)), s_back, end, tuple(back_point), tuple(end_point)


# 弗勒内坐标 (弧长, 横距) 转地图坐标：横距沿该处航线方向的左法线。
def _offset_points(route, s, d):
    base = route.point_at(s)
    ahead = route.point_at(np.minimum(s + 1.0, route.length))
    behind = route.point_at(np.maximum(s - 1.0, 0.0))
    direction = ahead - behind
    direction /= np.maximum(np.linalg.norm(direction, axis=1, keepdims=True), 1e-9)
    normal = np.column_stack((-direction[:, 1], direction[:, 0]))
    return base + d[:, None] * normal


# 多条折线一起做运动学推演：纯追踪前视点、转艏角速度受限、航速按一阶惯性趋向命令（减速不超过减速度上限），接近折线终点
# 按减速度刹停。factor 只在折线弧长 s_ret 之前生效。返回 (K, n+1, 4)：x, y, 艏向, 航速。
# motion 为三自由度运动（reachability.PlanarMotion，第二层可达性校核），缺省为运动学模型。
def _follow(polylines, s_rets, factors, position, heading, start_speed, speed, cfg, rate_limit, gain, horizon,
            motion=None):
    count = len(polylines)
    step, spacing = cfg.dwa_step, cfg.dwa_point_spacing
    # 离散推演里每步的转艏量是 增益 × 步长 × 误差，增益大于 1/步长 时一步就转过头、来回振荡（累计转艏虚高，代价跟着虚高）。
    gain = min(gain, 1.0 / step)
    size = int(math.ceil((speed * horizon * 1.2 + 150.0) / spacing)) + 2
    grid = np.arange(size) * spacing
    paths, lengths = np.empty((count, size, 2)), np.empty(count)
    for k, points in enumerate(polylines):
        line = Polyline(points)
        paths[k] = line.point_at(np.minimum(grid, line.length))
        lengths[k] = line.length
    s_ret, factor = np.asarray(s_rets, dtype=float), np.asarray(factors, dtype=float)
    steps = int(round(horizon / step))
    rows = np.arange(count)[:, None]
    x = np.full(count, float(position[0]))
    y = np.full(count, float(position[1]))
    psi = np.full(count, float(heading))
    u = np.full(count, float(start_speed))
    sigma = np.zeros(count)
    out = np.empty((count, steps + 1, 4))
    out[:, 0, 0], out[:, 0, 1], out[:, 0, 2], out[:, 0, 3] = x, y, psi, u
    # 最近点只在上一拍最近点附近找：每拍最多前进一步航程再加切弯的余量。
    window = np.arange(-3, int(math.ceil(max(start_speed, speed) * step / spacing)) + 14)
    alpha = 1.0 - math.exp(-step / cfg.dwa_speed_time_constant)
    cruise = speed * factor
    rate_limit = np.asarray(rate_limit, dtype=float)
    top = (size - 1) * spacing
    reach = 2.5 * max(1.0, step)          # 前视距离（× 航速，秒）：步长大于 1 秒时随之加长，否则一步就越过前视点
    for n in range(1, steps + 1):
        index = np.minimum(np.maximum((sigma * (1.0 / spacing) + 0.5).astype(int)[:, None] + window, 0), size - 1)
        px, py = paths[rows, index, 0], paths[rows, index, 1]
        nearest = index[rows[:, 0], np.argmin((px - x[:, None]) ** 2 + (py - y[:, None]) ** 2, axis=1)]
        sigma = np.minimum(nearest * spacing, lengths)
        ahead = np.minimum(np.minimum(sigma + np.maximum(5.0, reach * u), lengths), top)
        f = ahead * (1.0 / spacing)
        j = np.minimum(f.astype(int), size - 2)
        t = f - j
        tx = paths[rows[:, 0], j, 0] * (1 - t) + paths[rows[:, 0], j + 1, 0] * t
        ty = paths[rows[:, 0], j, 1] * (1 - t) + paths[rows[:, 0], j + 1, 1] * t
        error = _wrap(np.arctan2(ty - y, tx - x) - psi)
        rate = np.minimum(np.maximum(gain * error, -rate_limit), rate_limit)
        command = np.minimum(np.where(sigma < s_ret, cruise, speed),
                             np.sqrt(2.0 * cfg.deceleration * np.maximum(lengths - sigma - 1.0, 0.0)))
        if motion is None:
            u = u + np.maximum((command - u) * alpha, -cfg.deceleration * step)
            middle = psi + 0.5 * rate * step
            x = x + u * np.cos(middle) * step
            y = y + u * np.sin(middle) * step
            psi = _wrap(psi + rate * step)
        else:
            x, y, psi, u = motion.step(x, y, psi, rate, command, step)
        out[:, n, 0], out[:, n, 1], out[:, n, 2], out[:, n, 3] = x, y, psi, u
    return out


# 一批偏置候选的快速推演（路径—航速分解）：本船沿各自的执行折线行驶，航速按一阶惯性趋向命令（降速段内乘航速系数，接近
# 折线终点按减速度刹停，与 _follow 相同），各时刻的位置、艏向与沿航线进度按已航行的弧长在折线上插值。候选曲线本身按
# 可达的转艏角速度生成，所以不再逐秒模拟纯追踪；入选的候选另用三自由度模型沿同一折线校核。curves 为 _Shape.frenet 的
# 结果，everywhere 为真时全程按航速系数（求驶过让清处用）。返回 (推演 (K, n+1, 3)：x, y, 艏向；沿航线进度 (K, n+1)；
# 各候选降速段终点在折线上的弧长 (K,))。
def _glide(curves, factors, everywhere, route, position, heading, start_speed, speed, cfg, horizon):
    count = len(curves)
    reach = max(start_speed, speed) * horizon + 20.0       # 时域内最多航行的弧长（折线更远处用不到）
    s_parts, d_parts = [], []
    sizes, backs = np.empty(count, dtype=int), np.empty(count, dtype=int)
    capped = np.zeros(count, dtype=bool)
    for k, (s_all, d_all, _, end, back_index) in enumerate(curves):
        tail = route.cumulative[route.cumulative > end + 1e-6]
        if len(tail):
            s_all = np.concatenate((s_all, tail))
            d_all = np.concatenate((d_all, np.zeros(len(tail))))
        cut = int(np.searchsorted(s_all, s_all[0] + reach, side="right")) + 1
        if cut < len(s_all):
            s_all, d_all, capped[k] = s_all[:cut], d_all[:cut], True
        if len(s_all) < 2:
            s_all, d_all = np.repeat(s_all, 2), np.repeat(d_all, 2)
        s_parts.append(s_all)
        d_parts.append(d_all)
        sizes[k], backs[k] = len(s_all), back_index
    first = np.concatenate(([0], np.cumsum(sizes)[:-1]))
    last = first + sizes - 1
    s = np.concatenate(s_parts)
    xy = _offset_points(route, s, np.concatenate(d_parts))
    xy[first] = position
    delta = np.diff(xy, axis=0)
    step = np.hypot(delta[:, 0], delta[:, 1])
    step[last[:-1]] = 0.0                                   # 相邻候选之间不相连
    segment_heading = np.arctan2(delta[:, 1], delta[:, 0])
    # 零长度的段（重合点）取前一段的方向。
    valid = step > 1e-9
    valid[0] = True
    segment_heading = segment_heading[np.maximum.accumulate(np.where(valid, np.arange(len(step)), 0))]
    arc = np.concatenate(([0.0], np.cumsum(step)))
    arc -= np.repeat(arc[first], sizes)
    total = arc[last]
    lengths = np.where(capped, np.inf, total)
    if everywhere:
        l_back = np.full(count, np.inf)
    else:
        inside = backs < sizes
        l_back = np.where(inside, arc[first + np.minimum(backs, sizes - 1)], np.inf)
    dt = cfg.dwa_step
    steps = int(round(horizon / dt))
    travelled = np.empty((count, steps + 1))
    travelled[:, 0] = 0.0
    u = np.full(count, float(start_speed))
    L = np.zeros(count)
    alpha = 1.0 - math.exp(-dt / cfg.dwa_speed_time_constant)
    cruise = speed * np.asarray(factors, dtype=float)
    braking = 2.0 * cfg.deceleration
    floor = -cfg.deceleration * dt
    for n in range(1, steps + 1):
        command = np.minimum(np.where(L < l_back, cruise, speed),
                             np.sqrt(braking * np.maximum(lengths - L - 1.0, 0.0)))
        u = u + np.maximum((command - u) * alpha, floor)
        L = np.minimum(L + u * dt, total)
        travelled[:, n] = L
    # 各候选的弧长加上互不重叠的偏移量后拼成一条递增序列，一次查出每个时刻所在的段。
    span = float(total.max()) + 1.0
    offset = np.arange(count) * span
    key = arc + np.repeat(offset, sizes)
    j = np.searchsorted(key, (travelled + offset[:, None]).ravel(), side="right").reshape(travelled.shape) - 1
    j = np.minimum(np.maximum(j, first[:, None]), (last - 1)[:, None])
    length = step[j]
    f = np.where(length > 1e-9, (travelled - arc[j]) / np.maximum(length, 1e-9), 0.0)
    f = np.minimum(np.maximum(f, 0.0), 1.0)
    tracks = np.empty((count, steps + 1, 3))
    tracks[..., 0] = xy[j, 0] + f * delta[j, 0]
    tracks[..., 1] = xy[j, 1] + f * delta[j, 1]
    tracks[..., 2] = segment_heading[j]
    tracks[:, 0, 2] = heading
    progress = s[j] + f * (s[j + 1] - s[j])
    return tracks, progress, l_back


# 推演各时刻沿原航线的弧长 (K, N)。
def _progress(tracks, route):
    arcs, _ = route.project(tracks[:, :, :2].reshape(-1, 2))
    return arcs.reshape(tracks.shape[:2])


# 推演中本船到达航线终点（3 米以内）之后的各步为 False：任务到点即结束，之后目标经过终点不是避碰问题（与 tactical 相同）。
def _active_mask(progress, route):
    arrived = progress >= route.length - 3.0
    arrived[:, 0] = False
    return ~np.maximum.accumulate(arrived, axis=1)


# 推演轨迹与目标预测的逐时刻距离、视线方向标准差与船首方向的放大量，供不同界限反复求安全域被突破的概率。
class _Breach:
    def __init__(self, xs, ys, prediction, cfg, active=None):
        dx = prediction.x[None] - xs[:, None, None, :]                           # (K, M, Q, N)：目标 − 本船
        dy = prediction.y[None] - ys[:, None, None, :]
        distance = np.hypot(dx, dy)
        if active is not None:
            distance = np.where(active[:, None, None, :], distance, np.inf)
        variance = (prediction.sxx[None] * dx * dx + 2.0 * prediction.sxy[None] * dx * dy
                    + prediction.syy[None] * dy * dy)
        with np.errstate(invalid="ignore"):
            self.sigma = np.sqrt(np.maximum(variance, 0.0)) / np.maximum(distance, 1e-9)
            cosine = -(dx * np.cos(prediction.course[None]) + dy * np.sin(prediction.course[None])) \
                / np.maximum(distance, 1e-9)
        # 本船在目标船首方向时界限放大，随偏离船首方向的余弦递减，正横及以后不放大（与 tactical 的动态安全域相同）。
        self.bow = ((cfg.bow_domain_factor - 1.0) * cfg.safety_distance * np.maximum(cosine, 0.0)
                    * prediction.moving[None, :, None, None])
        self.distance = distance
        self.weight = prediction.weight

    # limits (M,) 为各目标的中心距离界限，bow (M,) 为是否按船首方向放大；返回 (K, M) 推演各步（不含此刻）的最大突破概率。
    def probability(self, limits, bow):
        limit = np.asarray(limits, dtype=float)[None, :, None, None] + self.bow * np.asarray(bow)[None, :, None, None]
        p = exceed_probability(self.distance, self.sigma, limit)
        total = (self.weight[None, :, :, None] * p).sum(axis=2)
        return total[..., 1:].max(axis=2) if total.shape[2] > 1 else total[..., 0]


# 驶过让清的时刻（每个候选）：此后对每条需避让的目标都在拉开，且匀速模式的距离超过界限（含船首扩张）的 1.2 倍。
def _pass_index(distance, limit):
    if not distance.shape[1]:
        return np.zeros(distance.shape[0], dtype=int)
    with np.errstate(invalid="ignore"):
        opening = np.concatenate((np.diff(distance, axis=2) > 0, np.ones(distance.shape[:2] + (1,), bool)), axis=2)
    bad = ~((opening & (distance > 1.2 * limit)) | np.isinf(distance))
    last = np.where(bad.any(axis=2), distance.shape[2] - 1 - np.argmax(bad[..., ::-1], axis=2), -1)
    return np.minimum(last.max(axis=1) + 1, distance.shape[2] - 1)


# 经济代价（米）：多走的航程 + 耽误的时间按原航速折成的航程 + weight_turn × 累计转艏（到终点之后的转艏不计）。耽误的时间
# 按“达到原航线推演最终进度的时刻”比较：都在评价时域内到达时只比到达时刻。
def _economy(tracks, progress, route, s0, nominal_progress, speed, cfg):
    steps = np.diff(tracks[..., :2], axis=1)
    length = np.hypot(steps[..., 0], steps[..., 1]).sum(axis=1)
    moving = progress[:, 1:] < route.length - 3.0
    turn = (np.abs(_wrap(np.diff(tracks[..., 2], axis=1))) * moving).sum(axis=1)
    extra = np.maximum(0.0, length - (progress[:, -1] - s0))
    final = nominal_progress[-1] - 1.0
    t_nominal = int(np.argmax(nominal_progress >= final))
    reached = progress >= final
    t_reach = np.where(reached.any(axis=1), np.argmax(reached, axis=1), -1)
    last = progress.shape[1] - 1
    lost = np.where(t_reach >= 0, speed * cfg.dwa_step * np.maximum(0, t_reach - t_nominal),
                    speed * cfg.dwa_step * (last - t_nominal) + np.maximum(0.0, final - progress[:, -1]))
    total = extra + cfg.dwa_weight_time * lost + cfg.dwa_weight_turn * turn
    if cfg.dwa_hold_candidates:
        # 时域结束时还没回到航线：按回归角回去多走的航程、耽误的时间和转艏另算，否则保持得越久越显得便宜。
        back = math.radians(cfg.dwa_return_angle_deg)
        _, off = route.project(tracks[:, -1, :2])
        away = off > cfg.dwa_return_offset
        total = total + away * ((1.0 + cfg.dwa_weight_time) * off * math.tan(0.5 * back) + cfg.dwa_weight_turn * 2.0 * back)
    return total


# 急转折返：把本船近期艏向接上各候选推演的航向（相邻两步位置的方向，折线上的横向跳变也看得出来），切成一段段同向的转弯
# （转艏超过 0.3°/s 算在转），相邻两段方向相反、都不小于 turn_deg 度、中间直航不到 gap 秒、后一段到此刻之后还没转完的，
# 算这个候选造成一次折返。已经完全过去的折返不算。history 为 (相对此刻的时刻, 艏向) 数组对。返回 (K,) 布尔。
def _hooks(history, heading, tracks, relative, turn_deg, gap):
    past_t, past_h = history
    dx, dy = np.diff(tracks[..., 0], axis=1), np.diff(tracks[..., 1], axis=1)
    moving = np.hypot(dx, dy) > 1e-6
    course = np.arctan2(dy, dx)
    times = np.concatenate((past_t, [0.0], 0.5 * (relative[:-1] + relative[1:])))
    spans = np.maximum(np.diff(times), 1e-6)
    merge = max(3.0, 1.5 * float(relative[1] - relative[0]))
    result = np.zeros(len(tracks), dtype=bool)
    for k in range(len(tracks)):
        # 不动的步（到终点停下）沿用前一步的方向。
        index = np.maximum.accumulate(np.where(moving[k], np.arange(moving.shape[1]), -1))
        line = np.where(index >= 0, course[k, np.maximum(index, 0)], heading)
        change = _wrap(np.diff(np.concatenate((past_h, [heading], line))))
        rate = np.degrees(change) / spans
        turns = []
        for i in np.flatnonzero(np.abs(rate) >= 0.3):
            sign = rate[i] > 0.0
            if turns and turns[-1][0] == sign and times[i] - turns[-1][2] <= merge:
                turns[-1][2] = times[i + 1]
                turns[-1][3] += abs(math.degrees(change[i]))
            else:
                turns.append([sign, times[i], times[i + 1], abs(math.degrees(change[i]))])
        big = [turn for turn in turns if turn[3] >= turn_deg]
        result[k] = any(a[0] != b[0] and b[1] - a[2] < gap and b[2] > 0.0 for a, b in zip(big, big[1:]))
    return result


# 速度障碍边界对应的偏出角：本船以 speed 沿这个航向直航时，相对运动恰好与以 limits 为半径的圆相切（“刚好避开”）。
# 只要 sign 这一舷（左正）的，返回相对航线方向的角度（度）列表；已在圆内的目标没有边界。
def _tangent_angles(position, speed, route_heading, sign, targets_xy, targets_v, limits):
    angles = []
    if speed <= 0.0:
        return angles
    for (tx, ty), (vx, vy), limit in zip(targets_xy, targets_v, limits):
        rx, ry = tx - position[0], ty - position[1]
        distance = math.hypot(rx, ry)
        if distance <= limit:
            continue
        bearing, beta = math.atan2(ry, rx), math.asin(limit / distance)
        for edge in (bearing + beta, bearing - beta):
            ux, uy = math.cos(edge), math.sin(edge)
            ratio = (vx * uy - vy * ux) / speed
            if abs(ratio) > 1.0:
                continue
            for course in (edge - math.asin(ratio), edge - math.pi + math.asin(ratio)):
                # 相对速度要沿切线指向目标一侧，否则是离开时的那条边界（为零是和目标同向同速，没有相对运动，也不是边界）。
                if (speed * math.cos(course) - vx) * ux + (speed * math.sin(course) - vy) * uy <= 1e-6:
                    continue
                off = float(_wrap(course - route_heading))
                if off * sign > 0.0:
                    angles.append(abs(math.degrees(off)))
    return angles


# 留不够要求距离时（第 3、4 层）候选的先后：这时比的是安全，不是省不省。先看合不合规（这两层都不碰撞，不必为避碰背离方向性规则），
# 再看离要求距离还差多少（所有目标中最差的，按 grain 米分档），同档才比代价。继续当前机动只要没有明显更好的（差不到一档）就排最前，
# 免得每过保持时间就换一次机动。required (M,) 为各目标要求的中心距离。
def _rank_relaxed(rows, required, grain):
    def margin(row):
        return float(np.min(row["minimum"] - required))

    clean = [margin(row) for row in rows if not row["flags"] & STEERING]
    best = max(clean) if clean else -math.inf

    def key(row):
        steering = bool(row["flags"] & STEERING)
        if row.get("base") == 1 and not steering and margin(row) >= best - grain:
            return (0, 0, 0.0, row["cost"])
        return (1, int(steering), -math.floor(margin(row) / grain), row["cost"])
    return sorted(rows, key=key)


# 本船实际运动的方向（地图系弧度）：船体系速度 (u, v, r) 的方向，即艏向 + 漂角（对地航向）；没有速度或航速低于
# min_speed 时用艏向。
def _motion_course(heading, body_velocity, min_speed):
    if body_velocity is not None and math.hypot(body_velocity[0], body_velocity[1]) >= min_speed:
        return heading + math.atan2(body_velocity[1], body_velocity[0])
    return heading


# 一拍避碰决定（local_planner: dwa），参数与返回值同 tactical.decide。
def decide_dwa(position, heading, start_speed, now, nominal_path, speed, targets, memory, config, *, own_radius,
               kinematics, static_ok=None, rejoin_limit=math.inf, gate=None, dynamics=None, body_velocity=None,
               terminal=False):
    """Return a :class:`Decision` for this planning cycle."""
    begun = _time.perf_counter()
    cfg = replace(config.scaled(speed), rollout_step=config.dwa_step)
    step, return_offset = cfg.dwa_step, cfg.dwa_return_offset
    position = (float(position[0]), float(position[1]))
    memory = memory or Memory()
    # 近期艏向记录（急转折返用）：保留 dwa_hook_gap + 120 秒内的。
    past_headings = tuple(item for item in memory.headings if item[0] < now and now - item[0] <= cfg.dwa_hook_gap + 120.0)
    next_headings = past_headings + ((now, float(heading)),) if cfg.dwa_hook_gap > 0.0 else ()
    raw = np.asarray(nominal_path, dtype=float)[:, :2]
    path = Polyline(simplify(raw))
    route, connector = _route_of(raw, path)
    plan = memory.maneuver if memory.maneuver is not None and memory.maneuver.mode in (OFFSET, RETURN) else None
    if plan is not None and not plan.path:
        plan = None
    if plan is not None:
        line = Polyline(plan.path)
        if line.length - line.project(position)[0] < cfg.dwa_done_distance:
            plan = None
    selected = select_targets(tuple(targets) + tuple(memory.tracks), position, now, timeout=cfg.target_timeout,
                              consider_range=cfg.consider_range, limit=cfg.max_targets)
    tracks = selected
    diagnostics = dict(targets=len(selected), decision="clear", active=False, planner=config.local_planner,
                       safety_distance=round(cfg.safety_distance, 2))
    gates, checks = {}, dict(static=0, review=0, reachability=0)
    static_cache, reach_cache = {}, {}
    rebased = {"on": False}         # 本拍舷别锁定因局面变化作废（dwa_side_by_situation）
    # 判会遇局面用的本船方向（encounter_reference）：course 为实际运动方向；route 在会遇进入处按航线方向再定。
    reference_heading = heading
    if cfg.encounter_reference == "course":
        reference_heading = _motion_course(heading, body_velocity, cfg.static_speed)
    route_limit = route.length if not math.isfinite(rejoin_limit) else min(
        route.length, max(0.0, rejoin_limit - connector))
    frame = _frenet(route, position)
    s0, d0, route_heading = frame
    psi0 = max(-math.radians(80.0), min(math.radians(80.0), float(_wrap(heading - route_heading))))
    back = math.radians(cfg.dwa_return_angle_deg)
    gentle = min(kinematics.yaw_rate_max, cfg.dwa_turn_rate)
    shapes, backs = {}, {}
    # 折线点间距大于默认 2 米（海里量级的参数）时，曲线的长直航段按点间距取样（默认参数下行为不变）。
    coarse = cfg.dwa_point_spacing if cfg.dwa_point_spacing > 2.0 else None

    def safe_radius(target):
        return cfg.safe_radius(own_radius, target.radius)

    # 偏置机动的形状（按转艏角速度 rate 定转弯半径），同一拍内缓存；回归段按（横距, 转艏角速度）共用。
    def shape(D, theta, rate):
        key = (round(D, 3), round(theta, 6), round(rate, 6))
        if key not in shapes:
            radius = max(speed, 1.0) / rate
            back_key = (key[0], key[2])
            if back_key not in backs:
                backs[back_key] = turn_segment(D, 0.0, 0.0, back, radius, cfg.dwa_smooth, coarse=coarse)[:2]
            shapes[key] = _Shape(frame, psi0, D, theta, back, radius, cfg.dwa_smooth, backs[back_key],
                                 cfg.dwa_point_spacing, coarse)
        return shapes[key]

    # 推演；rates 为每条折线推演用的转艏角速度上限（缺省为平缓的 dwa_turn_rate）。
    def rollout(polylines, s_rets, factors, rates=None):
        limit = np.full(len(polylines), gentle) if rates is None else np.asarray(rates, dtype=float)
        return _follow(polylines, s_rets, factors, position, heading, start_speed, speed, cfg, limit,
                       kinematics.kp_yaw, cfg.dwa_eval_horizon)

    # 偏置候选的快速推演（见 _glide）。
    def glide(curves, factors, everywhere):
        return _glide(curves, factors, everywhere, route, position, heading, start_speed, speed, cfg,
                      cfg.dwa_eval_horizon)

    # 入选复核的偏置候选才生成地图坐标的执行折线。
    def materialize(row):
        if "points" not in row:
            points, _, _, back_point, end_point = row["shape"].polyline(route, frame, position, row["s_pass"],
                                                                        route_limit)
            row.update(points=points, back_point=back_point, end_point=end_point, s_ret=row["l_back"])
        return row

    # 机动推演用的转艏角速度（急转机动记在 yaw_rate_deg 里）。
    def plan_rate(maneuver):
        return gentle if maneuver.yaw_rate_deg is None else math.radians(maneuver.yaw_rate_deg)

    # 正在执行的机动从船位起的剩余折线与降速段在其上的终点弧长。
    def remaining(maneuver):
        line = Polyline(maneuver.path)
        s, _ = line.project(position)
        rest = np.vstack(([position], line.suffix(s)[1:]))
        s_back = line.project(maneuver.waypoint)[0]
        return rest, (Polyline(rest).project(maneuver.waypoint)[0] if s < s_back - 1e-6 else 0.0)

    # 第二层可达性校核（报告 4.5“双层船舶运动可达性校核”）：用水平面三自由度模型（推力饱和）沿同一折线再推演一次，
    # 匀速模式的预测下进入碰撞净距的判为不可达。原航线不做（它就是不机动时的运动）。
    def reachable(key, polyline, s_ret, factor):
        if dynamics is None or not cfg.reachability_enabled or polyline is None or not selected:
            return True
        if key not in reach_cache:
            if checks["reachability"] >= cfg.reachability_candidates:
                return False
            checks["reachability"] += 1
            motion = PlanarMotion(dynamics, 1, body_velocity or (start_speed, 0.0, 0.0), cfg.acceleration,
                                  cfg.deceleration)
            track = _follow([np.asarray(polyline)], [s_ret], [factor], position, heading, start_speed, speed, cfg,
                            np.array([kinematics.yaw_rate_max]), kinematics.kp_yaw, cfg.dwa_eval_horizon,
                            motion=motion)
            distance = np.hypot(mean.x[:, 0, :] - track[0, None, :, 0], mean.y[:, 0, :] - track[0, None, :, 1])
            if terminal:
                live = _active_mask(_progress(track, route), route)[0]
                distance = np.where(live[None, :], distance, np.inf)
            reach_cache[key] = not bool((distance[:, 1:] < hard[:, None]).any())
        return reach_cache[key]

    # 候选通过可达性、静态障碍与独立安全复核（每拍各有次数上限）；key 用于缓存，polyline 为 None 表示原航线。
    def passes(key, execution, polyline, s_ret=0.0, factor=1.0):
        if not reachable(key, polyline, s_ret, factor):
            return False
        if polyline is not None and static_ok is not None:
            if key not in static_cache:
                if checks["static"] >= cfg.max_static_checks:
                    return False
                checks["static"] += 1
                static_cache[key] = bool(static_ok(np.asarray(polyline)[::5]))
            if not static_cache[key]:
                return False
        if gate is None:
            return True
        if key not in gates:
            if checks["review"] >= cfg.max_review_checks:
                return False
            checks["review"] += 1
            gates[key] = gate(execution)
        return gates[key].ok

    def finish(decision, encounters, risks, plan_out=None, execution=None, gated=None, **extra):
        diagnostics.update(decision=decision, encounters=[e.as_dict() for e in encounters],
                           risk_levels={r.target_id: r.level for r in risks}, **extra)
        side, side_targets, side_situations = memory.side, memory.side_targets, memory.side_situations
        if plan_out is not None and plan_out.started == now and plan_out.offset_deg != 0.0:
            side = math.copysign(1.0, plan_out.offset_deg)
            side_targets = tuple(sorted(plan_out.targets or diagnostics.get("risky") or
                                        [e.target_id for e in encounters]))
            side_situations = tuple((e.target_id, e.situation) for e in encounters if e.target_id in side_targets)
        elif rebased["on"] and plan_out is not None and (plan_out.offset_deg != 0.0 or abs(plan_out.lateral) > 0.5):
            # 锁定作废后仍决定继续原机动（或保持此刻横距）：按此刻的局面重新锁定，针对的目标连同此刻的全部会遇。
            side = (math.copysign(1.0, plan_out.offset_deg) if plan_out.offset_deg != 0.0
                    else -math.copysign(1.0, plan_out.lateral))
            side_targets = tuple(sorted(set(plan_out.targets) | {e.target_id for e in encounters}))
            side_situations = tuple((e.target_id, e.situation) for e in encounters)
        # 改向的舷别保留到它针对的目标都不再被跟踪为止（会遇解除后再次进入仍算同一次避让，规则 8）。
        if not set(side_targets) & ({e.target_id for e in encounters} | {t.id for t in tracks}):
            side, side_targets, side_situations = 0.0, (), ()
        if plan_out is not None:
            diagnostics.update(active=True, maneuver=plan_out.as_dict())
        if gated is not None:
            diagnostics["review"] = dict(passed=bool(gated.ok), failures=list(gated.failures),
                                         clearance=None if gated.clearance is None else round(gated.clearance, 2))
        diagnostics.update(static_checks=checks["static"], review_checks=checks["review"],
                           reachability_checks=checks["reachability"],
                           elapsed_ms=round((_time.perf_counter() - begun) * 1000.0, 2))
        return Decision(Memory(plan_out, encounters, tracks, risks, side, side_targets, side_situations, next_headings),
                        execution, diagnostics, gated)

    # 平滑回到航线的机动（偏离不到 dwa_return_offset 米时为 None）。
    def return_plan():
        if abs(d0) < return_offset:
            return None
        built = shape(0.0, back, gentle).polyline(route, frame, position, s0, route.length)
        if built is None:
            return None
        points, _, _, back_point, end_point = built
        return Maneuver(0.0, 1.0, 0.0, position, back_point, end_point, now, yaw_rate_deg=math.degrees(gentle),
                        mode=RETURN, path=tuple(map(tuple, np.round(points, 3))), lateral=0.0)

    # 不需要避让时：正在执行的机动继续（偏置航线让清后改为平滑回航线），偏离航线就平滑回去，否则沿原航线。
    def settle(encounters, risks, early_return=True, **extra):
        if plan is not None and not (plan.mode == OFFSET and early_return):
            rest, _ = remaining(plan)
            execution = Execution(rest, 1.0 if plan.mode == RETURN else remaining_factor(plan))
            if passes("keep", execution, rest):
                return finish("keep", encounters, risks, plan, execution, gates.get("keep"), **extra)
        candidate = return_plan()
        if candidate is not None and plan is not None:
            # 回航线是这次避让的收尾，不算新的行动：保留原机动的开始时刻和目标。
            candidate = replace(candidate, started=plan.started, targets=plan.targets)
        if candidate is not None:
            execution = Execution(np.asarray(candidate.path), 1.0)
            if passes("return", execution, candidate.path):
                return finish("resume" if plan is not None else "return", encounters, risks, candidate, execution,
                              gates.get("return"), **extra)
        if plan is not None:
            rest, _ = remaining(plan)
            execution = Execution(rest, 1.0)
            if passes("keep", execution, rest):
                return finish("keep", encounters, risks, plan, execution, gates.get("keep"), **extra)
        passes("nominal", None, None)
        return finish("resume" if plan is not None else "clear", encounters, risks, None, None,
                      gates.get("nominal"), **extra)

    def remaining_factor(maneuver):
        line = Polyline(maneuver.path)
        return maneuver.speed_factor if line.project(position)[0] < line.project(maneuver.waypoint)[0] else 1.0

    if not selected or path.length < 1e-3 or speed <= 0:
        encounters = update_encounters(memory.encounters, selected, set(), position, reference_heading, start_speed,
                                       now, cfg, safe_radius)
        risks = update_risks(memory.risks, {t.id: SAFE for t in selected}, now, cfg)
        if path.length < 1e-3 or speed <= 0:
            return finish("clear", encounters, risks)
        return settle(encounters, risks)

    relative = np.arange(0.0, cfg.dwa_eval_horizon + 1e-9, step)
    prediction = predict_modes(selected, now + relative, cfg)
    if plan is None and abs(d0) < return_offset and _clearly_free(
            path, start_speed, speed, prediction, relative, cfg, own_radius, cfg.trigger_factor,
            kinematics.goal_tolerance + 1.0 if terminal else None):
        encounters = update_encounters(memory.encounters, selected, set(), position, reference_heading, start_speed,
                                       now, cfg, safe_radius)
        risks = update_risks(memory.risks, {t.id: SAFE for t in selected}, now, cfg)
        passes("nominal", None, None)
        return finish("clear", encounters, risks, gated=gates.get("nominal"))

    # 规划用的预测：均值按完整时刻，不确定度只传播到 dwa_uncertainty_time 秒（之后每拍用新测量重规划）；
    # 规则与驶过让清按匀速模式的均值判断。
    capped = predict_modes(selected, now + np.minimum(relative, cfg.dwa_uncertainty_time), cfg)
    chance = replace(prediction, sxx=capped.sxx, sxy=capped.sxy, syy=capped.syy)
    mean = predict_modes(selected, now + relative, replace(cfg, prediction_turn_probability=0.0, position_sigma=0.0,
                                                          speed_sigma=0.0, course_sigma_deg=0.0))
    course = _course_along(route, position, speed, heading) if route.length > 1e-6 else heading

    # 原航线（第 0 行）与继续当前机动（第 1 行，有机动时）的推演。
    base_polylines, base_rets, base_factors, base_offsets = [path.points], [0.0], [1.0], [0.0]
    base_rates = [gentle]
    if plan is not None:
        rest, ret = remaining(plan)
        base_polylines.append(rest)
        base_rets.append(ret)
        base_factors.append(plan.speed_factor)
        base_offsets.append(plan.offset_deg)
        base_rates.append(plan_rate(plan))
    keep_index = 1 if plan is not None else None
    base = rollout(base_polylines, base_rets, base_factors, base_rates)
    base_progress = _progress(base, route)
    active = _active_mask(base_progress, route) if terminal else None
    nominal_progress = base_progress[0]

    # 会遇进入：按打算的运动（没有机动或在回航线时取原航线方向与计划航速，机动中取此刻艏向与航速）直线外推的 CPA 门槛，
    # 或原航线推演的最近距离进入期望距离。局面按两船位置和本船的方向（encounter_reference，缺省为实际运动方向）定，
    # 航速取打算的航速。
    intended = ((course, max(start_speed, speed)) if plan is None or plan.mode == RETURN else (heading, start_speed))
    velocity = (intended[1] * math.cos(intended[0]), intended[1] * math.sin(intended[0]))
    risky, cpa_detail = _cpa_risky(selected, position, velocity, now, cfg, own_radius)
    base_clearance = _clearances(base[..., 0], base[..., 1], mean, relative, cfg, own_radius, active)
    trigger = base_clearance["safe"][np.arange(len(selected)), base_clearance["closest"][0]] * cfg.trigger_factor
    risky |= {t.id for t, value, bound in zip(selected, base_clearance["minimum"][0], trigger) if value < bound}
    if (cfg.encounter_reference == "route" and (plan is None or plan.mode == RETURN) and abs(d0) < return_offset
            and abs(_wrap(heading - course)) < math.radians(45.0)):
        # 只作对比：沿原航线航行（离航线不远、艏向与航线方向相差不到 45°）时按航线方向判局面。
        reference_heading = course
    diagnostics["reference_course_deg"] = round(math.degrees(reference_heading), 1)
    encounters = update_encounters(memory.encounters, selected, risky, position, reference_heading, start_speed, now,
                                   cfg, safe_radius, planned_speed=intended[1])
    full = _clearances(base[:1, :, 0], base[:1, :, 1], prediction, relative, cfg, own_radius,
                       None if active is None else active[:1])
    risks = update_risks(memory.risks, _risk_levels(selected, full, relative, cfg), now, cfg)
    roles = {e.target_id: e.role for e in encounters}
    situations = {e.target_id: e.situation for e in encounters}
    sectors = {e.target_id: e.sector for e in encounters}
    if cfg.dwa_side_by_situation:
        # 舷别锁定跟着会遇局面走：锁定时记下的局面变了（例如先按静止物避让、随后判成对遇），或正在向左偏时出现了不在其内、
        # 规则要求向右的会遇，锁定作废——清掉记住的舷别，本拍不限定在原舷别找，刚开始的机动也按规则复核（finish 里重新锁定）。
        basis = dict(memory.side_situations)
        changed = any(i in basis and situations.get(i) not in (None, basis[i]) for i in memory.side_targets)
        to_port = memory.side < 0 or (plan is not None and plan.lateral > 0.5)
        locked_for = set(memory.side_targets) | (set(plan.targets) if plan is not None else set())
        starboard_due = any(e.target_id not in locked_for and (e.situation in (HEAD_ON, CROSSING_GIVE_WAY) or (
            e.situation == PRIVILEGED_VESSEL and e.bearing < 0)) for e in encounters)
        if changed or (to_port and starboard_due):
            rebased["on"] = True
            memory = replace(memory, side=0.0, side_targets=(), side_situations=())
            diagnostics["side_rebased"] = True
    side = memory.side if set(memory.side_targets) & {e.target_id for e in encounters} else 0.0
    ids = [t.id for t in selected]

    # GB/T 46851：各目标的安全会遇距离 SDA（附录 B 的结构，按局面扇区与目标船长）、碰撞风险等级（附录 A 的 T(DCRC)、
    # T(DCQS)），以及直航船的出手条件——对直航对象已到碰撞危险临界距离（让路船本该已经行动），且按规划器自己的转弯能力
    # 最晚还剩 stand_on_lead_time 秒就来不及在 SDA（加跟踪余量）外通过；或按船的最大转弯能力已进入紧迫局面。
    radii = np.array([t.radius for t in selected])
    sda = np.array([cfg.sda(sectors.get(i, ""), 2.0 * r) for i, r in zip(ids, radii)])
    required = own_radius + radii + sda
    hard = cfg.hard_radius(own_radius, radii)
    preferred = own_radius + radii + ((2.0 if cfg.restricted_visibility else 1.0) + cfg.sda_maneuver_margin) * sda
    gb, stand_on_emergencies = {}, {}
    judged = [k for k, i in enumerate(ids) if roles.get(i) in (GIVE_WAY, STAND_ON)]
    if judged:
        tx, ty = mean.x[judged, 0, :], mean.y[judged, 0, :]
        sides = [(-1.0, 1.0) if situations.get(ids[k]) in (OVERTAKING, OVERTAKEN) else (-1.0,) for k in judged]
        initial = [math.radians(cfg.table_turn(sectors.get(ids[k], ""))) for k in judged]
        # 最晚改向时刻的搜索步长随评价步长放大（海里量级的场景时域长，按 2 秒搜索太慢）。
        delay_step = max(2.0, step)
        t_rc = latest_turn(position, intended[0], intended[1], tx, ty, relative, preferred[judged], initial,
                           kinematics.yaw_rate_max, sides, step=delay_step)
        t_qs = latest_turn(position, intended[0], intended[1], tx, ty, relative, required[judged],
                           math.radians(cfg.gb_max_turn_deg), kinematics.yaw_rate_max, sides, step=delay_step)
        for j, k in enumerate(judged):
            gb[ids[k]] = dict(level=level_of(t_rc[j], t_qs[j]), sda=round(float(sda[k]), 1),
                              t_rc=None if t_rc[j] == NEVER else round(float(t_rc[j]), 1),
                              t_qs=None if t_qs[j] == NEVER else round(float(t_qs[j]), 1),
                              dcrc=range_at(position, intended[0], intended[1], tx[j], ty[j], relative, t_rc[j]),
                              dcqs=range_at(position, intended[0], intended[1], tx[j], ty[j], relative, t_qs[j]))
        standing = [j for j, k in enumerate(judged) if roles.get(ids[k]) == STAND_ON]
        if standing:
            rows_s = [judged[j] for j in standing]
            t_gentle = latest_turn(position, intended[0], intended[1], tx[standing], ty[standing], relative,
                                   required[rows_s] + cfg.tracking_margin, math.radians(cfg.stand_on_turn_deg or max(cfg.dwa_offset_angles_deg)),
                                   gentle, [sides[j] for j in standing], step=delay_step)
            for j, gentle_time in zip(standing, t_gentle):
                stand_on_emergencies[ids[judged[j]]] = bool(
                    (t_rc[j] != NEVER and t_rc[j] <= 0.0 and gentle_time <= cfg.stand_on_lead_time)
                    or t_qs[j] <= cfg.stand_on_lead_time)
    # 多船会遇的碰撞风险等级取 T(DCRC) 最小的目标（避让重点船，附录 A.2）。
    finite = [(info["t_rc"], i) for i, info in gb.items() if info["t_rc"] is not None]
    key_ship = min(finite)[1] if finite else None
    diagnostics.update(gb=gb, gb_key_ship=key_ship, gb_level=gb[key_ship]["level"] if key_ship else "NO_RISK")

    base_rules = evaluate_rules(np.array(base_offsets), np.array(base_factors), np.zeros(len(base_polylines), bool),
                                encounters, selected, base[..., 0], base[..., 1], base[..., 2], base_clearance,
                                relative, cfg, side, intended, 0 if keep_index is None else keep_index,
                                side_targets=memory.side_targets if side else (),
                                stand_on_emergencies=stand_on_emergencies)
    emergencies = base_rules.emergencies
    due = risky
    if cfg.dwa_action_lead >= 0.0:
        # 有碰撞危险才出手：让路对象按 T(DCRC) 判断；静止物没有局面，同样按“以 apparent_course_deg 改向最晚什么时候开始”判断。
        # 保向保速就能在理想距离外驶过的（T(DCRC) 不存在）不用动。
        moored = [k for k, i in enumerate(ids) if i in risky and roles.get(i) == NONE]
        latest = {i: gb[i]["t_rc"] for i in risky if i in gb}
        if moored:
            times = latest_turn(position, intended[0], intended[1], mean.x[moored, 0, :], mean.y[moored, 0, :], relative,
                                preferred[moored], math.radians(cfg.apparent_course_deg), kinematics.yaw_rate_max,
                                ((-1.0, 1.0),), step=max(2.0, step))
            latest.update({ids[k]: None if t == NEVER else float(t) for k, t in zip(moored, times)})
        due = {i for i in risky if roles.get(i) in (GIVE_WAY, NONE) and latest.get(i) is not None
               and latest[i] <= cfg.dwa_action_lead}
        # 一旦决定出手，这次行动把所有有风险的让路对象一起考虑：否则机动只算到为眼前这条船让清就回归，下一条船还没到点，
        # 走到半路改平行、再转出去。
        if due or any(emergencies.values()) or (plan is not None and plan.mode == OFFSET):
            due = set(risky)
    need = {i for i in due if roles.get(i) in (GIVE_WAY, NONE)} | {i for i, e in emergencies.items() if e}
    if plan is not None:
        need |= set(plan.targets) & set(roles)
    diagnostics.update(risky=sorted(risky), emergencies=emergencies,
                       nominal_clearance=_hull_clearance(base_clearance["minimum"][0], selected, own_radius),
                       targets_detail=[dict(id=t.id, range=round(cpa_detail[t.id][2], 2),
                                            tcpa=round(cpa_detail[t.id][0], 2), dcpa=round(cpa_detail[t.id][1], 2),
                                            speed=round(t.speed, 2)) for t in selected])

    # 各目标的界限（中心距离）：需避让的目标为 SDA + 跟踪余量，其余为 SDA 本身；直航对象不按船首方向放大。
    need_mask = np.array([i in need for i in ids], dtype=bool)
    bow = np.array([roles.get(i) != STAND_ON for i in ids], dtype=bool)
    encounter_mask = np.array([i in roles for i in ids], dtype=bool)
    settling = {"on": False}
    track_limits = np.where(need_mask, required + cfg.tracking_margin, required)
    no_bow = np.zeros(len(ids), dtype=bool)
    breach_p = cfg.dwa_breach_probability

    # 正在执行的机动：仍满足放宽到 dwa_keep_probability 的机会约束、预测的通过方式不违反规则就保持；刚开始的
    # （commit_time 内）只要不碰撞就保持。让路对象都已解除会遇时提前平滑回航线。
    released = plan is not None and not need and not (set(plan.targets) & set(roles))
    if plan is None and not need and abs(d0) < return_offset:
        # 没有让路义务、也没有直航船紧迫危险，船在航线上：沿原航线（直航船保向保速）。
        return settle(encounters, risks)
    if plan is not None and not released:
        breach = _Breach(base[1:2, :, 0], base[1:2, :, 1], chance, cfg, None if active is None else active[1:2])
        committed = now - plan.started < cfg.commit_time and not rebased["on"]
        if committed:
            ok = bool((breach.probability(hard, no_bow) <= breach_p).all())
        else:
            ok = (bool((breach.probability(track_limits, bow) <= cfg.dwa_keep_probability).all())
                  and not base_rules.flags[1] & (STEERING | STAND_ON_MANEUVER))
        if ok:
            rest, ret = remaining(plan)
            execution = Execution(rest, remaining_factor(plan))
            if passes("keep", execution, rest, ret, plan.speed_factor):
                return finish("commit" if committed else "keep", encounters, risks, plan, execution,
                              gates.get("keep"), selected_clearance=_hull_clearance(
                                  base_clearance["minimum"][1], selected, own_radius))

    # —— 规划：在偏置航线族里找满足约束、经济代价最小的机动 ——
    covered = set(plan.targets) if plan is not None else set()
    first_action = any(roles.get(i) == GIVE_WAY and i in risky and i not in covered for i in ids)
    need_ids = [i for i in ids if i in need]
    base_need = float(max((track_limits[ids.index(i)] for i in need_ids), default=float(required.max())))
    if plan is not None and abs(plan.lateral) > 0.5 and not rebased["on"]:
        primary = (math.copysign(1.0, plan.lateral),)
    elif side:
        primary = (1.0 if side < 0 else -1.0,)             # 舷别：右舷改向即横距为负（左正）
    elif any(situations.get(i) not in (OVERTAKING, STATIC, None) for i in need_ids):
        primary = (-1.0,)
    else:
        primary = (-1.0, 1.0)
    targets_xy = np.column_stack((mean.x[:, 0, 0], mean.y[:, 0, 0]))
    targets_v = np.array([(t.vx, t.vy) for t in selected])
    pool = []           # 已评价的候选：dict(spec, polyline, ...)

    # 候选规格 (横距, 偏出角, 航速系数, 转艏角速度)。直航船出手或已进入紧迫局面时另加一组急转（LOS 转艏角速度上限的
    # dwa_urgent_turn_fraction 倍）。
    urgent = any(stand_on_emergencies.values()) or any(gb.get(i, {}).get("level") == "CLOSE_QUARTERS" for i in need)
    rates = (gentle,) + ((cfg.dwa_urgent_turn_fraction * kinematics.yaw_rate_max,) if urgent else ())

    sampling = cfg.dwa_angle_step_deg > 0.0

    # 偏出角的下限和上限（度）：首次行动要满足“改向明显”。
    def angle_range():
        low = cfg.dwa_angle_min_deg
        if first_action:
            low = max(low, max(cfg.initial_turn(e.sector) for e in encounters if e.role == GIVE_WAY)
                      + cfg.apparent_margin_deg)
        return low, cfg.dwa_angle_max_deg

    # 这一舷要试的偏出角（度）：固定表；或按 step 采样，另加“刚好避开”和“不用再转”的角度。
    def angle_samples(sign, step_deg):
        if not sampling:
            return cfg.dwa_offset_angles_deg
        low, high = angle_range()
        values = set(np.arange(low, high + 1e-6, step_deg).tolist()) | {high}
        rows = np.flatnonzero(encounter_mask)
        tangents = _tangent_angles(position, speed, route_heading, sign, targets_xy[rows], targets_v[rows],
                                   track_limits[rows])
        values |= {a + cfg.dwa_tangent_margin_deg for a in tangents}
        if sign * psi0 > 0.0:
            values.add(abs(math.degrees(psi0)))
        return tuple(sorted({round(v, 1) for v in values if low <= v <= high}))

    def specs_for(lateral_signs, angles_of):
        specs, owners = [], []
        for sign in lateral_signs:
            for rate in rates:
                for theta_deg in angles_of(sign):
                    for factor in cfg.dwa_speed_factors:
                        owner = (sign, theta_deg, factor, rate)
                        for scale in cfg.dwa_offset_scales:
                            specs.append((sign * scale * base_need, math.radians(theta_deg), factor, rate))
                            owners.append(owner)
        return specs, owners

    def extra_specs():
        specs = [(0.0, back, f, gentle) for f in cfg.dwa_slow_factors] if abs(d0) < return_offset else []
        if abs(d0) >= return_offset:
            # 已偏离航线时：保持此刻横距平行前进（原速或降速），以及平滑回航线。
            specs += ([(d0, back, 1.0, gentle)] + [(d0, back, f, gentle) for f in cfg.dwa_slow_factors]
                      + [(0.0, back, 1.0, gentle)])
        return specs

    # 各推演驶过让清的那一步。
    def pass_steps(long_tracks, long_progress):
        need_rows = np.flatnonzero(need_mask if need_mask.any() else encounter_mask)
        if not len(need_rows):
            return np.zeros(len(long_tracks), dtype=int)
        dx = mean.x[None, need_rows, 0, :] - long_tracks[:, None, :, 0]
        dy = mean.y[None, need_rows, 0, :] - long_tracks[:, None, :, 1]
        distance = np.hypot(dx, dy)
        if terminal:
            live = _active_mask(long_progress, route)
            distance = np.where(live[:, None, :], distance, np.inf)
        course_t = mean.course[need_rows, 0, :]
        cosine = -(dx * np.cos(course_t)[None] + dy * np.sin(course_t)[None]) / np.maximum(distance, 1e-9)
        limit = (track_limits[need_rows][None, :, None] + bow[need_rows][None, :, None]
                 * (cfg.bow_domain_factor - 1.0) * cfg.safety_distance * np.maximum(cosine, 0.0))
        return _pass_index(distance, limit)

    # “转到偏出角后保持，让清了再回航线”的候选：先按一直保持推演，求让清的时刻，那时的横距就是这个候选的横距。
    # 评价时域内让不清的不算（保持下去也解决不了，回航段又在时域之外，看不出问题）。
    def hold_specs(lateral_signs, angles_of):
        if not cfg.dwa_hold_candidates:
            return []
        specs, curves = [], []
        for sign in lateral_signs:
            for rate in rates:
                radius = max(speed, 1.0) / rate
                for theta_deg in angles_of(sign):
                    theta = math.radians(theta_deg)
                    for factor in cfg.dwa_speed_factors:
                        far = sign * (abs(d0) + max(speed, start_speed) * cfg.dwa_eval_horizon * math.sin(theta) + 100.0)
                        ox, od, _ = turn_segment(d0, psi0, far, theta, radius, cfg.dwa_smooth, coarse=coarse)
                        s_all = s0 + ox
                        inside = s_all <= route.length
                        if inside.sum() < 2:
                            continue
                        s_all, d_all = s_all[inside], od[inside]
                        specs.append((theta, factor, rate))
                        curves.append((s_all, d_all, s_all[-1], s_all[-1], len(s_all)))
        if not specs:
            return []
        tracks_far, progress_far, _ = glide(curves, [spec[1] for spec in specs], True)
        result = []
        for (theta, factor, rate), curve, progress_k, k in zip(specs, curves, progress_far,
                                                               pass_steps(tracks_far, progress_far)):
            D = float(np.interp(progress_k[k], curve[0], curve[1]))
            if k < len(progress_k) - 1 and abs(D - d0) > 0.5:
                result.append((D, theta, factor, rate))
        return result

    # 评价一批候选：先按“平行到航线终点”推演求驶过让清处，再按实际的回归位置推演（都用 _glide）；与第 0、1 行一起
    # 过规则和机会约束。执行折线留到入选复核时才生成（materialize）。
    def evaluate(specs):
        items, curves = [], []
        for spec in specs:
            item = shape(spec[0], spec[1], spec[3])
            curve = item.frenet(route.length, route_limit, route.length)
            if curve is not None:          # 放不下回归段的，按让清处回归也放不下
                items.append((tuple(spec), item))
                curves.append(curve)
        if not items:
            return []
        long_tracks, long_progress, _ = glide(curves, [spec[2] for spec, _ in items], True)
        k_pass = pass_steps(long_tracks, long_progress)
        rows, curves = [], []
        for (spec, item), track_progress, k in zip(items, long_progress, k_pass):
            s_pass = float(track_progress[k]) + cfg.dwa_pass_margin_time * speed
            curve = item.frenet(s_pass, route_limit, route.length)
            if curve is None:
                continue
            rows.append(dict(spec=spec, shape=item, s_pass=s_pass, peak=item.peak_deg))
            curves.append(curve)
        if not rows:
            return []
        tracks_k, progress_k, l_backs = glide(curves, [r["spec"][2] for r in rows], False)
        for row, l_back in zip(rows, l_backs):
            row["l_back"] = float(l_back)
        tracks_all = np.concatenate((base[..., :3], tracks_k), axis=0)
        offset_deg = np.array(base_offsets + [_offset_deg(r["spec"][0], r["spec"][1], d0) for r in rows])
        factors = np.array(base_factors + [r["spec"][2] for r in rows])
        # 保持此刻横距、原速、艏向已与航线平行的候选就是保向保速，不算新的行动（直航船可以这样走）。
        steady = [abs(r["spec"][0] - d0) <= 0.5 and r["spec"][2] >= 1.0 and abs(psi0) < math.radians(5.0)
                  for r in rows]
        new = np.concatenate((np.zeros(len(base_polylines), bool), ~np.array(steady, dtype=bool)))
        progress = np.concatenate((base_progress, progress_k), axis=0)
        live = _active_mask(progress, route) if terminal else None
        clearance = _clearances(tracks_all[..., 0], tracks_all[..., 1], mean, relative, cfg, own_radius, live)
        # 首次行动的改向是否明显（规则 8(b)）按执行折线本身的峰值改向角判断（航控照它转，验收看的也是实际转过的角度）；
        # 原航线、继续当前机动和不改横距的候选按推演艏向。
        window = relative <= cfg.dwa_apparent_window
        alteration = np.degrees(np.abs(_wrap(tracks_all[:, window, 2] - heading)).max(axis=1))
        for j, row in enumerate(rows):
            D = row["spec"][0]
            if abs(D - d0) > 0.5:
                alteration[len(base_polylines) + j] = abs(math.copysign(row["peak"], D - d0) - math.degrees(psi0))
        rules = evaluate_rules(offset_deg, factors, new, encounters, selected, tracks_all[..., 0], tracks_all[..., 1],
                               tracks_all[..., 2], clearance, relative, cfg, side, intended,
                               0 if keep_index is None else keep_index, alteration if first_action else None,
                               apparent=first_action or (plan is None and not settling["on"]),
                               side_targets=memory.side_targets if side else (),
                               stand_on_emergencies=stand_on_emergencies)
        hook = np.zeros(len(tracks_all), dtype=bool)
        if cfg.dwa_hook_gap > 0.0:
            history = (np.array([item[0] - now for item in past_headings], dtype=float),
                       np.array([item[1] for item in past_headings], dtype=float))
            hook = _hooks(history, float(heading), tracks_all, relative, cfg.dwa_hook_turn_deg, cfg.dwa_hook_gap)
        breach = _Breach(tracks_all[..., 0], tracks_all[..., 1], chance, cfg, live)
        p_track = breach.probability(track_limits, bow)
        p_required = breach.probability(required, bow)
        p_hard = breach.probability(hard, no_bow)
        cost = _economy(tracks_all, progress, route, s0, nominal_progress, speed, cfg)
        offset_rows = len(base_polylines)
        for j, row in enumerate(rows):
            k = offset_rows + j
            D, theta, factor, _ = row["spec"]
            moved = abs(D - d0) > 0.5
            vo = False
            if moved and cfg.velocity_obstacle_enabled and len(selected):
                direction = route_heading + math.copysign(theta, D - d0)
                v = np.array([[speed * factor * math.cos(direction), speed * factor * math.sin(direction)]])
                tau = np.array([min(cfg.velocity_obstacle_time,
                                    abs(D - d0) / max(math.sin(theta), 1e-3) / max(speed * factor, 0.1))])
                vo = bool(in_velocity_obstacle(position, v, tau, targets_xy, targets_v, hard)[0])
            row.update(cost=float(cost[k]), flags=int(rules.flags[k]), vo=vo, hook=bool(hook[k]),
                       p_track=p_track[k], p_required=p_required[k], p_hard=p_hard[k],
                       minimum=clearance["minimum"][k])
        # 第 0、1 行（原航线、继续当前机动）也作为候选，只加一次。
        if not any(r.get("base") is not None for r in pool):
            for k in range(offset_rows):
                pool.append(dict(base=k, spec=None, cost=float(cost[k]), flags=int(rules.flags[k]), vo=False,
                                 hook=bool(hook[k]),
                                 p_track=p_track[k], p_required=p_required[k], p_hard=p_hard[k],
                                 minimum=clearance["minimum"][k]))
        return rows

    # 候选所在的层：0 合规、不超机会约束、不在速度障碍里且不造成急转折返；1 同 0 但造成急转折返；2 为不超机会约束而背离
    # 方向性规则（须声明）；3 合规、需避让目标不进入要求净距本身且不碰撞；4 只要不碰撞。直航船在紧迫危险前一律不机动。
    # -1 为不可取。
    def tier_of(row):
        if row["flags"] & STAND_ON_MANEUVER:
            return -1
        steering = bool(row["flags"] & STEERING)
        within = bool((row["p_track"] <= breach_p).all())
        safe_hard = bool((row["p_hard"] <= breach_p).all())
        if within and not steering and not row["vo"]:
            return 1 if row["hook"] else 0
        if within:
            return 2
        if not steering and safe_hard and bool((row["p_required"][need_mask] <= breach_p).all()):
            return 3
        return 4 if safe_hard else -1

    # 评价一组偏出角：横距网格 + 改向保持，再在可行与不可行之间二分横距。
    def search_angles(lateral_signs, angles_of, extra=()):
        specs, owners = specs_for(lateral_signs, angles_of)
        specs += list(extra)
        owners += [None] * len(extra)
        rows = evaluate(specs)
        pool.extend(rows)
        pool.extend(evaluate(hold_specs(lateral_signs, angles_of)))
        # 二分细化：每个（舷别, 偏出角, 航速系数）组合在“最后一个不可行”与“第一个可行（第 0 层）”的横距之间找刚好够的值。
        by_spec = {row["spec"]: row for row in rows}
        brackets, costs = {}, {}
        for owner in {o for o in owners if o is not None}:
            sign, theta_deg, factor, rate = owner
            scales = list(cfg.dwa_offset_scales)
            feasible = [by_spec.get((sign * s * base_need, math.radians(theta_deg), factor, rate)) for s in scales]
            ok = [r is not None and tier_of(r) == 0 for r in feasible]
            if True in ok and ok.index(True) > 0:
                first = ok.index(True)
                brackets[owner] = [scales[first - 1], scales[first]]
                costs[owner] = feasible[first]["cost"]
        if sampling:
            # 角度多了，只细化代价最低的几组。
            brackets = {o: brackets[o] for o in sorted(brackets, key=costs.get)[:3]}
        for _ in range(cfg.dwa_bisect_steps):
            if not brackets:
                break
            order = list(brackets)
            middles = [0.5 * sum(brackets[o]) for o in order]
            batch = [(o[0] * m * base_need, math.radians(o[1]), o[2], o[3]) for o, m in zip(order, middles)]
            refined = {row["spec"]: row for row in evaluate(batch)}
            pool.extend(refined.values())
            for owner, middle, spec in zip(order, middles, batch):
                row = refined.get(spec)
                if row is not None and tier_of(row) == 0:
                    brackets[owner][1] = middle
                else:
                    brackets[owner][0] = middle

    # 搜索一舷或两舷：不采样时就是固定表。采样时先隔档粗采样，再在最好的候选两边细化；粗采样没有合格的才把步长上的角度全试一遍。
    def evaluate_with_refinement(lateral_signs, include_extra):
        extra = extra_specs() if include_extra else []
        step_deg = cfg.dwa_angle_step_deg
        if not sampling:
            search_angles(lateral_signs, lambda sign: angle_samples(sign, 0.0), extra)
            return
        tried = {sign: angle_samples(sign, 2.0 * step_deg) for sign in lateral_signs}
        search_angles(lateral_signs, tried.get, extra)
        feasible = [r for r in pool if r.get("spec") is not None and abs(r["spec"][0] - d0) > 0.5 and tier_of(r) == 0
                    and math.copysign(1.0, r["spec"][0]) in tried]
        if feasible:
            best = min(feasible, key=lambda r: r["cost"])
            sign, theta_deg = math.copysign(1.0, best["spec"][0]), round(math.degrees(best["spec"][1]), 1)
            low, high = angle_range()
            nearby = tuple(v for v in (theta_deg - step_deg, theta_deg + step_deg)
                           if low <= v <= high and v not in tried[sign])
            if nearby:
                search_angles((sign,), lambda _: nearby)
            return
        rest = {sign: tuple(v for v in angle_samples(sign, step_deg) if v not in tried[sign]) for sign in lateral_signs}
        if any(rest.values()):
            search_angles(lateral_signs, rest.get)

    # 不需要避让、但已偏离航线或机动还没结束时：回航线、保持此刻横距平行前进、继续当前机动三者一起过规则和机会约束，
    # 取不形成新危险（GB/T 46851 7.3.1 e）中代价最小的；都不行时继续当前机动或保持平行。
    def settle_checked():
        settling["on"] = True
        if abs(d0) < return_offset or (plan is not None and plan.mode == RETURN and not encounter_mask.any()):
            return settle(encounters, risks, early_return=False)
        # 还有会遇中的目标时才考虑保持此刻横距平行前进（等它驶过让清再回去）。
        specs = [(0.0, back, 1.0, gentle)] + ([(d0, back, 1.0, gentle)] if encounter_mask.any() else [])
        rows = evaluate(specs)
        pool.extend(rows)
        keep_row = next((r for r in pool if r.get("base") == 1), None)
        back_row = next((r for r in rows if r["spec"][0] == 0.0), None)
        hold_row = next((r for r in rows if r["spec"][0] != 0.0), None)
        diagnostics["settle"] = [dict(kind=kind, tier=tier_of(r), cost=round(r["cost"], 1))
                                 for kind, r in (("keep", keep_row), ("return", back_row), ("parallel", hold_row))
                                 if r is not None]
        usable = {kind: r for kind, r in (("keep", keep_row), ("return", back_row), ("parallel", hold_row))
                  if r is not None and tier_of(r) == 0}
        order = []
        if "return" in usable and ("keep" not in usable or plan.mode == OFFSET and usable["return"]["cost"]
                                   < usable["keep"]["cost"] - cfg.dwa_settle_hysteresis):
            order.append("return")
        order += [kind for kind in ("keep", "return", "parallel") if kind in usable and kind not in order]
        if plan is None and hold_row is not None and "parallel" not in order:
            order.append("parallel")          # 没有机动可继续、回航线又不行时，保持此刻横距平行前进
        for kind in order:
            row = {"keep": keep_row, "return": back_row, "parallel": hold_row}[kind]
            if kind == "keep":
                rest, ret = remaining(plan)
                if passes("keep", Execution(rest, remaining_factor(plan)), rest, ret, plan.speed_factor):
                    return finish("keep", encounters, risks, plan, Execution(rest, remaining_factor(plan)),
                                  gates.get("keep"))
                continue
            key = ("spec",) + tuple(round(v, 4) for v in row["spec"])
            materialize(row)
            if not passes(key, Execution(row["points"], 1.0), row["points"], row["s_ret"], 1.0):
                continue
            if kind == "return":
                started, targets_kept = (plan.started, plan.targets) if plan is not None else (now, ())
                maneuver = Maneuver(0.0, 1.0, 0.0, position, row["back_point"], row["end_point"], started,
                                    yaw_rate_deg=math.degrees(gentle), targets=targets_kept, mode=RETURN,
                                    path=tuple(map(tuple, np.round(row["points"], 3))), lateral=0.0)
                return finish("resume" if plan is not None else "return", encounters, risks, maneuver,
                              Execution(np.asarray(row["points"]), 1.0), gates.get(key))
            return _adopt(row, plan, need, now, position, d0, finish, encounters, risks, gates, {},
                          decision="parallel")
        if plan is not None:
            rest, ret = remaining(plan)
            passes("keep", Execution(rest, remaining_factor(plan)), rest, ret, plan.speed_factor)
            return finish("keep", encounters, risks, plan, Execution(rest, remaining_factor(plan)), gates.get("keep"))
        return settle(encounters, risks)

    if released or (plan is None and not need):
        return settle_checked()

    evaluate_with_refinement(primary, True)

    def choose():
        for level in range(5):
            rows = [r for r in pool if tier_of(r) == level]
            # 同一层按经济代价排；都背离方向性规则（第 2 层）时原航线排最后，“不动”不能因为最便宜就被选中。留不够要求距离的两层另排。
            ranked = (_rank_relaxed(rows, required, max(cfg.tracking_margin, 1.0)) if level >= 3 else
                      sorted(rows, key=lambda r: (r.get("base") == 0 and level == 2, r["cost"])))
            for row in ranked:
                if row.get("base") == 0:
                    if abs(d0) < return_offset and passes("nominal", None, None):
                        return row, level
                elif row.get("base") == 1:
                    rest, ret = remaining(plan)
                    if passes("keep", Execution(rest, remaining_factor(plan)), rest, ret, plan.speed_factor):
                        return row, level
                else:
                    key = ("spec",) + tuple(round(v, 4) for v in row["spec"])
                    materialize(row)
                    if passes(key, Execution(row["points"], row["spec"][2]), row["points"], row["s_ret"],
                              row["spec"][2]):
                        return row, level
        return None, None

    chosen, level = choose()
    if chosen is None and len(primary) == 1:
        # 首选一舷没有可行的：另一舷也评价（为此背离方向性规则时按第 2、4 层声明）。
        evaluate_with_refinement((-primary[0],), False)
        chosen, level = choose()
    diagnostics.update(candidates=len(pool), vo_pruned=int(sum(bool(r["vo"]) for r in pool)))
    info = {}
    if chosen is not None:
        if chosen["flags"] & STEERING:
            info["rule_departure"] = describe(chosen["flags"])
        if level == 1:
            info["hook_unavoidable"] = True
        if level >= 3:
            info["rules_relaxed" if level == 4 else "intrusion_unavoidable"] = True
        info.update(cost=round(chosen["cost"], 2), selected_clearance=_hull_clearance(chosen["minimum"], selected,
                                                                                      own_radius))
        if chosen.get("base") == 0:
            return finish("resume" if plan is not None else "nominal", encounters, risks, None, None,
                          gates.get("nominal"), **info)
        if chosen.get("base") == 1:
            rest, _ = remaining(plan)
            return finish("keep", encounters, risks, plan, Execution(rest, remaining_factor(plan)),
                          gates.get("keep"), **info)
        return _adopt(chosen, plan, need, now, position, d0, finish, encounters, risks, gates, info)
    # 都不通过：已复核过的轨迹中净距最大的作最小风险参考，请求人工接管。
    info.update(emergency=True, takeover_request=True)
    reviewed = [(key, result) for key, result in gates.items() if result.trajectory is not None]
    if reviewed:
        key, result = max(reviewed, key=lambda item: -math.inf if item[1].clearance is None else item[1].clearance)
        if key == "keep" and plan is not None:
            rest, _ = remaining(plan)
            return finish("emergency", encounters, risks, plan, Execution(rest, remaining_factor(plan)), result,
                          **info)
        if isinstance(key, tuple):
            row = next(r for r in pool if r.get("spec") is not None
                       and ("spec",) + tuple(round(v, 4) for v in r["spec"]) == key)
            return _adopt(materialize(row), plan, need, now, position, d0, finish, encounters, risks, gates, info,
                          decision="emergency")
        return finish("emergency", encounters, risks, None, None, result, **info)
    return finish("fallback", encounters, risks, None, None, None, **info)


# 改向角（度，右舷为正）：横距变小（向右）为右舷；横距不变（平行或降速）为 0。
def _offset_deg(D, theta, d0):
    if abs(D - d0) <= 0.5:
        return 0.0
    return math.degrees(theta) if D < d0 else -math.degrees(theta)


# 采用一个偏置候选：生成机动与执行方式。
def _adopt(row, plan, need, now, position, d0, finish, encounters, risks, gates, info, decision=None):
    D, theta, factor, rate = row["spec"]
    # 机动记的是平行段实际的横距（形状可能只转回平行）。
    D_eff = float(row["shape"].D) if row.get("shape") is not None else float(D)
    targets = tuple(sorted(set(need) | (set(plan.targets) if plan is not None else set())))
    maneuver = Maneuver(_offset_deg(D, theta, d0), factor, 0.0, position, row["back_point"], row["end_point"], now,
                        yaw_rate_deg=math.degrees(rate), targets=targets, mode=OFFSET, path=tuple(map(tuple, np.round(row["points"], 3))),
                        lateral=D_eff)
    key = ("spec",) + tuple(round(v, 4) for v in row["spec"])
    if decision is None:
        decision = "adjust" if plan is not None else "new"
    # 同一舷、横距变化不大（不超过 10 米或原横距的四分之一）的调整是同一次机动的细化，对方看不出新的行动：保留开始时刻。
    # 沿原航线降速后再按降速重规划（横距都为 0、航速系数不变）也是同一次行动。
    same_side = plan is not None and plan.mode == OFFSET and D_eff * plan.lateral > 0 \
        and abs(D_eff - plan.lateral) <= max(10.0, 0.25 * abs(plan.lateral))
    same_slowdown = plan is not None and plan.mode == OFFSET and abs(D_eff) < 0.5 and abs(plan.lateral) < 0.5 \
        and abs(plan.offset_deg) < 1e-6 and abs(factor - plan.speed_factor) < 1e-6
    if same_side or same_slowdown:
        maneuver = replace(maneuver, started=plan.started)
    return finish(decision, encounters, risks, maneuver, Execution(np.asarray(row["points"]), factor), gates.get(key),
                  **info)
