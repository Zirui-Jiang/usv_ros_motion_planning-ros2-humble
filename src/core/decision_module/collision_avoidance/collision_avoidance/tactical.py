# 战术避碰：在原航线之上生成一组候选机动（改向 + 降速 + 保持时间；或预测型动态窗口的转艏角速度 × 航速 × 保持时间），
# 速度障碍预筛后按本船运动能力推演一段时间，与多模式预测的目标逐时刻比较间距，加上海事规则、偏航和换机动代价，
# 按代价从低到高经规则硬约束、三自由度可达性、静态障碍和独立安全复核选出一个，并保持到驶过让清。
"""Scenario-based tactical collision avoidance on top of the nominal route.

Each candidate is either the nominal route (possibly at reduced speed for a
while), a two-leg detour (hold a course offset from the route direction to an
avoidance point A, then return to a rejoin point B on the route), or, with
``local_planner: dwa_v1``, a predictive dynamic-window sample (hold a yaw rate
for a while at a reachable speed, then return to the route). Candidates whose
first leg is inside a target's velocity obstacle are dropped. The rest are
rolled out with the own vessel's yaw-rate and acceleration limits, compared
with the multi-mode target predictions at the same times and scored.

Selection walks the candidates from cheapest to dearest and accepts the first
one that passes, in this order: the rule constraints (a stand-on vessel does
not manoeuvre before the emergency; a steering-rule violation only when no
compliant candidate avoids a predicted collision, rule 2(b)), the three-DOF
reachability re-check of a short list, the static map, and the independent
review of the trajectory that would actually be published. If nothing passes,
the reference with the largest reviewed clearance is used and flagged as an
emergency with a takeover request. The chosen manoeuvre is kept (with
hysteresis) and executed by the ordinary LOS planner along
``[ship, A, B, rest of route]``.
"""
from dataclasses import dataclass, field, replace
import math
import time as _time

import numpy as np

from .encounters import (CROSSING_GIVE_WAY, GIVE_WAY, HEAD_ON, PRIVILEGED_VESSEL, RESTRICTED_VISIBILITY,
                         update_encounters)
from .geometry import Polyline, simplify
from .prediction import predict_modes
from .reachability import PlanarMotion
from .risk import SAFE, clearance_terms, raw_level, update_risks
from .rules import STAND_ON_MANEUVER, STEERING, describe, evaluate_rules
from .targets import cpa, select_targets
from .velocity_obstacle import in_velocity_obstacle

NOMINAL, KEEP, NEW = 0, 1, 2
# 有方向性义务的会遇局面：驶过让清之前，恢复原航线须先确认原航线不违反这些规则（不走预筛的快速恢复）。
DIRECTIONAL = (HEAD_ON, CROSSING_GIVE_WAY, PRIVILEGED_VESSEL, RESTRICTED_VISIBILITY)


# 本船推演用的运动能力：最大转艏角速度（弧度/秒）、航向比例增益、路点切换距离与终点容差（米）。
@dataclass(frozen=True)
class Kinematics:
    yaw_rate_max: float = 0.3
    kp_yaw: float = 1.0
    switch_distance: float = 5.0
    goal_tolerance: float = 1.0


# 一次机动。offset_deg 为改向角（右舷为正）；为 0 时是沿原航线降速，到 until（绝对时间，秒）恢复。
# 改向机动先驶向避让点 waypoint（phase 0，航速 speed_factor 倍），再回到原航线上的 rejoin（phase 1，原航速）。
# 动态窗口机动另带 arc：从 origin 起按恒定转艏角速度转向的那段弧线（若干点），驶向 waypoint 时沿它走。
@dataclass(frozen=True)
class Maneuver:
    offset_deg: float
    speed_factor: float
    hold_time: float
    origin: tuple
    waypoint: tuple
    rejoin: tuple
    started: float
    until: float = 0.0
    phase: int = 0
    arc: tuple = ()
    yaw_rate_deg: float | None = None
    turn_time: float = 0.0
    # 这次机动已经在为哪些目标避让（开始时有风险的目标，继续执行期间新出现风险的也算）。
    targets: tuple = ()
    # 速度障碍局部规划（local_planner: vo_v1）的机动方式：hold 保持航向 course（绝对，弧度）与航速，slow 沿原航线降速，
    # return 从船位驶向回归点 rejoin 回到原航线；其余规划方法为空。
    # 默认局部规划（local_planner: dwa）的机动方式：offset 偏置平行航线（path 为整条执行折线，lateral 为平行段离原航线的
    # 横距，米，左正；waypoint 为开始回归处，rejoin 为回到航线处），dwa_return 为平滑回到原航线（path 同上）。
    mode: str = ""
    course: float | None = None
    path: tuple = ()
    lateral: float = 0.0

    # 沿原航线降速（没有避让点和回归点，三点都是开始时的船位）；0 度的两段式（平行航线方向）不算。
    @property
    def on_path(self):
        return tuple(self.waypoint) == tuple(self.origin) == tuple(self.rejoin)

    # 便于日志和状态显示的简短描述。
    def label(self):
        speed = "" if self.speed_factor >= 1.0 else f" speed x{self.speed_factor:g}"
        if self.mode == "offset":
            if abs(self.lateral) < 0.5:
                return f"keep to route{speed}"
            side = "starboard" if self.lateral < 0 else "port"
            if self.offset_deg == 0.0:
                return f"parallel {side} {abs(self.lateral):.0f} m{speed}"
            return f"offset {side} {abs(self.lateral):.0f} m{speed} (out {abs(self.offset_deg):.0f} deg)"
        if self.mode == "dwa_return":
            return "smooth return to route"
        if self.mode == "hold":
            if self.offset_deg == 0.0:
                return f"parallel to route{speed} (hold course)"
            side = "starboard" if self.offset_deg > 0 else "port"
            return f"{side} {abs(self.offset_deg):g} deg{speed} (hold course)"
        if self.mode == "slow":
            return f"keep course{speed}"
        if self.mode == "return":
            return "return to route"
        if self.on_path:
            return f"keep course{speed} for {self.hold_time:g} s"
        if self.yaw_rate_deg is not None:
            side = "starboard" if self.offset_deg > 0 else "port" if self.offset_deg < 0 else "ahead"
            return (f"dwa {side} {abs(self.offset_deg):.0f} deg (yaw rate {abs(self.yaw_rate_deg):g} deg/s){speed}, "
                    f"hold {self.hold_time:g} s")
        if self.offset_deg == 0.0:
            return f"parallel to route{speed}, hold {self.hold_time:g} s"
        side = "starboard" if self.offset_deg > 0 else "port"
        return f"{side} {abs(self.offset_deg):g} deg{speed}, hold {self.hold_time:g} s"

    def as_dict(self):
        return dict(label=self.label(), offset_deg=self.offset_deg, speed_factor=self.speed_factor,
                    hold_time=self.hold_time, waypoint=list(self.waypoint), rejoin=list(self.rejoin),
                    started=self.started, phase=self.phase, yaw_rate_deg=self.yaw_rate_deg, mode=self.mode)


# 跨规划周期保留的避碰状态：当前机动、会遇记录、各目标最近一次的快照（偶尔漏检一帧时按它外推，不当成目标消失），
# 各目标的风险等级（带迟滞），以及最近一次改向的舷别（右舷 1、左舷 -1、尚未改向 0）和那次改向是为哪些目标做的。
# 对这些目标的会遇还没全部解除时，不再向另一舷改向（规则 8：行动要让对方看得明白），中间隔着一次降速也算；
# 为另一批目标（例如前一条船驶过让清后新来的船）改向不受限制。
@dataclass(frozen=True)
class Memory:
    maneuver: Maneuver | None = None
    encounters: tuple = ()
    tracks: tuple = ()
    risks: tuple = ()
    side: float = 0.0
    side_targets: tuple = ()
    # 定下舷别时各目标的会遇局面（(编号, 局面) 对；dwa_side_by_situation 用它判断局面变没变）。
    side_situations: tuple = ()
    # 本船近期艏向记录（(时刻, 艏向) 对；dwa_hook_gap > 0 时用来判断候选会不会造成急转折返）。
    headings: tuple = ()


# 执行方式：points 为本拍要交给 LOS 的折线（N×2，首点为船位），None 表示沿原航线；speed_factor 乘原航速。
@dataclass(frozen=True)
class Execution:
    points: np.ndarray | None
    speed_factor: float


# 一拍的决定：新的记忆、要执行的机动（None 为沿原航线原速）、诊断信息，以及选中候选的门禁结果（含已生成的参考轨迹）。
@dataclass(frozen=True)
class Decision:
    memory: Memory
    execution: Execution | None
    diagnostics: dict = field(default_factory=dict)
    gated: object | None = None


# 机动推进：到达或越过避让点进入回归段，到达或越过回归点、或降速时间已到则结束（返回 None）。
def advance(maneuver, position, now, switch_distance):
    if maneuver is None:
        return None
    if maneuver.on_path:
        return None if now >= maneuver.until else maneuver
    p = np.asarray(position, dtype=float)
    a, b, o = (np.asarray(v, dtype=float) for v in (maneuver.waypoint, maneuver.rejoin, maneuver.origin))
    if maneuver.phase == 0:
        if np.linalg.norm(a - p) < switch_distance or np.dot(a - p, a - o) <= 0:
            maneuver = replace(maneuver, phase=1)
    if maneuver.phase == 1:
        if np.linalg.norm(b - p) < switch_distance or np.dot(b - p, b - a) <= 0:
            return None
    return maneuver


# 候选集合：各候选的类型、改向角、航速系数、保持时间及几何（避让点、回归点、回归点弧长）、起始阶段；
# 动态窗口候选另有恒定转艏角速度 arc_rate（弧度/秒，其余为 nan）。
@dataclass
class _Candidates:
    kind: list
    offset: np.ndarray
    factor: np.ndarray
    hold: np.ndarray
    legs: np.ndarray        # 是否为改向两段式
    ax: np.ndarray
    ay: np.ndarray
    bx: np.ndarray
    by: np.ndarray
    sb: np.ndarray
    phase: np.ndarray
    slow_until: np.ndarray  # 沿原航线降速持续到的相对时间（秒）
    arc_rate: np.ndarray
    turn_time: np.ndarray   # 动态窗口样本按恒定转艏角速度转弯的时长（秒），其后沿新航向驶向避让点

    def __len__(self):
        return len(self.kind)

    # 取出部分候选（下标数组）。
    def subset(self, index):
        index = np.asarray(index, dtype=int)
        return _Candidates(kind=[self.kind[i] for i in index], **{
            name: getattr(self, name)[index] for name in ("offset", "factor", "hold", "legs", "ax", "ay", "bx", "by",
                                                          "sb", "phase", "slow_until", "arc_rate", "turn_time")})


# 原航线在船位处的方向（改向角的基准）：看航线本身（去掉船位接回航线的那一段），从船位在航线上的投影向前取一段距离。
# 船偏离航线时（例如机动中途）若按接回段的方向算，“右转 30 度”会变成朝航线另一侧转。
def _route_course(path, position, speed, fallback):
    if path.length < 1e-6:
        return fallback
    route = Polyline(path.points[1:]) if len(path.points) > 2 else path
    if route.length < 1e-6:
        route = path
    arc, _ = route.project(position)
    here = route.point_at(arc)
    ahead = route.point_at(min(route.length, arc + max(10.0, 5.0 * speed)))
    delta = ahead - here
    if np.linalg.norm(delta) < 1e-6:
        return route.heading_at(min(arc, route.length), fallback)
    return math.atan2(delta[1], delta[0])


# 船位离航线本身（去掉船位接回航线的那一段）的距离，米。
def _off_track(path, position):
    if len(path.points) <= 2:
        return 0.0
    route = Polyline(path.points[1:])
    if route.length < 1e-6:
        return 0.0
    _, lateral = route.project(position)
    return abs(float(lateral))


# 原航线、继续当前机动、沿原航线降速这几类候选的行（两种局部规划方法共用）。
def _base_rows(path, position, now, maneuver, config, limit):
    rows = [dict(kind=NOMINAL, offset=0.0, factor=1.0, hold=0.0, legs=False, a=position, b=position,
                 sb=0.0, phase=2, slow=0.0)]
    if maneuver is not None:
        if maneuver.on_path:
            rows.append(dict(kind=KEEP, offset=0.0, factor=maneuver.speed_factor, hold=maneuver.hold_time,
                             legs=False, a=position, b=position, sb=0.0, phase=2,
                             slow=max(0.0, maneuver.until - now)))
        else:
            sb = min(path.project(maneuver.rejoin)[0], limit)
            row = dict(kind=KEEP, offset=maneuver.offset_deg, factor=maneuver.speed_factor,
                       hold=maneuver.hold_time, legs=True, a=maneuver.waypoint,
                       b=tuple(path.point_at(sb)), sb=sb, phase=maneuver.phase, slow=0.0)
            if maneuver.yaw_rate_deg is not None and maneuver.phase == 0:
                # 动态窗口机动还在弧线上：按恒定转艏角速度推演剩余的转弯时间，之后驶向避让点。
                row.update(arc=math.radians(maneuver.yaw_rate_deg),
                           turn=max(0.0, maneuver.started + maneuver.turn_time - now))
            rows.append(row)
    for factor in config.speed_factors:
        for hold in config.hold_times:
            if factor < 1.0:
                rows.append(dict(kind=NEW, offset=0.0, factor=factor, hold=hold, legs=False, a=position,
                                 b=position, sb=0.0, phase=2, slow=hold))
    return rows


# 由行与新增的两段式几何（改向角、系数、保持、避让点、回归点弧长、转艏角速度）拼成候选集合。
def _assemble(rows, path, grid, ax, ay, sb, arc_rate, turn_time=None):
    array = lambda key, dtype=float: np.array([row[key] for row in rows], dtype=dtype)  # noqa: E731
    count = len(grid)
    rejoin = path.point_at(sb) if count else np.empty((0, 2))
    return _Candidates(
        kind=[row["kind"] for row in rows] + [NEW] * count,
        offset=np.r_[array("offset"), grid[:, 0]], factor=np.r_[array("factor"), grid[:, 1]],
        hold=np.r_[array("hold"), grid[:, 2]], legs=np.r_[array("legs", bool), np.ones(count, bool)],
        ax=np.r_[[row["a"][0] for row in rows], ax], ay=np.r_[[row["a"][1] for row in rows], ay],
        bx=np.r_[[row["b"][0] for row in rows], rejoin[:, 0]], by=np.r_[[row["b"][1] for row in rows], rejoin[:, 1]],
        sb=np.r_[array("sb"), sb], phase=np.r_[array("phase", int), np.zeros(count, int)],
        slow_until=np.r_[array("slow"), np.zeros(count)],
        arc_rate=np.r_[[row.get("arc", np.nan) for row in rows], arc_rate],
        turn_time=np.r_[[row.get("turn", 0.0) for row in rows], np.zeros(count) if turn_time is None else turn_time])


# 回归点弧长：避让点投影前方 横距/tan(回归夹角)（不少于最短段长）处，且不越过 limit。
def _rejoin_arc(path, ax, ay, config, limit):
    sa, lateral = path.project(np.column_stack((ax, ay)))
    tangent = math.tan(math.radians(config.rejoin_angle_deg))
    return np.minimum(sa + np.maximum(lateral / tangent, config.min_leg_length), limit)


# 生成候选：原航线、继续当前机动、以及 改向角 × 航速系数 × 保持时间 的新机动（0 度只配降速；机动中偏离航线时另有 0 度两段式）。
def _candidates(path, position, heading, speed, now, maneuver, config, rejoin_limit):
    limit = min(path.length, rejoin_limit)
    rows = _base_rows(path, position, now, maneuver, config, limit)
    # 改向两段式：避让点在 原航线方向-改向角 上距船 max(最短段长, 航速×系数×保持时间) 处，
    # 回归点在避让点投影前方 横距/tan(回归夹角)（不少于最短段长）处，且不越过 rejoin_limit。
    # 机动中船已偏离航线（超过最短段长）时另加 0 度：沿与航线平行的方向继续一段再回归，
    # 追越慢船时不必每次换机动都再往外转一次。
    offsets = tuple(config.course_offsets_deg)
    if maneuver is not None and _off_track(path, position) > config.min_leg_length:
        offsets += (0.0,)
    grid = np.array([(o, f, h) for f in config.speed_factors for h in config.hold_times
                     for o in offsets], dtype=float).reshape(-1, 3)
    course = _route_course(path, position, speed, heading)
    direction = course - np.radians(grid[:, 0])
    length = np.maximum(config.min_leg_length, grid[:, 1] * speed * grid[:, 2])
    ax = position[0] + length * np.cos(direction)
    ay = position[1] + length * np.sin(direction)
    sb = _rejoin_arc(path, ax, ay, config, limit)
    return _assemble(rows, path, grid, ax, ay, sb, np.full(len(grid), np.nan))


# 10-22 版预测型动态窗口（dwa_v1，只作对照）的候选：在可达的“航速—转艏角速度”窗口中采样并滚动展开。每个样本为（目标航速 = 原航速 ×
# dwa_v1_speed_factors，转艏角速度取 ±yaw_rate_max 上 dwa_v1_yaw_rate_samples 档中与转向同号的非零值），保持到艏向转到终了
# 艏向为止，再沿终了艏向直航 dwa_v1_keep_times 秒，之后回到原航线，推演满 horizon 秒。终了艏向 = 原航线方向 −
# dwa_v1_heading_offsets_deg（右舷为正，0 为与航线平行），转向取从此刻艏向转过去较近的一侧；与此刻艏向相差不到 2° 时
# 就是保持此刻艏向直航（转艏角速度 0），此刻艏向不在任何终了艏向附近时另有一组保持此刻艏向直航的样本。
# 终了艏向按原航线定，相邻两拍的样本集合不随艏向漂移，同一终了艏向、同一航速的样本就是当前机动的延续。
# 动态窗口的可达性在推演里体现：航速按加减速上限趋向样本航速，转艏角速度不超过上限。
# 避让点为直航段的终点（弧长按转弯期间的平均航速近似）；改向角为终了艏向相对原航线方向的偏转。
def _dwa_candidates(path, position, heading, speed, start_speed, now, maneuver, config, kinematics, rejoin_limit):
    limit = min(path.length, rejoin_limit)
    rows = _base_rows(path, position, now, maneuver, config, limit)
    course = _route_course(path, position, speed, heading)
    levels = np.linspace(-kinematics.yaw_rate_max, kinematics.yaw_rate_max, config.dwa_v1_yaw_rate_samples)
    # 两侧对称的档位取绝对值后去重（linspace 两侧的值差一个舍入误差，先取整再去重）。
    levels = np.unique(np.round(np.abs(levels[np.abs(levels) > 1e-9]), 9))
    samples = []
    current = -math.degrees((heading - course + math.pi) % (2.0 * math.pi) - math.pi)
    offsets = list(config.dwa_v1_heading_offsets_deg)
    if min(abs(current - o) for o in offsets) >= 2.0:
        offsets.append(current)
    for offset in offsets:
        turn = (course - math.radians(offset) - heading + math.pi) % (2.0 * math.pi) - math.pi
        rates = [0.0] if abs(turn) < math.radians(2.0) else [math.copysign(level, turn) for level in levels]
        for rate in rates:
            for factor in config.dwa_v1_speed_factors:
                for keep in config.dwa_v1_keep_times:
                    if rate == 0.0 and keep <= 0.0:
                        continue
                    samples.append((offset, rate, factor, 0.0 if rate == 0.0 else turn / rate, keep))
    samples = np.array(samples, dtype=float).reshape(-1, 5)
    offset, rate, factor, turn_time, keep_time = (samples[:, i] for i in range(5))
    velocity = np.maximum(_mean_speed(start_speed, speed * factor, turn_time, config), 0.1)
    end = np.where(rate == 0.0, heading, course - np.radians(offset))
    straight = np.maximum(speed * factor, 0.1) * keep_time
    turning = rate != 0.0
    safe_rate = np.where(turning, rate, 1.0)
    arc_x = np.where(turning, velocity / safe_rate * (np.sin(end) - math.sin(heading)), 0.0)
    arc_y = np.where(turning, velocity / safe_rate * (math.cos(heading) - np.cos(end)), 0.0)
    ax = position[0] + arc_x + straight * np.cos(end)
    ay = position[1] + arc_y + straight * np.sin(end)
    # 避让点离船太近（低速、转得少、不直航）时没有意义。
    keep = np.hypot(ax - position[0], ay - position[1]) >= 0.5 * config.min_leg_length
    samples, ax, ay = samples[keep], ax[keep], ay[keep]
    grid = np.column_stack((samples[:, 0], samples[:, 2], samples[:, 3] + samples[:, 4]))
    sb = _rejoin_arc(path, ax, ay, config, limit)
    return _assemble(rows, path, grid, ax, ay, sb, samples[:, 1], samples[:, 3])


# 从 start 按加减速上限趋向 target、保持 duration 秒期间的平均航速（米/秒）。
def _mean_speed(start, target, duration, config):
    rate = np.where(target >= start, config.acceleration, config.deceleration)
    ramp = np.minimum(np.abs(target - start) / rate, duration)
    reached = start + np.sign(target - start) * rate * ramp
    distance = 0.5 * (start + reached) * ramp + target * (duration - ramp)
    return distance / np.maximum(duration, 1e-9)


# 速度障碍预筛：新的改向候选（含动态窗口样本）第一段的速度在 min(驶完第一段的时间, velocity_obstacle_time) 内会进入
# 某个目标的碰撞净距（按匀速）的，丢掉；原航线、继续机动和沿原航线降速的候选保留。全部改向候选都冲突时一个也不丢。
def _velocity_obstacle_screen(candidates, position, heading, speed, prediction, targets, config, own_radius):
    new_legs = np.array([kind == NEW for kind in candidates.kind]) & candidates.legs
    if not config.velocity_obstacle_enabled or not targets or not new_legs.any():
        return candidates, 0
    dx, dy = candidates.ax - position[0], candidates.ay - position[1]
    arc = ~np.isnan(candidates.arc_rate)
    chord = np.hypot(dx, dy)
    # 两段式按指向避让点的速度；动态窗口样本第一段是弧，取弦的平均速度（弦长 / 保持时间），转弯滞后忽略，只剔除明显冲突。
    velocity = np.where(arc, chord / np.maximum(candidates.hold, 1e-9), np.maximum(speed * candidates.factor, 0.1))
    tau = np.minimum(np.where(arc, candidates.hold, chord / np.maximum(velocity, 1e-9)), config.velocity_obstacle_time)
    direction = np.arctan2(dy, dx)
    v = np.column_stack((velocity * np.cos(direction), velocity * np.sin(direction)))
    targets_xy = np.column_stack((prediction.x[:, 0, 0], prediction.y[:, 0, 0]))
    targets_v = np.array([(t.vx, t.vy) for t in targets])
    radius = config.hard_radius(own_radius, prediction.radius)
    conflict = new_legs & in_velocity_obstacle(position, v, tau, targets_xy, targets_v, radius)
    if not conflict.any() or conflict.sum() == new_legs.sum():
        return candidates, 0
    return candidates.subset(np.flatnonzero(~conflict)), int(conflict.sum())


# 向量化推演全部候选：返回 (x, y, psi, u) 四个 (K, N+1) 数组。改向段先指向避让点（动态窗口样本按恒定转艏角速度
# 保持到时），再指向回归点，回到航线后纯追踪前视点；转艏角速度和加减速受限，接近终点按减速度刹停。
# motion 为三自由度运动（reachability.PlanarMotion），缺省为运动学模型。
def _rollout(candidates, path, position, heading, speed, start_speed, config, kinematics, motion=None):
    dt = config.rollout_step
    steps = int(math.ceil(config.horizon / dt))
    k = len(candidates)
    x = np.full(k, float(position[0]))
    y = np.full(k, float(position[1]))
    psi = np.full(k, float(heading))
    u = np.full(k, float(start_speed))
    phase = candidates.phase.copy()
    # 回到航线后的弧长参数按航速推进（不逐步投影）；纯追踪前视点使船沿航线行驶，转弯处略有超前不影响间距评估。
    sigma = np.where(phase == 2, 0.0, candidates.sb)
    ox, oy = float(position[0]), float(position[1])
    ax, ay, bx, by = candidates.ax, candidates.ay, candidates.bx, candidates.by
    ab = np.hypot(bx - ax, by - ay)
    to_a_x, to_a_y = ax - ox, ay - oy
    a_to_b_x, a_to_b_y = bx - ax, by - ay
    tail = path.length - candidates.sb
    legs = candidates.legs
    any_legs = bool(legs.any())
    arc = ~np.isnan(candidates.arc_rate)
    any_arc = bool(arc.any())
    arc_rate = np.nan_to_num(candidates.arc_rate)
    # 沿原航线的候选航速系数只在降速时间内生效；改向候选只在驶向避让点时生效。
    factor_minus_one = candidates.factor - 1.0
    xs, ys, ps, us = (np.empty((k, steps + 1)) for _ in range(4))
    xs[:, 0], ys[:, 0], ps[:, 0], us[:, 0] = x, y, psi, u
    switch = kinematics.switch_distance
    rate_limit, gain = kinematics.yaw_rate_max, kinematics.kp_yaw
    brake, up = config.deceleration * dt, config.acceleration * dt
    two_brake = 2.0 * config.deceleration
    two_pi = 2.0 * math.pi
    cumulative, path_x, path_y, length = path.cumulative, path.points[:, 0], path.points[:, 1], path.length
    single = len(path.points) == 1
    for n in range(1, steps + 1):
        elapsed = (n - 1) * dt
        if any_legs:
            # 阶段切换：进入切换圆或越过该点（相对来向）即切换；动态窗口样本按保持时间切换。
            dxa, dya = ax - x, ay - y
            da = np.sqrt(dxa * dxa + dya * dya)
            reached_a = (da < switch) | (dxa * to_a_x + dya * to_a_y <= 0)
            if any_arc:
                # 弧线转弯期间不切换（弧上可能暂时“越过”避让点的投影）。
                reached_a = reached_a & ~(arc & (elapsed < candidates.turn_time))
            phase[(phase == 0) & reached_a] = 1
            dxb, dyb = bx - x, by - y
            db = np.sqrt(dxb * dxb + dyb * dyb)
            joined = (phase == 1) & ((db < switch) | (dxb * a_to_b_x + dyb * a_to_b_y <= 0))
            sigma[joined] = candidates.sb[joined]
            phase[joined] = 2
            first, second = phase == 0, phase == 1
        on_path = phase == 2
        s = np.minimum(sigma + np.maximum(5.0, 2.5 * u), length)
        if single:
            tx, ty = np.full(k, path_x[0]), np.full(k, path_y[0])
        else:
            tx, ty = np.interp(s, cumulative, path_x), np.interp(s, cumulative, path_y)
        if any_legs:
            tx[first], ty[first] = ax[first], ay[first]
            tx[second], ty[second] = bx[second], by[second]
            remaining = np.where(first, da + ab + tail, np.where(second, db + tail, length - sigma))
            slow = np.where(legs, first, elapsed < candidates.slow_until)
        else:
            remaining = length - sigma
            slow = elapsed < candidates.slow_until
        error = (np.arctan2(ty - y, tx - x) - psi + math.pi) % two_pi - math.pi
        rate = np.minimum(np.maximum(gain * error, -rate_limit), rate_limit)
        if any_arc:
            rate = np.where(arc & first & (elapsed < candidates.turn_time), arc_rate, rate)
        command = np.minimum(speed * (1.0 + slow * factor_minus_one),
                             np.sqrt(two_brake * np.maximum(remaining - kinematics.goal_tolerance, 0.0)))
        if motion is None:
            u = u + np.minimum(np.maximum(command - u, -brake), up)
            middle = psi + 0.5 * rate * dt
            x = x + u * np.cos(middle) * dt
            y = y + u * np.sin(middle) * dt
            psi = (psi + rate * dt + math.pi) % two_pi - math.pi
        else:
            x, y, psi, u = motion.step(x, y, psi, rate, command, dt)
        sigma = np.where(on_path, np.minimum(sigma + u * dt, length), sigma)
        xs[:, n], ys[:, n], ps[:, n], us[:, n] = x, y, psi, u
    return xs, ys, ps, us


# 推演中本船已到达终点（离原航线终点不超过终点容差 + 1 米且航速低于 0.1 米/秒）之后的各步为 False，其余为 True；
# 第 0 步总为 True。只在原航线终点就是任务终点时使用：任务到点即结束，之后目标是否经过终点不再是航行避碰的问题。
def _active_mask(xs, ys, us, path, kinematics):
    end = path.points[-1]
    arrived = (np.hypot(xs - end[0], ys - end[1]) <= kinematics.goal_tolerance + 1.0) & (us < 0.1)
    arrived[:, 0] = False
    return ~np.maximum.accumulate(arrived, axis=1)


# 与当前机动同一运动的候选 (K,)：同为沿原航线降速、或同为（非动态窗口的）两段式，改向角与航速系数都相同。
# 动态窗口机动：同为动态窗口样本、终了艏向相差不到 3°、航速系数相同即算延续（对方看到的是同一个航向航速）。
def _extensions(candidates, maneuver):
    if maneuver is None:
        return np.zeros(len(candidates), dtype=bool)
    if maneuver.yaw_rate_deg is not None:
        return (~np.isnan(candidates.arc_rate) & (np.abs(candidates.offset - maneuver.offset_deg) < 3.0)
                & np.isclose(candidates.factor, maneuver.speed_factor))
    same_type = candidates.legs != maneuver.on_path
    return (same_type & np.isnan(candidates.arc_rate) & np.isclose(candidates.offset, maneuver.offset_deg)
            & np.isclose(candidates.factor, maneuver.speed_factor))


# 视线方向的标准差 (K, M, Q, N)：目标位置协方差投影到本船—目标连线上。
def _line_sigma(dx, dy, distance, prediction):
    variance = prediction.sxx[None] * dx * dx + 2.0 * prediction.sxy[None] * dx * dy + prediction.syy[None] * dy * dy
    return np.sqrt(np.maximum(variance, 0.0)) / np.maximum(distance, 1e-9)


# 计算各候选与目标逐时刻的间距与代价。期望净距按船首方向扩张（动态安全域）；有不确定度或多模式时，侵入程度、进入碰撞净距
# 和进入要求净距都取各模式按概率加权的期望/概率。代价为按时间加权的最大值加上停留在期望净距内的平均程度。
# 规则判断、最近点等只看匀速模式的均值（tx、ty、distance、closest、minimum）。
# active (K, N) 为 False 的时刻（本船已到终点）不计间距。
def _clearances(xs, ys, prediction, relative, config, own_radius, active=None):
    count = len(xs)
    radii = prediction.radius
    safe = config.safe_radius(own_radius, radii[:, None], relative[None, :])            # (M, N)
    hard = config.hard_radius(own_radius, radii)                                          # (M,)
    # 侵入项的界限：要求净距再留一半跟踪余量。预测恰好贴着 20 米的方案，执行中跟踪误差一大就会越线。
    required = config.required_radius(own_radius, radii) + 0.5 * config.tracking_margin
    dx = xs[:, None, None, :] - prediction.x[None]                                        # (K, M, Q, N)
    dy = ys[:, None, None, :] - prediction.y[None]
    distance_q = np.hypot(dx, dy)
    if active is not None:
        distance_q = np.where(active[:, None, None, :], distance_q, np.inf)
    domain = np.broadcast_to(safe[None, :, None, :], distance_q.shape)
    if config.bow_domain_factor > 1.0 and prediction.moving.any():
        # 本船在目标船首方向时期望净距放大：放大量随 本船方位与目标航向夹角的余弦 递减，正横及以后为 0。
        cosine = (dx * np.cos(prediction.course[None]) + dy * np.sin(prediction.course[None])) / np.maximum(distance_q, 1e-9)
        extra = (config.bow_domain_factor - 1.0) * config.safety_distance * np.maximum(cosine, 0.0)
        domain = domain + extra * prediction.moving[None, :, None, None]
    if prediction.modes == 1 and not prediction.uncertain:
        distance, dom = distance_q[:, :, 0, :], domain[:, :, 0, :]
        violation = np.clip((dom - distance) / (dom - hard[None, :, None]), 0.0, 1.0)
        p_collision = (distance < hard[None, :, None]).astype(float)
        p_intrusion = (distance < required[None, :, None]).astype(float)
        p_domain = (distance < dom).astype(float)
    else:
        weight = prediction.weight[None, :, :, None]
        limits, req = hard[None, :, None, None], required[None, :, None, None]
        if prediction.uncertain:
            sigma = np.maximum(_line_sigma(dx, dy, distance_q, prediction), 1e-6)
            terms = clearance_terms(distance_q, sigma, domain, limits, req)
        else:
            # 多模式但没有不确定度：每个模式按确定值算，再按模式概率加权。
            terms = (np.clip((domain - distance_q) / (domain - limits), 0.0, 1.0), (distance_q < limits).astype(float),
                     (distance_q < req).astype(float), (distance_q < domain).astype(float))
        violation, p_collision, p_intrusion, p_domain = ((weight * term).sum(axis=2) for term in terms)
        distance, dom = distance_q[:, :, 0, :], domain[:, :, 0, :]
    weight_t = (config.time_weight_reference / np.maximum(relative, config.time_weight_reference)) ** config.time_weight_power
    risk = weight_t * (config.weight_risk * violation ** 2 + config.weight_collision * p_collision
                       + config.weight_intrusion * p_intrusion)
    # 取最大值时不计此刻（第 0 步对所有候选都一样，已在净距内时会让各候选的最大值都打满、分不出好坏）；
    # 再加一项在期望净距内停留的平均程度，近距离时能尽快脱离的候选更便宜。推演末端仍在接近的会遇另按外推的最近点计入。
    peak = risk[..., 1:].reshape(count, -1).max(axis=1)
    if len(relative) > 1:
        peak = np.maximum(peak, _terminal_risk(xs, ys, prediction, relative, config, own_radius, hard, active))
    cost = peak + config.weight_risk * violation[..., 1:].mean(axis=2).max(axis=1)
    closest = np.argmin(distance, axis=2)
    minimum = np.take_along_axis(distance, closest[..., None], axis=2)[..., 0]
    tx, ty = prediction.nominal
    return dict(tx=tx, ty=ty, distance=distance, safe=safe, domain=np.asarray(dom), hard=hard, cost=cost,
                closest=closest, minimum=minimum, collided=p_collision >= 0.5, p_collision=p_collision,
                p_domain=p_domain)


# 推演时域之外的会遇（K,）：推演末端仍在接近的目标，按末端的本船速度与目标匀速外推求最近点；最近点在末端之后
# horizon 秒以内时，按侵入期望净距（含船首扩张）的程度计 weight_risk·v²，时间权重取最近点的时刻。没有这一项时，
# 降速把会遇推到时域之外的候选看起来没有冲突：16 节时为 1.4 公里外的对遇船降到四分之一航速，几分钟后再避让。
# 只看匀速模式的均值；本船已到终点（active 末端为 False）的候选不计。
def _terminal_risk(xs, ys, prediction, relative, config, own_radius, hard, active=None):
    dt = relative[-1] - relative[-2]
    tx, ty = prediction.nominal
    own_vx, own_vy = (xs[:, -1] - xs[:, -2]) / dt, (ys[:, -1] - ys[:, -2]) / dt
    target_vx, target_vy = (tx[:, -1] - tx[:, -2]) / dt, (ty[:, -1] - ty[:, -2]) / dt
    rx, ry = tx[None, :, -1] - xs[:, -1, None], ty[None, :, -1] - ys[:, -1, None]           # (K, M)
    wx, wy = target_vx[None, :] - own_vx[:, None], target_vy[None, :] - own_vy[:, None]
    w2 = wx * wx + wy * wy
    tcpa = np.where(w2 > 1e-9, -(rx * wx + ry * wy) / np.maximum(w2, 1e-9), 0.0)
    ahead = (tcpa > 0.0) & (tcpa <= config.horizon)
    cx, cy = rx + wx * tcpa, ry + wy * tcpa
    dcpa = np.hypot(cx, cy)
    when = relative[-1] + tcpa
    domain = config.safe_radius(own_radius, prediction.radius[None, :], when)
    if config.bow_domain_factor > 1.0 and prediction.moving.any():
        course = prediction.course[:, 0, -1]
        cosine = -(cx * np.cos(course)[None, :] + cy * np.sin(course)[None, :]) / np.maximum(dcpa, 1e-9)
        domain = domain + ((config.bow_domain_factor - 1.0) * config.safety_distance * np.maximum(cosine, 0.0)
                           * prediction.moving[None, :])
    violation = np.clip((domain - dcpa) / (domain - hard[None, :]), 0.0, 1.0)
    weight_t = (config.time_weight_reference / np.maximum(when, config.time_weight_reference)) ** config.time_weight_power
    term = np.where(ahead, weight_t * config.weight_risk * violation ** 2, 0.0)
    if active is not None:
        term = np.where(active[:, -1:], term, 0.0)
    return term.max(axis=1) if term.shape[1] else np.zeros(len(xs))


# 航程损失（K,）：推演结束时沿原航线的进度比原航线少多少，按一个推演时长内的航程归一化；
# 偏航（K,）：推演全程离原航线的平均横距（每 5 步取一个点），每 100 米计一倍 weight_deviation。
def _progress_costs(path, xs, ys, speed, config):
    arcs, _ = path.project(np.column_stack((xs[:, -1], ys[:, -1])))
    loss = np.maximum(0.0, arcs[0] - arcs) / max(speed * config.horizon, 1.0)
    cost = config.weight_progress * loss
    if config.weight_deviation > 0.0:
        sample_x, sample_y = xs[:, ::5], ys[:, ::5]
        _, lateral = path.project(np.column_stack((sample_x.ravel(), sample_y.ravel())))
        cost = cost + config.weight_deviation * lateral.reshape(sample_x.shape).mean(axis=1) / 100.0
    return cost


# 候选第一段相对本船此刻艏向的实际改向角（度，绝对值）：两段式取指向避让点的方向，动态窗口样本取转过的角度，
# 沿原航线降速为 0。船已偏离航线时，“平行航线”可能是一次很大的改向，也可能什么都没变，要按它判断改向是否明显。
def _alterations(candidates, position, heading):
    dx, dy = candidates.ax - position[0], candidates.ay - position[1]
    toward = np.degrees(np.abs((np.arctan2(dy, dx) - heading + math.pi) % (2.0 * math.pi) - math.pi))
    arc = ~np.isnan(candidates.arc_rate)
    turned = np.minimum(np.degrees(np.abs(np.nan_to_num(candidates.arc_rate) * candidates.turn_time)), 180.0)
    far = np.hypot(dx, dy) > 1e-6
    return np.where(candidates.legs, np.where(arc, turned, np.where(far, toward, 0.0)), 0.0)


# 机动本身的代价（K,）：改向越大、降速越多、保持越久越贵；有会遇局面时偏好右转，让路时改向应足够明显
# （给了实际改向角 alteration 时按它判断，只看 fresh 标出的新机动）。
def _maneuver_costs(candidates, encounters, config, alteration=None, fresh=None):
    offset = np.abs(candidates.offset) / 90.0
    slowdown = 1.0 - candidates.factor
    longest = max(max(config.hold_times), max(config.dwa_v1_keep_times))
    cost = (config.weight_course * offset ** 2 + config.weight_speed * slowdown
            + config.weight_duration * (candidates.hold / longest) * (offset + slowdown))
    roles = {e.role for e in encounters}
    if config.colregs_enabled and roles - {"NONE"}:
        cost += config.weight_port * (candidates.offset < 0)
    if config.colregs_enabled and GIVE_WAY in roles:
        if alteration is None:
            small = (np.abs(candidates.offset) > 0) & (np.abs(candidates.offset) < config.apparent_course_deg)
        else:
            small = fresh & (alteration < config.apparent_course_deg + config.apparent_margin_deg) & (candidates.factor > 0.5)
        cost += config.weight_apparent * small
    cost[0] = 0.0
    return cost


# 候选 k 要做静态复核的折线（船位、避让点、回归点）；沿原航线的候选不需要。
def _candidate_polyline(candidates, k, position):
    if not candidates.legs[k]:
        return None
    points = [tuple(position)]
    if candidates.phase[k] == 0:
        points.append((candidates.ax[k], candidates.ay[k]))
    points.append((candidates.bx[k], candidates.by[k]))
    return np.asarray(points, dtype=float)


# 各目标风险等级（不含迟滞）：按原航线（候选 0）侵入动态安全域、进入碰撞净距的最大概率与首次达到门限的时刻。
def _risk_levels(selected, clearance, relative, config):
    levels = {}
    for i, target in enumerate(selected):
        p_domain = float(clearance["p_domain"][0, i].max())
        p_hit = clearance["p_collision"][0, i]
        hits = np.flatnonzero(p_hit >= config.risk_danger_probability)
        when = float(relative[hits[0]]) if len(hits) else math.inf
        levels[target.id] = raw_level(p_domain, float(p_hit.max()), when, config)
    return levels


# 一拍避碰决定。nominal_path 是原航线（N×2，首点为船位），speed 为原航速；static_ok(points) 复核候选折线不碰静态障碍；
# rejoin_limit 是回归点沿原航线的最大弧长（航路模式下不越过下一个必经航点）。
# gate(execution) 为独立安全复核门禁（execution 为 None 表示原航线），返回 review.GateResult；缺省不复核。
# dynamics 为三自由度模型（reachability.PlanarModel），body_velocity 为本船船体系 (u, v, r)；缺省不做第二层可达性校核。
# terminal 表示原航线终点就是任务终点（本船在那里停下、任务结束），推演到达之后的时刻不计间距。
def decide(position, heading, start_speed, now, nominal_path, speed, targets, memory, config, *,
           own_radius, kinematics=Kinematics(), static_ok=None, rejoin_limit=math.inf, gate=None, dynamics=None,
           body_velocity=None, terminal=False):
    """Return a :class:`Decision` for this planning cycle."""
    if config.local_planner == "dwa":
        from .dwa_planner import decide_dwa
        return decide_dwa(position, heading, start_speed, now, nominal_path, speed, targets, memory, config,
                          own_radius=own_radius, kinematics=kinematics, static_ok=static_ok, rejoin_limit=rejoin_limit,
                          gate=gate, dynamics=dynamics, body_velocity=body_velocity, terminal=terminal)
    if config.local_planner == "vo_v1":
        from .vo_planner import decide_vo
        return decide_vo(position, heading, start_speed, now, nominal_path, speed, targets, memory, config,
                         own_radius=own_radius, kinematics=kinematics, static_ok=static_ok, rejoin_limit=rejoin_limit,
                         gate=gate, dynamics=dynamics, body_velocity=body_velocity, terminal=terminal)
    begun = _time.perf_counter()
    # 要求净距、跟踪余量、避让段长度和推演步长随原航速放大（低速时不变）。
    config = config.scaled(speed)
    position = (float(position[0]), float(position[1]))
    memory = memory or Memory()
    path = Polyline(simplify(np.asarray(nominal_path, dtype=float)[:, :2]))
    maneuver = advance(memory.maneuver, position, now, kinematics.switch_distance)
    # 这一拍没出现、但上次快照还没过期（target_timeout 内）的目标继续按匀速外推参与判断，漏检一两帧不会让机动中断。
    selected = select_targets(tuple(targets) + tuple(memory.tracks), position, now, timeout=config.target_timeout,
                              consider_range=config.consider_range, limit=config.max_targets)
    tracks = selected
    diagnostics = dict(targets=len(selected), decision="clear", active=False, planner=config.local_planner,
                       safety_distance=round(config.safety_distance, 2))
    own_velocity = (start_speed * math.cos(heading), start_speed * math.sin(heading))
    gates = {}

    def safe_radius(target):
        return config.safe_radius(own_radius, target.radius)

    def gate_nominal():
        if gate is None:
            return True
        if 0 not in gates:
            gates[0] = gate(None)
        return gates[0].ok

    def finish(decision, encounters, risks, maneuver_out=None, execution=None, gated=None, **extra):
        diagnostics.update(decision=decision, encounters=[e.as_dict() for e in encounters],
                           risk_levels={r.target_id: r.level for r in risks}, **extra)
        side, side_targets = memory.side, memory.side_targets
        if maneuver_out is not None and maneuver_out.started == now and maneuver_out.offset_deg != 0.0:
            side = math.copysign(1.0, maneuver_out.offset_deg)
            side_targets = tuple(sorted(diagnostics.get("risky") or [e.target_id for e in encounters]))
        # 改向的舷别保留到它针对的目标都不再被跟踪为止，不在会遇解除时清零：驶过让清、会遇解除后，回航线的
        # 路线又与同一条船冲突时会再次进入会遇，那仍是同一次避让，不能改向另一舷（规则 8）。
        if not set(side_targets) & ({e.target_id for e in encounters} | {t.id for t in tracks}):
            side, side_targets = 0.0, ()
        if gated is None and maneuver_out is None and 0 in gates:
            gated = gates[0]
        if gated is not None:
            diagnostics["review"] = dict(passed=bool(gated.ok), failures=list(gated.failures),
                                         clearance=None if gated.clearance is None else round(gated.clearance, 2))
        diagnostics["elapsed_ms"] = round((_time.perf_counter() - begun) * 1000.0, 2)
        return Decision(Memory(maneuver_out, encounters, tracks, risks, side, side_targets), execution, diagnostics,
                        gated)

    if not selected or path.length < 1e-3 or speed <= 0:
        encounters = update_encounters(memory.encounters, selected, set(), position, heading, start_speed,
                                       now, config, safe_radius)
        risks = update_risks(memory.risks, {t.id: SAFE for t in selected}, now, config)
        return finish("resume" if maneuver is not None else "clear", encounters, risks)
    relative = np.arange(int(math.ceil(config.horizon / config.rollout_step)) + 1) * config.rollout_step
    prediction = predict_modes(selected, now + relative, config)
    # 有方向性义务、尚未驶过让清的会遇存在时，机动中不走预筛的快速恢复：恢复原航线前要按规则复核（对遇须左舷对左舷等）。
    directional = maneuver is not None and any(e.situation in DIRECTIONAL for e in memory.encounters)
    # 预筛：按航速剖面沿原航线理想推进，离所有目标都远于（期望净距 + 余量）时不必推演。
    if not directional and _clearly_free(path, start_speed, speed, prediction, relative, config, own_radius,
                                         1.0 + config.resume_margin if maneuver is not None else config.trigger_factor,
                                         kinematics.goal_tolerance + 1.0 if terminal else None) \
            and gate_nominal():
        encounters = update_encounters(memory.encounters, selected, set(), position, heading, start_speed,
                                       now, config, safe_radius)
        risks = update_risks(memory.risks, {t.id: SAFE for t in selected}, now, config)
        return finish("resume" if maneuver is not None else "clear", encounters, risks)
    # 推演全部候选（第 0 个是原航线）。推演耗时主要随步数、而非候选数增长，所以不再单独先推演原航线。
    if config.local_planner == "dwa_v1":
        candidates = _dwa_candidates(path, position, heading, speed, start_speed, now, maneuver, config, kinematics,
                                     rejoin_limit)
    else:
        candidates = _candidates(path, position, heading, speed, now, maneuver, config, rejoin_limit)
    candidates, pruned = _velocity_obstacle_screen(candidates, position, heading, speed, prediction, selected,
                                                   config, own_radius)
    xs, ys, ps, us = _rollout(candidates, path, position, heading, speed, start_speed, config, kinematics)
    active = _active_mask(xs, ys, us, path, kinematics) if terminal else None
    clearance = _clearances(xs, ys, prediction, relative, config, own_radius, active)
    # 原航线上最近距离进入 期望净距×trigger_factor 的目标判为有碰撞风险。
    trigger = clearance["safe"][np.arange(len(selected)), clearance["closest"][0]] * config.trigger_factor
    risky = {target.id for target, value, limit in zip(selected, clearance["minimum"][0], trigger) if value < limit}
    # 本船打算的运动：没有机动时取原航线方向与计划航速，机动中取实际艏向与航速（规则评价用）。新局面按两船位置和此刻的
    # 艏向定，航速取打算的航速（起步加速时实际航速很小，按它会把追越判成交叉）。
    intended = ((_route_course(path, position, speed, heading), max(start_speed, speed)) if maneuver is None
                else (heading, start_speed))
    encounters = update_encounters(memory.encounters, selected, risky, position, heading, start_speed, now,
                                   config, safe_radius, planned_speed=intended[1])
    risks = update_risks(memory.risks, _risk_levels(selected, clearance, relative, config), now, config)
    nominal_clearance = _hull_clearance(clearance["minimum"][0], selected, own_radius)
    new = np.array([kind == NEW for kind in candidates.kind])
    # 与当前机动同一运动（改向角、航速系数、类型相同，只是保持时间不同）的新候选是它的延续：对方看到的航向航速不变，
    # 不算新的行动（直航船不因此算提前机动，也不算换机动），选中后保留原机动的开始时刻。
    extension = _extensions(candidates, maneuver) & new
    fresh = new & ~extension
    # 上一次改向的舷别只对那次改向所针对、此刻在会遇中的目标（含会遇解除后又再次进入的）有约束力。
    side = memory.side if set(memory.side_targets) & {e.target_id for e in encounters} else 0.0
    keep_index = candidates.kind.index(KEEP) if KEEP in candidates.kind else None
    alteration = _alterations(candidates, position, heading)
    # 对还没有被当前机动照顾到的让路对象，新机动就是对它的首次行动，改向要明显（规则 8(b)）。
    covered = set(maneuver.targets) if maneuver is not None else set()
    first_action = any(e.role == GIVE_WAY and e.target_id in risky and e.target_id not in covered for e in encounters)
    rules = evaluate_rules(candidates.offset, candidates.factor, fresh, encounters, selected, xs, ys, ps, clearance,
                           relative, config, side, intended, 0 if keep_index is None else keep_index,
                           alteration if first_action else None, apparent=first_action or maneuver is None,
                           side_targets=memory.side_targets if side else ())
    nominal_lawful = not rules.flags[0] & (STEERING | STAND_ON_MANEUVER)
    # 原航线是否有冲突：确定值时就是代价是否大于 0；有不确定度或多模式时，概率尾部会让远处目标也带一点代价，
    # 只在确有目标判为有风险（匀速模式最近距离进入期望净距）时才算冲突，否则会为无风险的目标反复机动。
    nominal_conflict = clearance["cost"][0] > 0 and (bool(risky) or (prediction.modes == 1 and not prediction.uncertain))
    quiet = nominal_lawful and ((maneuver is None and not nominal_conflict) or (
        maneuver is not None
        and not np.any(clearance["distance"][0] < clearance["domain"][0] * (1.0 + config.resume_margin))))
    if quiet and gate_nominal():
        return finish("resume" if maneuver is not None else "clear", encounters, risks, risky=sorted(risky),
                      nominal_clearance=nominal_clearance, selected_clearance=nominal_clearance, vo_pruned=pruned)
    total = (clearance["cost"] + rules.cost + _maneuver_costs(candidates, encounters, config,
                                                               alteration if first_action else None, fresh)
             + _progress_costs(path, xs, ys, speed, config))
    if keep_index is not None:
        # 换机动的代价；平行航线（已让开后沿与航线平行的方向继续，含动态窗口终了艏向 0° 的样本）是当前避让的延续，
        # 不算换机动。
        parallel = candidates.legs & (candidates.offset == 0.0)
        total = total + (fresh & ~parallel) * config.weight_switch
    # 改到另一舷（规则 8）的代价 weight_reversal 在规则评价里，与 REVERSAL 标志同一条件。
    # 记录各目标的直线 CPA/TCPA，便于运行观察。
    risk_rows = []
    for target in selected:
        tcpa, dcpa = cpa(position, own_velocity, target.position_at(now), (target.vx, target.vy))
        x, y = target.position_at(now)
        risk_rows.append(dict(id=target.id, range=round(math.hypot(x - position[0], y - position[1]), 2),
                              tcpa=round(tcpa, 2), dcpa=round(dcpa, 2), speed=round(target.speed, 2)))
    diagnostics.update(targets_detail=risk_rows, risky=sorted(risky), candidates=len(candidates), vo_pruned=pruned,
                       emergencies=rules.emergencies, nominal_clearance=nominal_clearance)
    context = _Context(candidates, total, clearance, rules, maneuver, keep_index, position, heading, now, config,
                       static_ok, gate, gates, path, rejoin_limit, speed, start_speed, kinematics, prediction, relative,
                       own_radius, dynamics, body_velocity, terminal, _requirements(selected, encounters, config,
                                                                                    own_radius), nominal_conflict,
                       (xs, ys, config.rollout_step), frozenset(risky))
    choice, decision, info = _select(context, nominal_lawful)
    diagnostics.update(info)
    diagnostics.update(cost=round(float(total[choice]), 4),
                       selected_clearance=_hull_clearance(clearance["minimum"][choice], selected, own_radius))
    new_maneuver = _maneuver_for(candidates, choice, maneuver, position, now, heading, speed,
                                 (xs, ys, config.rollout_step))
    if new_maneuver is not None and extension[choice]:
        new_maneuver = replace(new_maneuver, started=maneuver.started, targets=maneuver.targets)
        diagnostics["extension"] = True
    if new_maneuver is not None:
        new_maneuver = replace(new_maneuver, targets=tuple(sorted(set(new_maneuver.targets) | risky)))
    execution = None
    if new_maneuver is not None:
        diagnostics.update(active=True, maneuver=new_maneuver.as_dict())
        execution = _execution(new_maneuver, path, position, rejoin_limit)
    gated = gates.get(choice) if gate is not None else None
    return finish(decision, encounters, risks, new_maneuver, execution, gated)


# 预筛余量（米）：理想推进不含转弯滞后和起步加速的误差，用它兜住。
_SCREEN_MARGIN = 10.0
# 预筛时目标位置不确定度取几倍标准差。
_SCREEN_SIGMA = 3.0


# 理想推进：航速从当前值按加减速上限趋向原航速，沿原航线走，到终点停下；离各目标各模式（概率不为 0）的距离
# 减去 3 倍标准差后都大于 期望净距×factor + 船首扩张 + 余量 时返回真。arrival 不为 None 时，理想推进到达终点
# （离终点不超过 arrival 米）之后的时刻不计。
def _clearly_free(path, start_speed, speed, prediction, relative, config, own_radius, factor, arrival=None):
    dt = config.rollout_step
    steps = len(relative) - 1
    rising = np.minimum(speed, start_speed + config.acceleration * dt * np.arange(1, steps + 1))
    falling = np.maximum(speed, start_speed - config.deceleration * dt * np.arange(1, steps + 1))
    profile = rising if start_speed <= speed else falling
    arcs = np.r_[0.0, np.cumsum(profile * dt)]
    points = path.point_at(np.minimum(arcs, path.length))
    distance = np.hypot(points[None, None, :, 0] - prediction.x, points[None, None, :, 1] - prediction.y)
    if prediction.uncertain:
        distance = distance - _SCREEN_SIGMA * np.sqrt(prediction.sxx + prediction.syy)
    distance = np.where(prediction.weight[:, :, None] > 0.0, distance, np.inf)
    if arrival is not None:
        arrived = arcs >= path.length - arrival
        arrived[0] = False
        distance = np.where(arrived[None, None, :], np.inf, distance)
    extra = (config.bow_domain_factor - 1.0) * config.safety_distance
    limit = (config.safe_radius(own_radius, prediction.radius[:, None], relative[None, :]) * factor
             + extra + _SCREEN_MARGIN)
    return not np.any(distance < limit[:, None, :])


# 各目标要求的最小中心距离 (M,)：本船直航时只要求不碰撞（碰撞距离），其余（让路、静止物、尚无会遇）为要求净距本身。
def _requirements(targets, encounters, config, own_radius):
    roles = {e.target_id: e.role for e in encounters}
    return np.array([config.hard_radius(own_radius, t.radius) if roles.get(t.id) == "STAND_ON"
                     else config.required_radius(own_radius, t.radius) for t in targets], dtype=float)


# 两船外接圆之间的最小净距（米），所有目标取最小；没有目标时为 None。
def _hull_clearance(minimum, targets, own_radius):
    if not len(targets):
        return None
    return round(float(np.min(minimum - own_radius - np.array([t.radius for t in targets]))), 2)


# 选择环节需要的全部上下文。
@dataclass
class _Context:
    candidates: _Candidates
    total: np.ndarray
    clearance: dict
    rules: object
    maneuver: Maneuver | None
    keep_index: int | None
    position: tuple
    heading: float
    now: float
    config: object
    static_ok: object
    gate: object
    gates: dict
    path: Polyline
    rejoin_limit: float
    speed: float
    start_speed: float
    kinematics: Kinematics
    prediction: object
    relative: np.ndarray
    own_radius: float
    dynamics: object
    body_velocity: tuple | None
    terminal: bool
    requirement: np.ndarray
    nominal_conflict: bool
    rollout: tuple
    risky: frozenset


# 选择：没有机动且原航线无冲突（且不违反规则）时沿原航线；已有机动时，原航线在放大净距下也无冲突且合规就恢复，
# 刚开始的机动先保持；其余情况按总代价从低到高逐个过门禁：
#   规则：直航船在紧迫危险前不机动；有合规且预测不碰撞的候选时，违反方向性规则的候选不选（规则 2(b)）；
#   三自由度可达性、静态障碍、独立安全复核（所发轨迹）。
# 候选按层放宽：合规且近期不侵入要求净距 → 近期不侵入（为此背离方向性规则须声明）→ 合规 → 只要可执行；
# 直航船在紧迫危险前始终不机动。都不行时取复核净距最大的轨迹作紧急处置。
# 返回 (下标, 决定类型, 诊断)。
def _select(ctx, nominal_lawful):
    candidates, clearance, config, flags = ctx.candidates, ctx.clearance, ctx.config, ctx.rules.flags
    checks = {"static": 0, "review": 0, "reachability": 0}
    static_cache, reach_cache = {}, {}
    info = {}
    nominal_conflict = ctx.nominal_conflict
    blocked = (flags & STAND_ON_MANEUVER) != 0
    steering = (flags & STEERING) != 0
    unsafe = clearance["collided"].reshape(len(candidates), -1).any(axis=1)
    compliant_safe = bool(np.any(~blocked & ~steering & ~unsafe))

    def lawful(k):
        return not blocked[k] and (not steering[k] or not compliant_safe)

    def static(k):
        polyline = _candidate_polyline(candidates, k, ctx.position)
        if polyline is None or ctx.static_ok is None:
            return True
        if k not in static_cache:
            if checks["static"] >= config.max_static_checks:
                return False
            checks["static"] += 1
            static_cache[k] = bool(ctx.static_ok(polyline))
        return static_cache[k]

    def gated(k):
        if ctx.gate is None:
            return True
        if k not in ctx.gates:
            if checks["review"] >= config.max_review_checks:
                return False
            checks["review"] += 1
            if k == 0:
                ctx.gates[0] = ctx.gate(None)
            else:
                maneuver = _maneuver_for(candidates, k, ctx.maneuver, ctx.position, ctx.now, ctx.heading, ctx.speed,
                                         ctx.rollout)
                ctx.gates[k] = ctx.gate(_execution(maneuver, ctx.path, ctx.position, ctx.rejoin_limit))
        return ctx.gates[k].ok

    def feasible(k):
        return static(k) and reachable(k, order) and gated(k)

    # 原航线不是要执行的新机动，不做可达性剔除（它就是本船不机动时的运动；直航船在紧迫危险前也只能这样走）。
    def reachable(k, ordering):
        if not config.reachability_enabled or ctx.dynamics is None or k == 0:
            return True
        if k not in reach_cache:
            # 第二层：从 k 起按当前顺序取若干个尚未校核的候选，一起做三自由度推演。
            batch = [j for j in ordering if j not in reach_cache]
            start = batch.index(k) if k in batch else 0
            batch = [k] + [j for j in batch[start:] if j != k][:config.reachability_candidates - 1]
            checks["reachability"] += len(batch)
            reach_cache.update(_reachability(ctx, batch))
        return reach_cache[k]

    order = [int(k) for k in np.argsort(ctx.total, kind="stable")]
    # 紧迫侵入：risk_emergency_time 秒内预测净距小于要求（让路或无责任的目标为要求净距本身，直航对象为碰撞净距）。
    near = ctx.relative <= config.risk_emergency_time
    imminent = (clearance["distance"][..., near] < ctx.requirement[None, :, None]).reshape(len(candidates), -1).any(axis=1)
    if ctx.maneuver is None and not nominal_conflict and nominal_lawful and feasible(0):
        return 0, "clear", _info(info, checks)
    if ctx.maneuver is not None and nominal_lawful:
        # 回到原航线须在期望净距放大 (1 + resume_margin) 倍后仍不冲突，避免在边界上反复进出机动；
        # 或者已经没有目标判为有风险、原航线近期也不侵入要求距离（驶过让清后不再为回航线另做一次机动）。
        clear = not np.any(clearance["distance"][0] < clearance["domain"][0] * (1.0 + config.resume_margin))
        if (clear or (not ctx.risky and not imminent[0])) and feasible(0):
            return 0, "resume", _info(info, checks)
    keep = ctx.keep_index
    if (keep is not None and ctx.now - ctx.maneuver.started < config.commit_time
            and not clearance["collided"][keep].any() and not blocked[keep] and feasible(keep)):
        return keep, "commit", _info(info, checks)
    # 依次放宽：合规且不紧迫侵入 → 不紧迫侵入（为避免紧迫侵入而背离方向性规则，规则 2(b)）→ 合规 → 只要可执行。
    # 直航船在紧迫危险前一律不机动。
    tiers = ((lambda k: lawful(k) and not imminent[k]), (lambda k: not imminent[k]), lawful, (lambda k: True))
    for level, allowed in enumerate(tiers):
        for k in order:
            if blocked[k] or not allowed(k):
                continue
            if feasible(k):
                if steering[k]:
                    info["rule_departure"] = describe(flags[k])
                if level >= 2:
                    info["rules_relaxed" if level == 3 else "intrusion_unavoidable"] = True
                if k == 0:
                    return 0, "resume" if ctx.maneuver is not None else "nominal", _info(info, checks)
                return k, "keep" if k == keep else "new", _info(info, checks)
    # 没有一个候选通过全部门禁：取已生成轨迹中复核净距最大的一个（最小风险参考），标为紧急处置并请求人工接管。
    info.update(emergency=True, takeover_request=True)
    reviewed = [(k, result) for k, result in ctx.gates.items() if result.trajectory is not None]
    if reviewed:
        k, _ = max(reviewed, key=lambda item: (-math.inf if item[1].clearance is None else item[1].clearance,
                                               -ctx.total[item[0]]))
        if k < len(candidates):
            return k, "emergency", _info(info, checks)
    return 0, "fallback", _info(info, checks)


def _info(info, checks):
    info.update(static_checks=checks["static"], review_checks=checks["review"],
                reachability_checks=checks["reachability"])
    return info


# 第二层可达性：对一批候选用三自由度模型重新推演并与目标比较；运动学推演不碰撞而三自由度推演会碰撞的判为不可达。
# 返回 {下标: 是否可达}。
def _reachability(ctx, batch):
    subset = ctx.candidates.subset(batch)
    velocity = ctx.body_velocity or (ctx.start_speed, 0.0, 0.0)
    motion = PlanarMotion(ctx.dynamics, len(batch), velocity, ctx.config.acceleration, ctx.config.deceleration)
    xs, ys, _, us = _rollout(subset, ctx.path, ctx.position, ctx.heading, ctx.speed, ctx.start_speed, ctx.config,
                             ctx.kinematics, motion=motion)
    active = _active_mask(xs, ys, us, ctx.path, ctx.kinematics) if ctx.terminal else None
    result = _clearances(xs, ys, ctx.prediction, ctx.relative, ctx.config, ctx.own_radius, active)
    collided = result["collided"].reshape(len(batch), -1).any(axis=1)
    kinematic = ctx.clearance["collided"][batch].reshape(len(batch), -1).any(axis=1)
    return {k: bool(kinematic[i] or not collided[i]) for i, k in enumerate(batch)}


# 由选中的候选得到机动：原航线返回 None，继续机动保留原对象，新机动从此刻开始。动态窗口候选另带弧线（每 2 秒一个点）：
# 给了推演轨迹 rollout = (xs, ys, 步长) 时取这条候选推演出的弧（与评价时一致），弧终点作避让点；否则按恒速圆弧近似。
def _maneuver_for(candidates, choice, maneuver, position, now, heading=0.0, speed=0.0, rollout=None):
    kind = candidates.kind[choice]
    if kind == NOMINAL:
        return None
    if kind == KEEP:
        return maneuver
    offset, factor, hold = (float(candidates.offset[choice]), float(candidates.factor[choice]),
                            float(candidates.hold[choice]))
    if not candidates.legs[choice]:
        return Maneuver(0.0, factor, hold, position, position, position, now, until=now + hold)
    waypoint = (float(candidates.ax[choice]), float(candidates.ay[choice]))
    rejoin = (float(candidates.bx[choice]), float(candidates.by[choice]))
    rate = float(candidates.arc_rate[choice])
    if math.isnan(rate):
        return Maneuver(offset, factor, hold, position, waypoint, rejoin, now)
    turn_time = float(candidates.turn_time[choice])
    if rollout is not None:
        xs, ys, step = rollout
        last = min(int(round(turn_time / step)), xs.shape[1] - 1)
        indices = [int(round(t / step)) for t in np.arange(2.0, turn_time + 1e-9, 2.0)]
        arc = tuple((float(xs[choice, i]), float(ys[choice, i])) for i in indices if 0 < i <= last)
    else:
        velocity = max(speed * factor, 0.1)
        times = np.arange(2.0, turn_time + 1e-9, 2.0)
        end = heading + rate * times
        arc = tuple((float(position[0] + velocity / rate * (math.sin(e) - math.sin(heading))),
                     float(position[1] + velocity / rate * (math.cos(heading) - math.cos(e)))) for e in end)
    return Maneuver(offset, factor, hold, position, waypoint, rejoin, now, arc=arc,
                    yaw_rate_deg=round(math.degrees(rate), 3), turn_time=turn_time)


# 机动的执行折线：船位 → 避让点（尚未到达时；动态窗口机动先经过弧线上尚未驶过的点）→ 回归点 → 回归点之后的原航线；
# 沿原航线降速时折线为空。
def _execution(maneuver, path, position, rejoin_limit):
    if maneuver.on_path:
        return Execution(None, maneuver.speed_factor)
    sb = min(path.project(maneuver.rejoin)[0], rejoin_limit, path.length)
    points = [position]
    if maneuver.phase == 0:
        if maneuver.arc:
            # 弧线上船位投影之后、尚未驶过的点（再往前看一个切换距离，免得首段过短）。
            arc = Polyline([maneuver.origin, *maneuver.arc, maneuver.waypoint])
            s, _ = arc.project(position)
            points.extend(tuple(p) for p in arc.points[arc.cumulative > s + 2.0][:-1])
        points.append(maneuver.waypoint)
    points.extend(path.suffix(sb))
    factor = maneuver.speed_factor if maneuver.phase == 0 else 1.0
    return Execution(np.asarray(points, dtype=float), factor)
