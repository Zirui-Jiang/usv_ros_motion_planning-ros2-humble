# 规划进程里的避碰环节：抹掉代价地图中的运动目标后照常规划原航线，再由战术避碰层决定是否机动；
# 机动时用普通 LOS 沿“船位 → 避让点 → 回归点 → 原航线”生成轨迹，同样做整船扫掠检查。
"""Planning-worker glue between the nominal planner and tactical avoidance.

The nominal planner (A*/LOS or the ordered-route planner) runs unchanged on a
costmap snapshot from which moving targets were removed. The tactical layer
then compares the nominal motion with the predicted targets. When it chooses
a manoeuvre the reference trajectory comes from the ordinary LOS planner along
the manoeuvre polyline; the cached global route is left unchanged so normal
planning resumes once the targets are past and clear.
"""
from dataclasses import dataclass, field, replace
import math
import time

import numpy as np

from collision_avoidance import (AvoidanceConfig, GateResult, Kinematics, Memory, PlanarModel, decide,
                                 mask_moving_targets, predict, review_trajectory, select_targets)
from collision_avoidance.config import DEFAULTS as AVOIDANCE_DEFAULTS
from collision_avoidance.geometry import Polyline
from common.collision import footprint_path_is_clear
from common.models import AlgorithmStatus, USVModel
from path_planner.path_planner_core import PathPlannerCore, path_is_clear_with_inflation_escape
from trajectory_planner.los_trajectory_planner import LosTrajectoryPlanner
from trajectory_planner.trajectory import Trajectory
from usv_navigation.configuration import C, T, section
from .guide import covers, guide_is_clear
from .planning_window import split_at_window

PREFIX = "collision_avoidance."


# 随规划请求送进工作进程的避碰输入：目标快照与上一拍留下的避碰记忆。
@dataclass(frozen=True)
class AvoidanceInput:
    targets: tuple = ()
    memory: Memory = field(default_factory=Memory)


# 工作进程返回的避碰结果：新的记忆、诊断、正在执行的机动折线（供横向环和显示），以及所发轨迹在其时域内离目标的最小净距（米）。
@dataclass(frozen=True)
class AvoidanceOutcome:
    memory: Memory
    diagnostics: dict
    polyline: np.ndarray | None = None
    clearance: float | None = None


# 从完整参数快照取出避碰参数。
def avoidance_config(parameters):
    return AvoidanceConfig.from_mapping(section(parameters, PREFIX))


# 可以在线改的避碰参数（不带前缀），即 LaDDS 0093 规划参数控制的那几项：总开关、能见度不良、按海上规则避让、
# 要求净距、理想通过富余系数、出手时机门、目标关注范围、目标数据有效期、TCPA 门、DCPA 门、让清后再直行时长、切回原航线角。
ONLINE_PARAMETERS = ("enabled", "restricted_visibility", "colregs_enabled", "safety_distance", "sda_maneuver_margin",
                     "dwa_action_lead", "consider_range", "target_timeout", "encounter_tcpa", "encounter_dcpa_factor",
                     "dwa_pass_margin_time", "dwa_return_angle_deg")


# 当前生效的在线可改参数（不带前缀）。
def online_parameters(parameters):
    return {key: parameters[PREFIX + key] for key in ONLINE_PARAMETERS}


# 在完整参数快照 parameters 上应用一组在线改动 changes（键不带前缀），返回新的完整快照。只认 ONLINE_PARAMETERS；
# 开关须是布尔，其余须是有限数（一律存成浮点）；整组合起来还要能构成合法的避碰参数（如要求净距大于碰撞净距），否则抛 ValueError。
def apply_online_parameters(parameters, changes):
    unknown = sorted(set(changes) - set(ONLINE_PARAMETERS))
    if unknown:
        raise ValueError(f"collision avoidance parameters not adjustable online: {unknown}")
    candidate = dict(parameters)
    for key, value in changes.items():
        if isinstance(AVOIDANCE_DEFAULTS[key], bool):
            if type(value) is not bool:
                raise ValueError(f"{key} must be a bool")
        elif isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f"{key} must be a finite number")
        else:
            value = float(value)
        candidate[PREFIX + key] = value
    avoidance_config(candidate)
    return candidate


# 船体外接圆半径（米）：船体矩形半对角线。
def own_radius(parameters):
    return 0.5 * math.hypot(parameters["navigation.footprint_length"], parameters["navigation.footprint_width"])


# 轨迹在其时域内与各目标（匀速外推）外接圆之间的最小净距，米；没有目标或轨迹为空时为 None。
def trajectory_clearance(trajectory, targets, radius):
    if trajectory is None or trajectory.empty() or not targets:
        return None
    points = trajectory.points
    tx, ty = predict(targets, trajectory.stamp + points[:, 0])
    radii = np.array([t.radius for t in targets])[:, None]
    distance = np.hypot(points[None, :, 2] - tx, points[None, :, 3] - ty) - radius - radii
    return float(distance.min())


# 规划用的折线行 (x, y, yaw)：每个点的艏向取指向下一个点的方向，末点沿用上一段方向。
def _rows(points):
    points = np.asarray(points, dtype=float)
    delta = np.diff(points, axis=0)
    headings = np.arctan2(delta[:, 1], delta[:, 0]) if len(delta) else np.zeros(0)
    headings = np.r_[headings, headings[-1] if len(headings) else 0.0]
    return np.column_stack((points, headings))


# 候选折线的静态复核：窗口内按全局规划同一规则（含起点膨胀区逃逸）检查细格，窗口外有粗格图时按粗格检查。
def _static_checker(grid, guide_grid, parameters):
    planner_cfg = section(parameters, "path_planner.")
    planner_cfg.update(planner_name=parameters["planner_name"], obstacle_factor=parameters["obstacle_factor"])
    if parameters["planner_name"] == "hybrid_astar":
        planner_cfg.update(footprint_length=parameters["navigation.footprint_length"],
                           footprint_width=parameters["navigation.footprint_width"])
    planner = PathPlannerCore(planner_cfg).planner
    threshold = 254.0 * parameters["obstacle_factor"]
    margin = parameters["navigation.planning_window_margin"]

    def static_ok(points):
        rows = _rows(points)
        split = split_at_window(rows, grid, margin=margin)
        if split is None:
            return False
        prefix, rest = split
        if not path_is_clear_with_inflation_escape(
                grid, prefix, threshold, planner.unknown_is_obstacle, outline_map=planner.outline_map,
                allow_corner_cutting=planner.allow_corner_cutting):
            return False
        if len(rest) and guide_grid is not None and all(covers(guide_grid, p) for p in rest[[0, -1]]):
            return guide_is_clear(guide_grid, rest, threshold)
        return True

    return static_ok


# 按机动折线生成参考轨迹：航速为原航速乘系数，LOS 参数与普通规划相同；终点语义与普通规划一致；扫掠不通过返回 None。
def _maneuver_trajectory(request, execution, speed, goal):
    cfg = request.parameters
    dynamics = section(cfg, "dynamics.")
    dynamics["cruising_speed"] = min(speed * execution.speed_factor, dynamics["velocity_max"])
    model = USVModel.from_mapping(dynamics)
    los_config = section(cfg, T + "los.")
    tolerance = cfg[C + cfg[C + "controller_name"] + "_controller.goal_distance_tolerance"]
    if goal is not None:
        los_config["goal_tolerance"] = min(los_config["goal_tolerance"], tolerance)
    generated = LosTrajectoryPlanner(model, los_config).plan(_rows(execution.points), request.state)
    if generated.status != AlgorithmStatus.SUCCESS or generated.trajectory.empty():
        return None, f"maneuver LOS failed: {generated.status.value} {generated.message}".strip()
    trajectory = generated.trajectory
    trajectory = Trajectory(trajectory.points, trajectory.stamp, trajectory.frame_id, goal)
    if not footprint_path_is_clear(request.grid, trajectory.points[:, [2, 3, 4]],
                                   cfg["navigation.footprint_length"], cfg["navigation.footprint_width"]):
        return None, "maneuver swept footprint intersects lethal or unknown map cells"
    return trajectory, ""


# 原航线（N×2，首点为船位）：已验证的路线接在船位后面；路线为空时直接连到目标。
def _nominal_path(request, route):
    start = np.array([[request.state.x, request.state.y]], dtype=float)
    route = np.asarray(route, dtype=float)
    if route.ndim == 2 and len(route):
        return np.vstack((start, route[:, :2]))
    return np.vstack((start, np.asarray(request.goal, dtype=float)[None, :2]))


# 避碰包装：nominal_planner(request) 是不带避碰的原规划函数。避碰环节自身的任何异常都不影响原规划：
# 输入或参数异常时照常规划（不抹地图），决策或机动轨迹出错时用原航线结果，并在诊断里记下错误。
def plan_with_avoidance(request, nominal_planner):
    """Plan the nominal route on a masked map, then apply tactical avoidance."""
    begun = time.perf_counter()
    memory = request.avoidance.memory if request.avoidance is not None else Memory()
    try:
        config = avoidance_config(request.parameters)
        state = request.state
        targets = select_targets(request.avoidance.targets if request.avoidance is not None else (),
                                 (state.x, state.y), state.stamp, timeout=config.target_timeout,
                                 consider_range=config.consider_range, limit=config.max_targets)
        grid = mask_moving_targets(request.grid, targets, request.grid.stamp, margin=config.mask_margin,
                                   static_speed=config.static_speed)
    except Exception as error:  # noqa: BLE001 - 避碰输入异常不能中断导航
        nominal = nominal_planner(replace(request, avoidance=None))
        return replace(nominal, avoidance=AvoidanceOutcome(
            replace(memory, maneuver=None), dict(decision="error", error=f"avoidance input: {error!r}")))
    masked = replace(request, grid=grid, avoidance=None)
    nominal = nominal_planner(masked)
    if nominal.status != AlgorithmStatus.SUCCESS or nominal.trajectory.empty():
        outcome = AvoidanceOutcome(memory, dict(decision="skipped", targets=len(targets),
                                                reason=f"nominal planning {nominal.status.value}"))
        return replace(nominal, avoidance=outcome)
    try:
        return _apply_avoidance(request, masked, nominal, config, targets, memory, begun)
    except Exception as error:  # noqa: BLE001 - 避碰决策异常时沿原航线，不中断导航
        return replace(nominal, avoidance=AvoidanceOutcome(
            replace(memory, maneuver=None), dict(decision="error", error=f"avoidance decision: {error!r}")),
            elapsed=time.perf_counter() - begun)


# 三自由度模型（第二层可达性校核）：船模参数不能构成有效模型时为 None，不做这一层。
def _planar_model(parameters, config):
    try:
        return PlanarModel.from_model(USVModel.from_mapping(section(parameters, "dynamics.")),
                                      config.reachability_thrust_limit)
    except (ValueError, np.linalg.LinAlgError):
        return None


# 独立安全复核门禁：execution 为 None 时复核原规划的轨迹，否则先按机动折线生成轨迹（含扫掠检查）再复核。
def _gate(masked, nominal, path, speed, goal, targets, config, radius, limits):
    def gate(execution):
        if execution is None:
            trajectory = nominal.trajectory
        else:
            if execution.points is None:
                # 沿原航线降速：原路线不变，按降低后的航速重新生成轨迹。
                execution = replace(execution, points=path)
            trajectory, error = _maneuver_trajectory(masked, execution, speed, goal)
            if trajectory is None:
                return GateResult(False, None, (error,))
        review = review_trajectory(trajectory.points, trajectory.stamp, targets, config, radius, limits)
        return GateResult(review.passed, trajectory, review.failures, review.clearance, dict(terminal=review.terminal))
    return gate


# 在已规划好的原航线（nominal）之上做避碰决定，必要时换成机动轨迹。每个要发布的轨迹都先过独立安全复核；
# 全部候选都不通过时决策层给出最小风险参考并标记紧急处置。
def _apply_avoidance(request, masked, nominal, config, targets, memory, begun):
    cfg, state, grid = request.parameters, request.state, masked.grid
    radius = own_radius(cfg)
    route_mode = bool(request.waypoints)
    if route_mode:
        speed = float(request.waypoints[0][3])
        goal = tuple(np.asarray(request.waypoints[-1], dtype=float)[:2]) if len(request.waypoints) == 1 else None
    else:
        speed = (float(request.desired_speed_mps) if request.desired_speed_mps is not None
                 else float(cfg["dynamics.cruising_speed"]))
        goal = tuple(np.asarray(request.goal, dtype=float)[:2])
    path = _nominal_path(request, nominal.route)
    rejoin_limit = math.inf
    if route_mode:
        # 回归点不越过下一个必经航点，否则船会跳过它的到达盘、事后再折回去。
        rejoin_limit = Polyline(path).project(np.asarray(request.waypoints[0], dtype=float)[:2])[0]
    kinematics = Kinematics(yaw_rate_max=cfg[T + "los.yaw_rate_max"], kp_yaw=cfg[T + "los.kp_yaw"],
                            switch_distance=cfg[T + "los.switch_dist"], goal_tolerance=cfg[T + "los.goal_tolerance"])
    # 复核用的目标与决策层看到的一致：本拍目标加上记忆里尚未过期的快照（漏检一两帧的目标）。
    reviewed = select_targets(tuple(targets) + tuple(memory.tracks), (state.x, state.y), state.stamp,
                              timeout=config.target_timeout, consider_range=config.consider_range,
                              limit=config.max_targets)
    limits = (float(cfg["dynamics.velocity_max"]), float(cfg[T + "los.yaw_rate_max"]))
    gate = _gate(masked, nominal, path, speed, goal, reviewed, config, radius, limits)
    decision = decide((state.x, state.y), state.psi, math.hypot(state.u, state.v), state.stamp, path, speed,
                      targets, memory, config, own_radius=radius, kinematics=kinematics,
                      static_ok=_static_checker(grid, request.guide_grid, cfg), rejoin_limit=rejoin_limit,
                      gate=gate, dynamics=_planar_model(cfg, config) if config.reachability_enabled else None,
                      body_velocity=(state.u, state.v, state.r),
                      terminal=goal is not None and math.hypot(path[-1, 0] - goal[0], path[-1, 1] - goal[1]) < 1.0)
    diagnostics = dict(decision.diagnostics)
    trajectory, message, polyline, new_memory = nominal.trajectory, nominal.message, None, decision.memory
    gated = decision.gated
    if decision.execution is not None:
        if gated is not None and gated.trajectory is not None:
            trajectory = gated.trajectory
            polyline = None if decision.execution.points is None else np.asarray(decision.execution.points, float)
            label = diagnostics.get("maneuver", {}).get("label", "maneuver")
            message = f"collision avoidance: {label}"
        else:
            # 选中的机动没有生成出轨迹（不应发生：门禁只放行有轨迹的候选）：这一拍沿原航线，不记下这个新机动。
            diagnostics.update(execution_error="no gated trajectory", active=False)
            previous = decision.memory.maneuver if diagnostics.get("decision") in ("keep", "commit") else None
            new_memory = replace(decision.memory, maneuver=previous)
    elif "review" not in diagnostics and diagnostics.get("decision") == "fallback":
        # 没有任何候选通过门禁、也没有复核过原航线：补做一次复核，结果随状态上报。
        result = gate(None)
        diagnostics["review"] = dict(passed=bool(result.ok), failures=list(result.failures),
                                     clearance=None if result.clearance is None else round(result.clearance, 2))
    if diagnostics.get("emergency"):
        message = f"collision avoidance EMERGENCY ({diagnostics.get('decision')}): takeover requested"
    clearance = trajectory_clearance(trajectory, targets, radius)
    diagnostics["trajectory_clearance"] = None if clearance is None else round(clearance, 2)
    outcome = AvoidanceOutcome(new_memory, diagnostics, polyline, clearance)
    return replace(nominal, trajectory=trajectory, message=message, avoidance=outcome,
                   elapsed=time.perf_counter() - begun)
