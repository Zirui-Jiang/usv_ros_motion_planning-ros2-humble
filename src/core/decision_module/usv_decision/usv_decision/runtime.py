# 与 ROS 解耦的规划工作进程：复用可通行旧路线或重搜栅格，生成 LOS 参考并验证完整船体。
"""ROS-independent planning worker and navigation freshness rules."""
from dataclasses import dataclass, replace
import math
import time
import numpy as np

from common.models import AlgorithmStatus, GridSnapshot, USVModel, VesselState
from common.collision import footprint_path_is_clear
from path_planner.path_planner_core import PathPlannerCore, path_is_clear_with_inflation_escape
from path_processor import ShortcutPathProcessor
from trajectory_planner.trajectory import Trajectory
from trajectory_planner.trajectory_planner_factory import create_trajectory_planner
from trajectory_planner.route_trajectory import RouteTrajectoryPlanner, line_carrot
from usv_navigation.configuration import C, T, section
from usv_navigation.state_rules import fresh, readiness
from .avoidance import plan_with_avoidance
from .planning_window import guide_rows, inside_window, is_beyond, planning_gate, split_at_window


def _warmup_worker():
    """Start the spawned planner process and load its module graph early."""
    return None


# 携带任务版本、目标、状态/地图快照、旧路线和参数副本，隔离回调与工作进程的数据修改。
@dataclass(frozen=True)
class PlanningRequest:
    version: int
    goal: tuple
    state: VesselState
    grid: GridSnapshot
    route: np.ndarray
    parameters: dict
    desired_speed_mps: float | None = None
    waypoints: tuple = ()  # remaining ordered (x, y, theta, speed_mps) anchors
    waypoint_radius: float = 1.5
    # 动态目标避碰输入（avoidance.AvoidanceInput：目标快照与避碰记忆）；为空时不做避碰，行为与原来相同。
    avoidance: object | None = None
    # 航路模式当前航段的起点 (x, y)：上一个航点，第一段为接受任务时的船位。给出时沿原航段走、偏了斜切回去；
    # 为空时从船位直连下一个航点（原做法）。
    leg_start: tuple | None = None


# 返回同一版本的规划状态、路线、轨迹、耗时及是否实际进行了全局搜索。
@dataclass(frozen=True)
class PlanningResponse:
    version: int
    status: AlgorithmStatus
    route: np.ndarray
    trajectory: Trajectory
    elapsed: float
    message: str = ''
    searched: bool = False
    expanded: int = 0
    # 避碰结果（avoidance.AvoidanceOutcome）；请求不带避碰输入时为空。
    avoidance: object | None = None


# 先保证地图与状态同系；路线、终点连接和 LOS 扫掠检查逐级通过后才返回可用参考。
def plan_navigation(request):
    """Runs in one spawned process; consumes only immutable/copy snapshots."""
    if request.avoidance is not None:
        # 先在抹掉运动目标的地图上照常规划（下面原流程，请求里不再带避碰输入），再由避碰层决定是否机动。
        return plan_with_avoidance(request, plan_navigation)
    if request.waypoints:
        return plan_route_navigation(request)
    begun = time.perf_counter()
    cfg = request.parameters
    route = np.empty((0, 3))
    searched, expanded = False, 0

    def result(status, trajectory=None, message=''):
        return PlanningResponse(request.version, status, route,
                                trajectory if trajectory is not None else Trajectory(),
                                time.perf_counter() - begun, message, searched, expanded)

    try:
        if request.state.frame_id != request.grid.frame_id:
            return result(AlgorithmStatus.INVALID_INPUT, message='state/map frame mismatch')
        planner_cfg = section(cfg, 'path_planner.')
        planner_cfg.update(planner_name=cfg['planner_name'], obstacle_factor=cfg['obstacle_factor'],
                           timeout=cfg['navigation.planning_timeout'],
                           max_expansions=cfg['navigation.max_expansions'])
        planner = PathPlannerCore(planner_cfg)
        deadline = begun + cfg['navigation.planning_timeout']
        margin = cfg['navigation.planning_window_margin']
        # 目标在地图快照之外：地图外与图内未观测格一样没有障碍信息，按开阔水面处理，
        # 栅格只搜到规划窗口边上的出口点，路线再直线接到真实目标。
        beyond = is_beyond(request.grid, request.goal)
        route = planner.prune(request.route, request.state)
        if beyond and len(route) and not inside_window(request.grid, route[0], margin=margin):
            # 第一个剩余路点已在窗口外时，截断只会落在船后的短段上，前方路线无从复核。
            route = np.empty((0, 3))
        threshold = 254.0 * cfg['obstacle_factor']
        # Check the vessel-to-route connection and remaining segments on the
        # latest map with the same policy that accepted the global route.
        # A legal soft descent must not become a false invalidation merely
        # because the vessel is still in its original inflated start region.
        # 复用路线前把船舶当前位置连到剩余路径，连接段也必须满足膨胀区逃逸规则。
        connected = np.vstack((request.state.pose, route)) if len(route) else route
        if beyond and len(route):
            # 远目标只复核窗口内前缀；复用时路线改为“窗口内前缀 + 窗口外剩余部分”，
            # 每拍新增的截断点随船前移，路线因此保持足够密，按最近路点修剪不会退回船后。
            # 窗口外只有直线，剩余部分就是真实目标。
            split = split_at_window(connected, request.grid, margin=margin)
            if split is None:
                route = np.empty((0, 3))
            else:
                connected = split[0]
                route = np.vstack((connected[1:], request.goal))
        if not len(route) or not path_is_clear_with_inflation_escape(
                request.grid, connected, threshold, planner.planner.unknown_is_obstacle,
                outline_map=planner.planner.outline_map,
                allow_corner_cutting=planner.planner.allow_corner_cutting):
            searched = True
            target = request.goal
            if beyond:
                # 窗口外沿船位到目标的直线走，栅格只搜到直线穿出规划窗口处的出口点。
                guide = np.array([request.state.pose[:2], request.goal[:2]], dtype=float)
                gate = planning_gate(guide, request.grid, margin=margin, threshold=threshold,
                                     unknown_is_obstacle=planner.planner.unknown_is_obstacle)
                if gate is None:
                    route = np.empty((0, 3))
                    return result(AlgorithmStatus.NO_PATH,
                                  message='goal is beyond the costmap and the planning window has no free gate')
                target, gate_index = gate
            found = planner.make_plan(request.state.pose, target, request.grid)
            expanded = found.expanded
            route = found.path
            if not found.success:
                return result(found.status, message=found.message)
            if beyond:
                route = np.vstack((route, guide_rows(guide[gate_index:], request.goal)))
        # Build a request-local model so a mission speed never mutates the
        # shared ROS parameter snapshot used by later goals.
        dynamics = section(cfg, 'dynamics.')
        if request.desired_speed_mps is not None:
            dynamics['cruising_speed'] = request.desired_speed_mps
        model = USVModel.from_mapping(dynamics)
        los_config = section(cfg, T + 'los.')
        controller_tolerance = cfg[C + 'goal_distance_tolerance']
        endpoint_offset = float(np.linalg.norm(route[-1, :2] - request.goal[:2]))
        # 若栅格终点落在真实目标盘内，按两圆盘中心偏差收缩 LOS 停止半径，确保预测停车盘被包含。
        if endpoint_offset < controller_tolerance:
            # Preserve the grid endpoint and its final approach direction.
            # By the triangle inequality, this LOS stop disk lies entirely
            # within the controller's disk around the actual requested goal.
            los_config['goal_tolerance'] = min(
                los_config['goal_tolerance'], controller_tolerance - endpoint_offset)
        else:
            # A centre outside/on the actual-goal disk cannot support a
            # positive LOS stop radius. Keep it and validate a new connection.
            # 栅格中心在真实目标盘之外时追加真实目标，并先检查新增连接线段。
            connection = np.vstack((route[-1], request.goal))
            if not path_is_clear_with_inflation_escape(
                    request.grid, connection, threshold, planner.planner.unknown_is_obstacle,
                    outline_map=planner.planner.outline_map,
                    allow_corner_cutting=planner.planner.allow_corner_cutting):
                return result(AlgorithmStatus.NO_PATH, message='goal connection failed grid collision validation')
            route = np.vstack((route, request.goal))
            los_config['goal_tolerance'] = min(los_config['goal_tolerance'], controller_tolerance)
        guidance = create_trajectory_planner(cfg[T + 'planner_name'], model, los_config)
        generated = guidance.plan(route, request.state)
        if generated.status not in (AlgorithmStatus.SUCCESS, AlgorithmStatus.GOAL_REACHED):
            return result(generated.status, message=generated.message)
        trajectory = generated.trajectory
        # The exact requested goal, not a grid-cell centre, defines completion.
        # 控制器的最终到达判断始终使用用户请求坐标，不以量化后的栅格中心代替。
        trajectory.goal = tuple(request.goal[:2])
        # A* retains its original soft-cost threshold. Local collision safety
        # checks the complete hull against lethal/unknown cell areas instead:
        # rejecting the centre at every soft inflated cost can deadlock a
        # physically clear turn, while centre-only checks miss bow collisions.
        if not footprint_path_is_clear(request.grid, trajectory.points[:, [2, 3, 4]],
                                       cfg['navigation.footprint_length'], cfg['navigation.footprint_width']):
            return result(AlgorithmStatus.NO_PATH, message='LOS swept footprint intersects lethal or unknown map cells')
        return result(generated.status, trajectory)
    except TimeoutError as error:
        return result(AlgorithmStatus.TIMEOUT, message=str(error))
    except (ValueError, TypeError, ArithmeticError) as error:
        return result(AlgorithmStatus.INVALID_INPUT, message=str(error))


# 航路模式回航线：船位在当前航段（leg_start → 第一个剩余航点 anchor）上的垂足（一行 x, y, 航段方向）与视线追踪点。
# 没给航段起点、最大切入角为 0、航段过短，或船已越过航点处的垂线（到达盘外越过，要回头找它）时为 None，从船位直连航点。
def _leg_rejoin(request, anchor, cfg):
    intercept = math.radians(cfg[T + 'los.route_intercept_angle_deg'])
    if request.leg_start is None or intercept <= 0.:
        return None
    first, end = np.asarray(request.leg_start, dtype=float)[:2], np.asarray(anchor, dtype=float)[:2]
    delta = end-first
    length = float(np.linalg.norm(delta))
    if length <= 1e-6:
        return None
    unit = delta/length
    along = float((np.asarray(request.state.pose, dtype=float)[:2]-first) @ unit)
    if along >= length:
        return None
    yaw = math.atan2(delta[1], delta[0])
    foot = np.array([*(first+max(along, 0.)*unit), yaw])
    aim = line_carrot(foot, end, request.state.pose, cfg[T + 'los.lookahead_distance'], intercept)
    return foot, np.array([*aim, yaw])


def plan_route_navigation(request):
    """Validate exact anchor connections, then predict a bounded safe prefix."""
    begun = time.perf_counter()
    route, legs, speeds = np.empty((0, 3)), [], []
    expanded, searched = 0, False
    def result(status, trajectory=None, message=''):
        return PlanningResponse(request.version, status, route,
                                trajectory if trajectory is not None else Trajectory(),
                                time.perf_counter()-begun, message, searched, expanded)
    try:
        cfg = request.parameters
        deadline = begun+cfg['navigation.planning_timeout']
        points = np.asarray(request.waypoints, dtype=float)
        model = USVModel.from_mapping(section(cfg, 'dynamics.'))
        if (points.ndim != 2 or points.shape[1] != 4 or not len(points)
                or not np.isfinite(points).all() or np.any(points[:, 3] <= 0)
                or np.any(points[:, 3] > model.velocity_max)):
            return result(AlgorithmStatus.INVALID_INPUT, message='invalid ordered waypoints')
        if request.state.frame_id != request.grid.frame_id:
            return result(AlgorithmStatus.INVALID_INPUT, message='state/map frame mismatch')
        planner_cfg = section(cfg, 'path_planner.')
        planner_cfg.update(planner_name=cfg['planner_name'], obstacle_factor=cfg['obstacle_factor'],
                           max_expansions=cfg['navigation.max_expansions'])
        guidance = RouteTrajectoryPlanner(model, section(cfg, T+'los.'), request.waypoint_radius,
                                          cfg[C+'lookahead_time'])
        start = np.asarray(request.state.pose)
        # 第一段沿原航段（上一航点 → 当前航点）走时的 (垂足, 视线追踪点)；从船位直连航点时为 None。
        rejoin = _leg_rejoin(request, points[0], cfg)
        prefix_message = ''
        threshold = 254.*cfg['obstacle_factor']
        margin = cfg['navigation.planning_window_margin']
        # 当前点之后不再按预瞄距离截断，后面的航点这次都搜索。
        # 仍用规划时间和最多 32 段挡住过长的航路；遇到地图外的航点处理完该段即停。
        for anchor in points:
            remaining = deadline-time.perf_counter()
            if remaining <= 0:
                return result(AlgorithmStatus.TIMEOUT, message='route search exceeded total planning budget')
            # Optional lookahead search must leave time to generate and check
            # a stopping reference on the already validated current prefix.
            planner_cfg['timeout'] = .7*remaining if legs else remaining
            planner = PathPlannerCore(planner_cfg)
            # 航点在地图快照之外：栅格只搜到规划窗口边上的出口点，再沿直线接到该航点，
            # 碰撞复核和直连剪枝只看窗口内；后面的航点本拍不再处理。
            beyond = is_beyond(request.grid, anchor)
            target = anchor[:3]

            def valid(candidate):
                if beyond:
                    split = split_at_window(candidate, request.grid, margin=margin)
                    if split is None:
                        return False
                    candidate = split[0]
                return path_is_clear_with_inflation_escape(
                    request.grid, candidate, threshold,
                    planner.planner.unknown_is_obstacle, outline_map=planner.planner.outline_map,
                    allow_corner_cutting=planner.planner.allow_corner_cutting, deadline=deadline)
            if not legs and rejoin is not None:
                foot, aim = rejoin
                # 沿原航段：船位经视线追踪点切回航段、再沿航段到航点（远航点只复核窗口内），通畅就不搜索；
                # 挡住了照常从船位搜索、直连航点。
                joined = (np.vstack((start, aim, anchor[:3])) if np.linalg.norm(aim[:2]-anchor[:2]) > 1e-6
                          else np.vstack((start, anchor[:3])))
                if valid(joined):
                    legs.append(np.vstack((start, anchor[:3])))
                    speeds.append(float(anchor[3]))
                    route = np.vstack(legs)
                    route[0] = foot
                    start = anchor[:3]
                    if beyond:
                        prefix_message = 'safe prefix; route continues beyond the planning window'
                        break
                    continue
                rejoin = None
            if beyond:
                guide = np.array([start[:2], anchor[:2]], dtype=float)
                gate = planning_gate(guide, request.grid, margin=margin, threshold=threshold,
                                     unknown_is_obstacle=planner.planner.unknown_is_obstacle)
                if gate is None:
                    if legs:
                        prefix_message = 'safe prefix; next mandatory anchor is beyond the planning window'
                        break
                    return result(AlgorithmStatus.NO_PATH,
                                  message='anchor is beyond the costmap and the planning window has no free gate')
                target, gate_index = gate
                tail = guide_rows(guide[gate_index:], anchor[:3])
            searched = True
            # A* 剪枝推迟到精确端点接入之后；不要先剪格中心再重采样再剪一次。
            found = planner.make_plan(start, target, request.grid,
                                      postprocess=not planner.shortcut_enabled)
            expanded += found.expanded
            if not found.success:
                if legs:
                    prefix_message = f'safe prefix; next mandatory anchor pending ({found.status.value}): {found.message}'
                    break
                return result(found.status, message=found.message)
            # Keep requested endpoints rather than cell centers. Simplify only
            # inside this leg; crossing a mandatory anchor is never an option.
            connected = np.vstack((start, found.path, tail if beyond else anchor[:3]))
            if not valid(connected):
                if legs:
                    prefix_message = 'safe prefix; next mandatory anchor connection is blocked'
                    break
                return result(AlgorithmStatus.NO_PATH, message='exact mandatory anchor connection is blocked')
            # Dijkstra/GBFS 的多点链原本就做直连简化，保留其行为；
            # 普通 A* 可显式关闭，以比较原始路径和剪枝路径。
            if planner.shortcut_enabled or cfg['planner_name'] != 'astar':
                leg = ShortcutPathProcessor(valid).process(connected, deadline=deadline)
            else:
                leg = connected
            legs.append(leg)
            speeds.append(float(anchor[3]))
            route = np.vstack(legs)
            if rejoin is not None:
                # 输出的路线（显示、避碰的弗勒内坐标）从原航段上的垂足起，不从船位起。
                route[0] = rejoin[0]
            start = anchor[:3]
            if beyond:
                prefix_message = 'safe prefix; route continues beyond the planning window'
                break
            if len(legs) >= 32:
                break
        generated = guidance.plan(legs, speeds, request.state,
                                  goal=tuple(points[-1, :2]) if len(points) == 1 else None,
                                  deadline=deadline, line_start=None if rejoin is None else rejoin[0][:2])
        if generated.status != AlgorithmStatus.SUCCESS:
            return result(generated.status, message=generated.message)
        if not footprint_path_is_clear(request.grid, generated.trajectory.points[:, [2, 3, 4]],
                                       cfg['navigation.footprint_length'], cfg['navigation.footprint_width']):
            return result(AlgorithmStatus.NO_PATH, message='route swept footprint intersects lethal or unknown map cells')
        if time.perf_counter() >= deadline:
            return result(AlgorithmStatus.TIMEOUT, message='route validation exceeded total planning budget')
        return result(AlgorithmStatus.SUCCESS, generated.trajectory, prefix_message)
    except TimeoutError as error:
        return result(AlgorithmStatus.TIMEOUT, message=str(error))
    except (ValueError, TypeError, ArithmeticError) as error:
        return result(AlgorithmStatus.INVALID_INPUT, message=str(error))


# 最多一个执行中任务和一个可替换待处理快照，避免规划积压成无界历史队列。
class LatestPlanWorker:
    """One executing job and one replaceable pending snapshot, no unbounded queue."""
    def __init__(self, executor=None):
        if executor is None:
            import multiprocessing
            from concurrent.futures import ProcessPoolExecutor
            executor = ProcessPoolExecutor(1, mp_context=multiprocessing.get_context('spawn'))
            self._warmup_future = executor.submit(_warmup_worker)
            self._warmup_future.result()
        else:
            self._warmup_future = None
        self.executor = executor
        self.future = None
        self.pending = None
        self.replaced = 0

    # 新请求覆盖尚未开始的旧请求，并记录替换次数。
    def offer(self, request):
        if self.pending is not None:
            self.replaced += 1
        self.pending = request
        self._start()

    def _start(self):
        if self.future is None and self.pending is not None:
            request, self.pending = self.pending, None
            self.future = self.executor.submit(plan_navigation, request)

    # 只读取已完成结果；同版本新请求继承已找到路线，但仍用其最新地图重新校验。
    def poll(self):
        if self.future is None or not self.future.done():
            return None
        future, self.future = self.future, None
        try:
            result = future.result()
            # A request queued while the first global search is running still
            # contains an empty route. Carry the completed route into that
            # request before dispatch, otherwise process startup causes a
            # second search from a different cell as soon as the boat moves.
            # Keep the latest state, map and parameters: plan_navigation will
            # revalidate this route against that map before reusing it.
            if self.pending is not None and self.pending.version == result.version:
                updates = {}
                if result.status in (AlgorithmStatus.SUCCESS, AlgorithmStatus.GOAL_REACHED):
                    updates['route'] = result.route.copy()
                # 排队中的请求是在本结果之前生成的，带的是旧避碰记忆；换成刚算出的记忆，避免下一拍按旧机动重新判断。
                if result.avoidance is not None and self.pending.avoidance is not None:
                    updates['avoidance'] = replace(self.pending.avoidance, memory=result.avoidance.memory)
                if updates:
                    self.pending = replace(self.pending, **updates)
            return result
        finally:
            self._start()

    # 丢弃等待请求并尝试取消未运行 Future；运行中结果由上层版本号过滤。
    def invalidate(self):
        self.pending = None
        if self.future is not None and self.future.cancel():
            self.future = None

    # 清除待处理工作并等待执行器安全结束。
    def close(self):
        self.invalidate()
        if self._warmup_future is not None:
            self._warmup_future.cancel()
        self.executor.shutdown(wait=True, cancel_futures=True)
