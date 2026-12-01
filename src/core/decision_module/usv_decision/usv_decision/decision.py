# 普通导航决策节点拥有目标任务和规划生命周期，发布路径/轨迹参考并依据控制报告确认停止与到达。
"""Ordinary mission ownership and planning, independent of motion control."""
from collections import OrderedDict
from dataclasses import dataclass
import json
import math
import time
import numpy as np
import yaml
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.task import Future
from geometry_msgs.msg import Pose, PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import TransformException
from collision_avoidance import Memory, Target, mask_moving_targets
from common.models import AlgorithmStatus
from common.collision import footprint_path_is_clear
from common.math_helper import translation_polyline, wrap_angle
from common.visualizer import make_path
from usv_navigation_interfaces.msg import NavigationReference, ControlReport, TrackedTargetArray
from usv_navigation_interfaces.srv import (AvoidanceParameters, NavigateTo, NavigateRoute, StopNavigation, Berth,
                                           TrackTarget)
from usv_navigation.configuration import DEFAULTS, HOT_PARAMETERS, C, T, validate_update
from trajectory_planner.trajectory import restart_trajectory_clock
from trajectory_planner.route_trajectory import ROUTE_BRAKE_LIMIT, corner_speed
from .guard import (GUARD_HOLD, GUARD_MODES, GUARD_ORBIT, ORBIT_LAPS, GuardTask, entry_angle, orbit_point_count,
                    orbit_points)
from .avoidance import (ONLINE_PARAMETERS, PREFIX as AVOIDANCE_PREFIX, AvoidanceInput, AvoidanceOutcome,
                        apply_online_parameters, avoidance_config, online_parameters)
from .guide import build_guide_grid
from .runtime import LatestPlanWorker, PlanningRequest
from .route_progress import RouteLoop, RouteProgress
from .schedule import RouteSchedule
from .tracking import TrackSettings, TrackTask
from usv_navigation.state_rules import fresh
from usv_navigation.protocol import set_message_trajectory, route_window, PEER_TIMEOUT
from usv_navigation.ros_support import NavigationInputs, seconds, yaw
from usv_navigation.node_runner import run_node


# 平移扫掠检查时船体每侧额外留的余量，米；与航控逐拍筛查（clear_control）的默认余量一致。
TRANSLATION_SWEEP_MARGIN = .1
# 代价地图切到细格后，连续收到这么多张同一分辨率的地图才用它做平移前检查：刚重建的地图可能还没画上障碍。
STABLE_MAP_COUNT = 3
# 靠泊航渡段按单航点航路规划时用的航点半径，米（Berth 服务不带这一项）；与单航段联调配置一致。
# 只有一个航点时它不决定到点，到点仍按航控的终点判定；它只影响轨迹在路径拐角处的限速。
APPROACH_WAYPOINT_RADIUS = 1.5
# 目标跟踪：目标没报船长船宽时，算最小跟踪距离用的目标外接圆半径不超过这么多米（报文里的半径可能是威胁半径，不是船体大小）。
UNKNOWN_HULL_RADIUS = 10.
# 只供目标跟踪用的目标话题（本船命名空间下）；避碰用的目标话题由 collision_avoidance.targets_topic 给出，跟踪两路都看。
TRACK_TARGETS_TOPIC = 'perception/track_targets'


# 一次靠离泊任务：operation 为 BERTH 或 UNBERTH；berth 为泊位 (x, y, yaw)，approach 为泊前点/离泊点 (x, y)，
# 都在本节点 map 坐标系下。靠泊的 yaw 是靠好时的艏向；离泊的 yaw 是到离泊点后要转到的艏向，平移本身保持船开始平移时的
# 艏向 hold_yaw（船还靠在泊位里，不先转艏）。阶段依次为 APPROACH（只有靠泊有：按单航点航路去泊前点）、PREPARE（零推力等
# 细代价地图并做平移前检查）、TRANSLATE（矢量平移）；离泊到点后还要转艏时 turning 置位，再经 PREPARE 进入 TURN（在离泊点原地转艏）。
@dataclass
class BerthTask:
    operation: str
    berth: tuple
    approach: tuple
    phase: str
    hold_yaw: float = 0.
    turning: bool = False

    # 平移折线和保持的艏向：靠泊是 泊前点 → 泊位；离泊是 → 离泊点，转艏段只有离泊点一个点、艏向换成 berth 的 yaw。
    @property
    def translation(self):
        if self.operation == 'BERTH':
            return (self.approach, self.berth[:2]), self.berth[2]
        return (self.approach,), self.berth[2] if self.turning else self.hold_yaw


# 保留外部节点名 usv_simulation；后台规划进程与控制执行分离，ROS 回调只投递和验收快照。
class DecisionNode(NavigationInputs):
    def __init__(self):
        # The external node and parameter-service names remain compatible.
        super().__init__('usv_simulation', role='decision')
        self.worker = LatestPlanWorker()
        self.version = self.task_id = self.sequence = 0
        self.goal = self.trajectory = None
        self.motion_mode = 'NAVIGATE'
        self.guard_on_arrival = self.guard_heading_enabled = False
        self.guard_heading = 0.
        # 绕圆值守、随漂值守的任务（guard_mode 1、2）；定点保持和普通航路为 None。
        self.guard = None
        # 目标跟踪任务（TrackTarget 服务）；其余任务为 None。
        self.track = None
        self.track_settings = TrackSettings(
            time_constant=self.config['navigation.track_time_constant'],
            min_speed=self.config['navigation.track_min_speed'],
            lead_time=self.config['navigation.track_lead_time'], lead_min=self.config['navigation.track_lead_min'],
            hold_radius=self.config['navigation.track_hold_radius'],
            direction_time=self.config['navigation.track_direction_time'],
            static_speed=self.config['collision_avoidance.static_speed'],
            brake=min(-self.model.acceleration_min, ROUTE_BRAKE_LIMIT))
        self.route_progress = None
        # 循环寻迹的记录（RouteLoop）；航路只走一遍时为 None。
        self.loop = None
        self.route_summary = {}
        # 时间航渡的时刻表（普通航路为 None）和下一个限时点的预计滞后（秒，正为晚到）。
        self.schedule = None
        self.schedule_lag = None
        # 靠离泊任务及其平移折线（N×2，末点为平移终点）；普通导航时都为 None。
        self.berth_task = None
        self.translation_path = None
        # 向感知请求的代价地图档位：route 为航路用的原配置，berth 为靠离泊用的细格。_prepare_started 是进入 PREPARE 的时刻。
        self.costmap_profile = 'route'
        self._prepare_started = None
        # 最近一张地图的分辨率，以及连续收到同一分辨率的张数。
        self._map_resolution = None
        self._map_resolution_count = 0
        self._terminal_reference_sequence = None
        self.request_id = ''
        self.accepted_task_id = 0
        self.desired_speed_mps = self.model.cruising_speed
        # Keep a bounded in-process replay window. Idempotency intentionally
        # does not survive a process restart or eviction of very old tasks.
        self._accepted_requests = OrderedDict()
        # Stop fences must not expire while a delayed service request may exist.
        # Like the other task identities, these are scoped to this process session.
        self._superseded_requests = set()
        self._stop_requests = {}
        self.route = np.empty((0, 3))
        # 全局搜索按需触发；已验收的剩余航路变化及时显示，相同路线去重。
        self._published_global_path = np.empty((0, 3))
        self.mode, self.reason = 'IDLE', ''
        self.controller_name = self.config[C + 'controller_name']
        self.last_clock = self.now_seconds()
        self.last_status_wall = 0.
        self.control_report = None
        self.control_report_wall = float('-inf')
        self.cancel_waiters = []
        self.path_pub = self.create_publisher(
            Path, 'global_path', QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                          durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.trajectory_pub = self.create_publisher(Path, 'local_trajectory', 1)
        self.status_pub = self.create_publisher(String, 'navigation_status', 10)
        self.reference_pub = self.create_publisher(NavigationReference, 'navigation/reference', 10)
        # 锁存发布：感知晚启动也能拿到当前档位；决策重启后首先发 route，把上次任务留下的细格恢复成航路配置。
        self.profile_pub = self.create_publisher(
            String, 'navigation/costmap_profile', QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                                             durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.profile_pub.publish(String(data=self.costmap_profile))
        self.create_subscription(PoseStamped, 'goal', self._on_goal, 1)
        self.create_subscription(ControlReport, 'navigation/control_report', self._on_control_report, 10)
        # 已知地图（远距离规划第二阶段）：订阅不可通行栅格，降采样成粗格图随规划请求下发；话题留空则不订阅，
        # 窗口外仍按第一阶段走直线。
        self.guide_grid = None
        if self.config['navigation.chart_topic']:
            self.create_subscription(
                OccupancyGrid, self.config['navigation.chart_topic'], self._on_chart,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # 动态目标避碰：最近一份目标快照、跨规划周期的避碰记忆（当前机动与会遇局面）和最近一次结果。
        # 目标列表一直订阅（目标跟踪也要用）；避碰关闭时只是不拿它做避碰。
        # avoidance_overrides 是在线改过的避碰参数（navigation/avoidance_parameters，LaDDS 0093），只进规划，
        # 不进发给航控的参数快照（航控按启动配置校验快照，避碰参数它用不到）；决策重启后回到启动配置。
        self.avoidance_overrides = {}
        self.avoidance = avoidance_config(self.config)
        self.targets = ()
        # 各目标报的艏向（没报的不在里面）和船体外接圆半径，目标跟踪用。
        self.target_headings = {}
        self.target_hulls = {}
        # 只供目标跟踪用的第二路目标列表（perception/track_targets，格式相同）：上面的目标不参与避碰。
        # LaDDS 联调把 0141 目标发到这一路，跟踪能用，又不改变原来“0141 只当代价地图障碍”的行为。
        self.track_feed = ((), {}, {})
        self.avoidance_memory = Memory()
        self.avoidance_status = {}
        self.avoidance_polyline = None
        self.avoidance_path_pub = self.create_publisher(Path, 'avoidance_path', 1)
        # 目标跟踪的阵位（位置加目标船头方向），只供显示。
        self.station_pub = self.create_publisher(PoseStamped, 'track_station', 1)
        self.create_subscription(TrackedTargetArray, self.avoidance.targets_topic, self._on_targets,
                                 QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(TrackedTargetArray, TRACK_TARGETS_TOPIC, self._on_track_targets,
                                 QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.service_group = ReentrantCallbackGroup()
        self.create_service(NavigateTo, 'navigation/navigate_to', self._navigate,
                            callback_group=self.service_group)
        self.create_service(NavigateRoute, 'navigation/navigate_route', self._navigate_route,
                            callback_group=self.service_group)
        self.create_service(Trigger, 'cancel_navigation', self._cancel, callback_group=self.service_group)
        self.create_service(StopNavigation, 'navigation/stop', self._stop,
                            callback_group=self.service_group)
        self.create_service(Berth, 'navigation/berth', self._berth, callback_group=self.service_group)
        self.create_service(TrackTarget, 'navigation/track_target', self._track_target,
                            callback_group=self.service_group)
        self.create_service(AvoidanceParameters, 'navigation/avoidance_parameters', self._avoidance_parameters,
                            callback_group=self.service_group)
        self.create_service(Trigger, 'export_parameters', self._export)
        self.create_timer(1. / self.config['navigation.planning_frequency'], self._planning)
        self.create_timer(1. / self.config[C + 'control_frequency'], self._tick, clock=self.steady_clock)

    # 收到已知地图后建粗格图：坐标系须与导航地图一致、原点不旋转；膨胀距离为船体半对角线加安全距离。
    def _on_chart(self, message):
        try:
            info = message.info
            if message.header.frame_id != self.frame:
                raise ValueError('chart frame mismatch')
            if abs(yaw(info.origin.orientation)) > 1e-8:
                raise ValueError('rotated chart origins are unsupported')
            data = np.asarray(message.data, dtype=np.int8).reshape(info.height, info.width)
            half_diagonal = .5 * math.hypot(self.config['navigation.footprint_length'],
                                            self.config['navigation.footprint_width'])
            self.guide_grid = build_guide_grid(
                data, info.resolution, info.origin.position.x, info.origin.position.y,
                guide_resolution=self.config['navigation.guide_resolution'],
                clearance=half_diagonal + self.config['navigation.guide_clearance'],
                threshold=254. * self.config['obstacle_factor'], frame_id=self.frame,
                stamp=seconds(message.header.stamp))
            self.counters['chart_updates'] += 1
            self.get_logger().info(
                f'Known map {info.width}x{info.height} at {info.resolution:g} m -> guide grid '
                f'{self.guide_grid.width}x{self.guide_grid.height} at {self.guide_grid.resolution:g} m')
        except (ValueError, TypeError) as error:
            self.counters['invalid_chart'] += 1
            self.reason = str(error)

    # 收到目标快照：坐标系须是本船 map；每条消息替换上一份完整快照，测量时刻取 header.stamp。
    def _on_targets(self, message):
        try:
            self.targets, self.target_headings, self.target_hulls = self._parse_targets(message)
            self.counters['target_updates'] += 1
        except (ValueError, TypeError) as error:
            self.counters['invalid_targets'] += 1
            self.reason = str(error)

    # 只供目标跟踪用的那一路目标快照，校验和格式与避碰那一路相同。
    def _on_track_targets(self, message):
        try:
            self.track_feed = self._parse_targets(message)
            self.counters['track_target_updates'] += 1
        except (ValueError, TypeError) as error:
            self.counters['invalid_targets'] += 1
            self.reason = str(error)

    # 目标快照换成 (目标元组, 各目标报的艏向, 各目标的船体外接圆半径)。
    def _parse_targets(self, message):
        if message.header.frame_id != self.frame:
            raise ValueError('target frame mismatch')
        stamp = seconds(message.header.stamp)
        targets, headings, hulls = [], {}, {}
        for item in message.targets:
            hull = .5 * math.hypot(item.length, item.width)
            radius = max(float(item.radius), hull)
            targets.append(Target(item.id or '?', float(item.x), float(item.y), float(item.vx), float(item.vy),
                                  radius, stamp, item.source, item.category.strip().lower()))
            hulls[targets[-1].id] = hull if item.length > 0. else min(radius, UNKNOWN_HULL_RADIUS)
            if item.heading_known and math.isfinite(item.heading):
                headings[targets[-1].id] = float(item.heading)
        return tuple(targets), headings, hulls

    # 按编号在两路目标列表里找目标，取测量时刻新的那一份；返回 (目标, 报的艏向或 None, 船体外接圆半径)，找不到为 None。
    def _tracked_target(self, target_id):
        found = None
        for targets, headings, hulls in ((self.targets, self.target_headings, self.target_hulls), self.track_feed):
            for target in targets:
                if target.id == target_id and (found is None or target.stamp > found[0].stamp):
                    found = (target, headings.get(target_id), hulls.get(target_id, UNKNOWN_HULL_RADIUS))
        return found

    # 两路目标列表里现有的全部编号（拒绝跟踪请求时写进原因，方便核对批号）。
    def _known_target_ids(self):
        return sorted({t.id for t in self.targets} | {t.id for t in self.track_feed[0]})

    # 未过期的目标（相对当前时钟，超过 target_timeout 的整份快照作废）。
    def _fresh_targets(self, now):
        if not self.avoidance.enabled:
            return ()
        return tuple(t for t in self.targets if fresh(t.stamp, now, self.avoidance.target_timeout))

    # 规划请求里的避碰输入：没有新鲜目标、也没有正在进行的机动和会遇记录时不带（规划与原来完全一样）。
    def _avoidance_input(self, now):
        targets = self._fresh_targets(now)
        if self.track is not None:
            # 被跟踪的目标不是要避让的船：靠阵位和航速调节与它保持距离，不交给避碰层。
            targets = tuple(t for t in targets if t.id != self.track.target_id)
        memory = self.avoidance_memory
        if not targets and memory.maneuver is None and not memory.encounters:
            return None
        return AvoidanceInput(targets, memory)

    # 用于验收与地图复检的代价地图：抹掉运动目标此刻的痕迹，与规划进程看到的一致。
    def _checking_grid(self):
        targets = self._fresh_targets(self.now_seconds())
        if not targets or self.grid is None:
            return self._track_masked(self.grid)
        return self._track_masked(mask_moving_targets(
            self.grid, targets, self.grid.stamp, margin=self.avoidance.mask_margin,
            static_speed=self.avoidance.static_speed))

    # 目标跟踪时从地图里抹掉被跟踪目标此刻的痕迹（它在走时）：阵位航线可能穿过它现在的位置，
    # 等本船到那里它早已走开；静止的目标留在地图里当普通障碍。避碰关闭时也要抹。
    def _track_masked(self, grid):
        if self.track is None or grid is None:
            return grid
        found = self._tracked_target(self.track.target_id)
        tracked = () if found is None else (found[0],)
        return mask_moving_targets(grid, tracked, grid.stamp, margin=self.avoidance.mask_margin,
                                   static_speed=self.avoidance.static_speed)

    # 吸收规划结果里的避碰部分：更新记忆与状态；开始、结束机动时各记一次日志并发布机动折线。
    def _absorb_avoidance(self, outcome):
        before = self.avoidance_memory.maneuver
        after = outcome.memory.maneuver
        self.avoidance_memory = outcome.memory
        self.avoidance_status = dict(outcome.diagnostics)
        if 'error' in outcome.diagnostics:
            # 避碰环节出错时这一拍沿原航线（规划进程已退回原结果），这里只计数并告警。
            self.counters['avoidance_errors'] += 1
            if self.counters['avoidance_errors'] in (1, 10, 100) or self.counters['avoidance_errors'] % 1000 == 0:
                self.get_logger().error(f'Collision avoidance failed, following the route: {outcome.diagnostics["error"]}')
        if outcome.clearance is not None:
            self.timings['avoidance_clearance_m'].append(outcome.clearance)
        if 'elapsed_ms' in outcome.diagnostics:
            self.timings['avoidance_ms'].append(outcome.diagnostics['elapsed_ms'])
        if outcome.diagnostics.get('emergency'):
            # 没有候选通过全部门禁：规划进程已给出最小风险参考；计数并告警，状态里带人工接管请求。
            self.counters['avoidance_emergencies'] += 1
            if self.counters['avoidance_emergencies'] in (1, 10, 100) or self.counters['avoidance_emergencies'] % 1000 == 0:
                self.get_logger().error('Collision avoidance EMERGENCY, takeover requested: '
                                        f'{outcome.diagnostics.get("review")}')
        if outcome.diagnostics.get('rule_departure'):
            self.counters['avoidance_rule_departures'] += 1
        if after is not None and (before is None or after.started != before.started):
            self.counters['avoidance_maneuvers'] += 1
            self.get_logger().info(f'Collision avoidance maneuver: {after.label()} '
                                   f'(encounters {self.avoidance_status.get("encounters")})')
        elif after is None and before is not None:
            self.get_logger().info('Collision avoidance: resuming the route')
        polyline = outcome.polyline
        if (polyline is None) != (self.avoidance_polyline is None) or (
                polyline is not None and not np.array_equal(polyline, self.avoidance_polyline)):
            shown = np.empty((0, 3)) if polyline is None else np.column_stack((polyline, np.zeros(len(polyline))))
            self.avoidance_path_pub.publish(make_path(shown, self.frame, self.get_clock().now().to_msg()))
        self.avoidance_polyline = polyline

    # 规划用的参数快照：启动配置（含已生效的热参数）加上在线改过的避碰参数。
    def _planning_parameters(self):
        return dict(self.config, **self.avoidance_overrides)

    # 在线查询、修改避碰参数（LaDDS 0093）：parameters_json 为空只查询；整组校验通过才生效，从下一次规划起按新值避碰。
    # 生效时作废在途的规划结果（不清当前参考）；关掉避碰时同时结束正在执行的机动、清掉会遇记录。
    def _avoidance_parameters(self, request, response):
        current = self._planning_parameters()
        try:
            changes = json.loads(request.parameters_json) if request.parameters_json.strip() else {}
            if not isinstance(changes, dict):
                raise ValueError('parameters_json must be a JSON object')
            candidate = apply_online_parameters(current, changes)
        except (ValueError, TypeError) as error:
            response.accepted, response.reason = False, str(error)
            response.effective_json = json.dumps(online_parameters(current), sort_keys=True)
            return response
        if candidate != current:
            keys = [AVOIDANCE_PREFIX + key for key in ONLINE_PARAMETERS]
            self.avoidance_overrides = {key: candidate[key] for key in keys if candidate[key] != self.config[key]}
            self.avoidance = avoidance_config(candidate)
            self.version += 1
            self.worker.invalidate()
            if not self.avoidance.enabled and (self.avoidance_memory.maneuver is not None or self.avoidance_polyline
                                               is not None or self.avoidance_memory.encounters):
                self.avoidance_path_pub.publish(make_path(np.empty((0, 3)), self.frame,
                                                          self.get_clock().now().to_msg()))
                self.avoidance_memory, self.avoidance_status, self.avoidance_polyline = Memory(), {}, None
            self.counters['avoidance_parameter_updates'] += 1
            self.get_logger().info('Collision avoidance parameters changed online: ' + json.dumps(
                {key: candidate[AVOIDANCE_PREFIX + key] for key in changes}, sort_keys=True))
        response.accepted, response.reason = True, 'APPLIED' if changes else 'QUERY'
        response.effective_json = json.dumps(online_parameters(candidate), sort_keys=True)
        return response

    # 状态 JSON 里的避碰摘要；parameters 为当前生效的在线可改参数。
    def _avoidance_summary(self):
        status = self.avoidance_status
        maneuver = self.avoidance_memory.maneuver
        return dict(enabled=self.avoidance.enabled, targets=len(self._fresh_targets(self.now_seconds())),
                    parameters=online_parameters(self._planning_parameters()),
                    active=maneuver is not None, maneuver=None if maneuver is None else maneuver.label(),
                    maneuver_detail=None if maneuver is None else dict(
                        offset_deg=maneuver.offset_deg, speed_factor=maneuver.speed_factor,
                        hold_time=maneuver.hold_time, started=maneuver.started, phase=maneuver.phase,
                        mode=maneuver.mode, waypoint=[float(v) for v in maneuver.waypoint],
                        rejoin=[float(v) for v in maneuver.rejoin], lateral=float(maneuver.lateral)),
                    error=status.get('error'),
                    decision=status.get('decision'), encounters=status.get('encounters', []),
                    risky=status.get('risky', []),
                    nominal_clearance=status.get('nominal_clearance'),
                    trajectory_clearance=status.get('trajectory_clearance'),
                    targets_detail=status.get('targets_detail', []),
                    planner=status.get('planner'), risk_levels=status.get('risk_levels', {}),
                    review=status.get('review'), emergency=bool(status.get('emergency', False)),
                    takeover_request=bool(status.get('takeover_request', False)),
                    rule_departure=status.get('rule_departure'),
                    gb=status.get('gb', {}), gb_level=status.get('gb_level'), gb_key_ship=status.get('gb_key_ship'))

    # PID 热参数随参考同步；LOS 热参数另增规划版本并使旧轨迹失效，但不更换任务号。
    def _apply_parameters(self):
        changes = {key: self.get_parameter(key).value for key in HOT_PARAMETERS
                   if self.get_parameter(key).value != self.config[key]}
        if not changes:
            return
        self.config = validate_update(self.config, changes)
        if any(key.startswith(T) for key in changes):
            self.version += 1
            self.worker.invalidate()
            self.trajectory = None
        self.counters['parameter_updates'] += 1
        self._publish_reference()

    # 验收参考时同时检查最新实测船体和参考扫掠船体；逐拍执行校验由控制节点负责。
    def _trajectory_clear(self, trajectory):
        # Preserve acceptance checks against the latest state and map. The
        # periodic current-hull execution check is owned by the control node.
        # 扫掠检查用抹掉运动目标的地图：运动目标由避碰层按预测处理，不按它此刻的位置作废轨迹。
        return self._current_footprint_clear() and footprint_path_is_clear(
            self._checking_grid(), trajectory.points[:, [2, 3, 4]], self.config['navigation.footprint_length'],
            self.config['navigation.footprint_width'])

    def _publish_global_path(self, stamp, *, path=None, force=False):
        """只发布已验收的航路变化；相同路径和重复清空都不重发。"""
        path = self.route if path is None else path
        if force or not np.array_equal(path, self._published_global_path):
            self.path_pub.publish(make_path(path, self.frame, stamp))
            self._published_global_path = path.copy()

    # 新地图阻断已有参考时立即清空路线与轨迹，并通知控制端等待新参考。
    def _map_updated(self):
        if self.grid.resolution == self._map_resolution:
            self._map_resolution_count += 1
        else:
            self._map_resolution, self._map_resolution_count = self.grid.resolution, 1
        if self.trajectory is not None and not self._trajectory_clear(self.trajectory):
            self.trajectory = None
            self.route = np.empty((0, 3))
            self.mode, self.reason = 'WAITING_REFERENCE', 'Latest map invalidated reference'
            self.counters['map_invalidations'] += 1
            self._publish_global_path(self.get_clock().now().to_msg())
            self._publish_reference()

    # 增加版本与任务号，失效化排队规划，清空可视化和运行状态，再发布当前任务快照。
    def _reset_task(self, mode, reason='', clear_inputs=False, publish=True):
        self._snapshot_route_progress()
        self.route_progress = self.loop = None
        self.schedule = self.schedule_lag = None
        self._terminal_reference_sequence = None
        self.version += 1
        self.task_id += 1
        self.worker.invalidate()
        self.goal = self.trajectory = None
        self.motion_mode = 'NAVIGATE'
        self.berth_task = self.translation_path = self._prepare_started = None
        self.guard_on_arrival = self.guard_heading_enabled = False
        self.guard_heading = 0.
        self.guard = None
        self.track = None
        self.route = np.empty((0, 3))
        self.mode, self.reason = mode, reason
        self.control_report = None
        # 避碰记忆属于任务：换任务时机动和会遇记录一起清掉。
        if self.avoidance_memory.maneuver is not None or self.avoidance_polyline is not None:
            self.avoidance_path_pub.publish(make_path(np.empty((0, 3)), self.frame, self.get_clock().now().to_msg()))
        self.avoidance_memory, self.avoidance_status, self.avoidance_polyline = Memory(), {}, None
        if clear_inputs:
            self._clear_inputs()
        if publish:
            self._publish_reference()
        stamp = self.get_clock().now().to_msg()
        self._publish_global_path(stamp, force=True)
        self.trajectory_pub.publish(make_path(self.route, self.frame, stamp))

    # 替换目标先清理旧任务，新目标验证后一次性发布；同一任务号不能先发停止再发活动参考。
    def _on_goal(self, message):
        if self.motion_mode == 'BRAKE':
            self.counters['goals_rejected_while_braking'] += 1
            return
        # Publish the replacement once after validation. An inactive snapshot
        # closes its task ID at the controller and must never precede an active
        # snapshot with that same ID.
        self._reset_task('WAITING_REFERENCE', publish=False)
        self.request_id = ''
        self.accepted_task_id = 0
        self.route_summary = {}
        self.desired_speed_mps = self.model.cruising_speed
        try:
            self.goal = self._pose(message.pose, message.header.frame_id, message.header.stamp)
            self._publish_reference()
            self._planning()
        except (ValueError, TransformException) as error:
            self.mode, self.reason = 'INVALID_GOAL', str(error)
            self._publish_reference()

    # 原子校验外部请求：重复请求只返回首次任务号，不重启已执行或已完成任务。
    def _navigate(self, request, response):
        response.planner_session = self.session
        response.task_id = 0
        request_id = request.request_id
        if self._request_is_stopped(request_id):
            response.accepted, response.reason = False, 'Request superseded by an active stop'
            return response
        if not request_id.strip():
            response.accepted, response.reason = False, 'request_id must not be empty'
            return response
        try:
            desired_speed = float(request.desired_speed_mps)
            if not math.isfinite(desired_speed) or desired_speed <= 0.:
                raise ValueError('desired_speed_mps must be finite and greater than zero')
            if desired_speed > self.model.velocity_max:
                raise ValueError(
                    f'desired_speed_mps {desired_speed:g} exceeds velocity_max {self.model.velocity_max:g}')
            target = self._pose(request.goal.pose, request.goal.header.frame_id,
                                request.goal.header.stamp)
        except (ValueError, TransformException) as error:
            response.accepted, response.reason = False, str(error)
            return response

        signature = (target, desired_speed)
        previous = self._accepted_requests.get(request_id)
        if previous is not None:
            self._accepted_requests.move_to_end(request_id)
            previous_signature, previous_task_id = previous
            response.task_id = previous_task_id
            if previous_signature == signature:
                response.accepted, response.reason = True, 'IDEMPOTENT'
            else:
                response.accepted = False
                response.reason = 'request_id was already accepted with different parameters'
            return response
        if self.goal is not None or self.motion_mode == 'BRAKE':
            response.accepted, response.reason = False, 'BUSY: an active navigation goal already exists'
            return response

        # All validation is complete before the task lifecycle is mutated.
        self._reset_task('WAITING_REFERENCE', publish=False)
        self.route_summary = {}
        self.goal = target
        self.request_id = request_id
        self.accepted_task_id = self.task_id
        self.desired_speed_mps = desired_speed
        self._accepted_requests[request_id] = (signature, self.accepted_task_id)
        if len(self._accepted_requests) > 256:
            self._accepted_requests.popitem(last=False)
        self._publish_reference()
        self._planning()
        response.accepted, response.reason = True, 'ACCEPTED'
        response.task_id = self.accepted_task_id
        return response

    def _navigate_route(self, request, response):
        """Validate the complete ordered route before changing the active task."""
        response.planner_session, response.task_id = self.session, 0
        if self._request_is_stopped(request.request_id):
            response.accepted, response.reason = False, 'Request superseded by an active stop'
            return response
        try:
            if not request.request_id.strip():
                raise ValueError('request_id must not be empty')
            points = []
            # 时间航渡：只要有一个点带到达时间就按时刻表走，各点的航速不看，先用巡航航速占位。
            times = tuple(float(waypoint.arrival_time_s) for waypoint in request.waypoints)
            if not all(math.isfinite(value) and value >= 0. for value in times):
                raise ValueError('Waypoint arrival times must be finite and not negative')
            timed = any(value > 0. for value in times)
            known = [value for value in times if value > 0.]
            if any(later <= earlier for earlier, later in zip(known, known[1:])):
                raise ValueError('Waypoint arrival times must increase along the route')
            for waypoint in request.waypoints:
                values = (waypoint.pose.x, waypoint.pose.y, waypoint.pose.theta,
                          self.model.cruising_speed if timed else waypoint.desired_speed_mps)
                if not all(map(math.isfinite, values)):
                    raise ValueError('Waypoint fields must be finite')
                if not 0. < values[3] <= self.model.velocity_max:
                    raise ValueError('Waypoint speed must be positive and within velocity_max')
                pose = Pose()
                pose.position.x, pose.position.y = values[:2]
                pose.orientation.z = math.sin(values[2] / 2.)
                pose.orientation.w = math.cos(values[2] / 2.)
                target = self._pose(pose, request.header.frame_id, request.header.stamp)
                points.append((*target, values[3]))
            progress = RouteProgress(points, request.waypoint_radius,
                                     max_speed=self.model.velocity_max, frame_id=self.frame)
            guard = bool(request.guard_on_arrival)
            heading_enabled = bool(request.guard_heading_enabled)
            if heading_enabled and not guard:
                raise ValueError('guard_heading_enabled requires guard_on_arrival')
            heading = 0.
            if heading_enabled:
                if not math.isfinite(request.guard_heading):
                    raise ValueError('guard_heading must be finite')
                # Transform the requested terminal yaw with the route frame,
                # rather than silently treating a non-map yaw as map yaw.
                pose.orientation.z = math.sin(request.guard_heading / 2.)
                pose.orientation.w = math.cos(request.guard_heading / 2.)
                heading = self._pose(pose, request.header.frame_id, request.header.stamp)[2]
            guard_mode, guard_radius, guard_speed = self._guard_request(request, guard, progress)
            # 循环寻迹：0 表示一直循环，1 表示只走一遍（不建循环记录）。
            loops = 0 if request.loop_forever else max(int(request.loop_count), 1)
            if loops != 1:
                if timed:
                    raise ValueError('A timed route cannot loop')
                if not 2 <= len(points) <= 254:
                    raise ValueError('A looping route requires 2..254 waypoints')
        except (ValueError, TransformException) as error:
            response.accepted, response.reason = False, str(error)
            return response
        signature = ('route', progress.points, progress.radius, guard, heading_enabled, heading,
                     guard_mode, guard_radius, guard_speed, times if timed else (), loops)
        previous = self._accepted_requests.get(request.request_id)
        if previous is not None:
            self._accepted_requests.move_to_end(request.request_id)
            response.task_id = previous[1]
            response.accepted = previous[0] == signature
            response.reason = ('IDEMPOTENT' if response.accepted else
                               'request_id was already accepted with different parameters')
            return response
        if self.goal is not None or self.motion_mode == 'BRAKE':
            response.accepted, response.reason = False, 'BUSY: an active navigation goal already exists'
            return response
        self._reset_task('WAITING_REFERENCE', publish=False)
        self.route_progress = progress
        if loops != 1:
            self.loop = RouteLoop(progress.points, loops)
            self._extend_loop()
            progress = self.route_progress
        if timed:
            # 时刻表的起点是受理任务的这一刻（决策时钟）。
            accepted = self.now_seconds()
            # 拐角限速、减速度、预瞄时间与航路预测（RouteTrajectoryPlanner）用的是同一组数。
            preview = self.config[C + self.controller_name + '_controller.lookahead_time']
            yaw_rate, radius = self.config[T + 'los.yaw_rate_max'], progress.radius
            self.schedule = RouteSchedule(
                [accepted + value if value > 0. else None for value in times], self.model.velocity_max,
                min(-self.model.acceleration_min, ROUTE_BRAKE_LIMIT), self.model.cruising_speed,
                acceleration=self.model.acceleration_max, preview=preview,
                corner=lambda angle: corner_speed(angle, radius, yaw_rate, preview))
        self.guard_on_arrival, self.guard_heading_enabled = guard, heading_enabled
        self.guard_heading = heading
        if guard_mode != GUARD_HOLD:
            self.guard = GuardTask(guard_mode, progress.points[-1][:2], guard_radius, guard_speed,
                                   clockwise=self.config['navigation.guard_orbit_clockwise'])
        self._snapshot_route_progress()
        self.goal, self.desired_speed_mps = progress.points[0][:3], progress.points[0][3]
        self.request_id, self.accepted_task_id = request.request_id, self.task_id
        self._accepted_requests[request.request_id] = (signature, self.task_id)
        if len(self._accepted_requests) > 256:
            self._accepted_requests.popitem(last=False)
        self._publish_reference()
        self._planning()
        response.accepted, response.reason, response.task_id = True, 'ACCEPTED', self.task_id
        return response

    # 校验航路请求里的值守方式、半径和航速，返回 (方式, 半径米, 航速米每秒)；定点保持时后两项为 0。
    def _guard_request(self, request, guard, progress):
        mode = int(request.guard_mode)
        if mode not in GUARD_MODES:
            raise ValueError('guard_mode must be 0 (hold), 1 (orbit) or 2 (drift)')
        if mode == GUARD_HOLD:
            return mode, 0., 0.
        if not guard:
            raise ValueError('guard_mode orbit/drift requires guard_on_arrival')
        radius, speed = float(request.guard_radius), float(request.guard_speed_mps)
        if not math.isfinite(radius) or radius < 0.:
            raise ValueError('guard_radius must be finite and not negative')
        if not math.isfinite(speed) or speed < 0. or speed > self.model.velocity_max:
            raise ValueError('guard_speed_mps must be finite, not negative and within velocity_max')
        return (mode, radius or self.config['navigation.guard_radius'],
                speed or progress.points[-1][3])

    # 绕圆、随漂换阶段时换一个内部任务号（航控已关闭上一段），对外的请求号、任务号、航路进度摘要和值守设置不变。
    def _restart_guard(self, phase):
        kept = (self.guard, self.guard_on_arrival, self.guard_heading_enabled, self.guard_heading)
        self._reset_task('GUARDING', kept[0].reason, publish=False)
        self.guard, self.guard_on_arrival, self.guard_heading_enabled, self.guard_heading = kept
        self.guard.phase = phase
        self.mode, self.reason = phase, self.guard.reason

    # 每拍检查值守阶段：绕圆值守在终段进入半径时不停船直接切入绕圆；随漂值守漂出半径就开回值守中心。
    def _update_guard(self):
        guard = self.guard
        if guard is None or self.goal is None or self.motion_mode != 'NAVIGATE' or self.state is None or not fresh(
                self.state.stamp, self.now_seconds(), self.config['navigation.state_timeout']):
            return
        distance = guard.distance(self.state.x, self.state.y)
        if (guard.phase == 'ROUTE' and guard.mode == GUARD_ORBIT and self.route_progress is not None
                and self.route_progress.terminal and distance <= guard.radius):
            self.route_progress.finish()
            self._snapshot_route_progress()
            self._start_orbit()
        elif guard.phase == 'DRIFTING' and distance > guard.radius:
            self._restart_guard('RETURNING')
            x, y = guard.center
            point = (x, y, math.atan2(y - self.state.y, x - self.state.x), guard.speed)
            self.route_progress = RouteProgress([point], APPROACH_WAYPOINT_RADIUS,
                                                max_speed=self.model.velocity_max, frame_id=self.frame)
            self.goal, self.desired_speed_mps = point[:3], guard.speed
            self._publish_reference()
            self._planning()

    # 航控确认到点停稳：原航路到终点、或随漂回位到中心时转入随漂；绕圆值守若在终点停了下来（没来得及在半径上切入），
    # 从值守中心开始绕圆。
    def _guard_arrived(self):
        guard = self.guard
        if self.route_progress is not None:
            self.route_progress.finish()
        if guard.phase == 'ROUTE':
            self._snapshot_route_progress()
        if guard.mode == GUARD_ORBIT:
            self._restart_guard('ORBITING')
            self._start_orbit()
            return
        self._restart_guard('DRIFTING')
        # 随漂时发非活动参考：航控关闭这一段并零推力，船随漂；goal 留着，表示任务还在、可被取消。
        self.goal = (*guard.center, self.state.psi if self.state is not None else 0.)
        self._publish_reference()

    # 开始绕圆：从船当前相对圆心的方位起，按绕圆方向生成两圈航点交给航路进度。原航路终段正在执行时不换任务号，
    # 旧的终段轨迹先留着，直到新规划出来（参考不再是终段，航控不会按它到点结束）。
    def _start_orbit(self):
        guard = self.guard
        guard.phase = 'ORBITING'
        guard.lap_points = orbit_point_count(guard.radius, self.config['navigation.guard_orbit_spacing'])
        start = entry_angle(guard.center, self.state.x, self.state.y, self.state.psi)
        points = orbit_points(guard.center, guard.radius, start, guard.clockwise, guard.lap_points,
                              ORBIT_LAPS, guard.speed)
        guard.angle = math.atan2(points[-1][1] - guard.center[1], points[-1][0] - guard.center[0])
        self.route_progress = RouteProgress(points, self.config['navigation.guard_orbit_waypoint_radius'],
                                            max_speed=self.model.velocity_max, frame_id=self.frame)
        self._terminal_reference_sequence = None
        self.goal, self.desired_speed_mps = points[0][:3], guard.speed
        self.mode, self.reason = 'ORBITING', guard.reason
        self.version += 1
        self.route = np.empty((0, 3))
        self.worker.invalidate()
        self._publish_reference()
        self._planning()

    # 绕圆剩下的航点不足一圈时接上一圈，绕圆一直不进终段，航控也就不会到点结束。
    def _extend_orbit(self):
        guard, progress = self.guard, self.route_progress
        if guard is None or guard.phase != 'ORBITING' or progress is None or len(progress.remaining) > guard.lap_points:
            return
        more = orbit_points(guard.center, guard.radius, guard.angle, guard.clockwise, guard.lap_points, 1, guard.speed)
        guard.angle = math.atan2(more[-1][1] - guard.center[1], more[-1][0] - guard.center[0])
        self.route_progress = RouteProgress(progress.remaining + tuple(more), progress.radius,
                                            max_speed=self.model.velocity_max, frame_id=self.frame)

    # 循环寻迹：排着的必经点不多于一遍时接上下一遍，最后一遍之前航路一直不进终段，船过每遍的最后一个点时不停。
    # 必经点总数不超过 RouteProgress 的 255 个，所以一遍的点多于 127 个时要等剩得更少才接。
    def _extend_loop(self):
        loop, progress = self.loop, self.route_progress
        if loop is None or progress is None or not loop.more:
            return
        count = len(loop.points)
        if len(progress.remaining) > min(count, 255 - count):
            return
        loop.dropped += progress.index
        loop.appended += 1
        self.route_progress = RouteProgress(progress.remaining + loop.points, progress.radius,
                                            max_speed=self.model.velocity_max, frame_id=self.frame)

    # 目标跟踪入口：全部校验通过后才改任务。目标必须在当前目标列表里；阵位离目标不能近于两船外接圆半径之和再加余量。
    def _track_target(self, request, response):
        """Validate a target-tracking request before changing the active task."""
        response.planner_session, response.task_id = self.session, 0
        if self._request_is_stopped(request.request_id):
            response.accepted, response.reason = False, 'Request superseded by an active stop'
            return response
        now = self.now_seconds()
        try:
            if not request.request_id.strip():
                raise ValueError('request_id must not be empty')
            target_id = request.target_id.strip()
            if not target_id:
                raise ValueError('target_id must not be empty')
            values = (request.offset_forward, request.offset_left, request.duration_s, request.max_speed_mps)
            if not all(map(math.isfinite, values)):
                raise ValueError('Tracking fields must be finite')
            forward, left, duration, limit = map(float, values)
            if request.offset_frame not in (TrackTarget.Request.FRAME_TARGET, TrackTarget.Request.FRAME_NORTH):
                raise ValueError('offset_frame must be FRAME_TARGET (0) or FRAME_NORTH (1)')
            north_up = request.offset_frame == TrackTarget.Request.FRAME_NORTH
            if duration < 0.:
                raise ValueError('duration_s must not be negative')
            if limit < 0. or limit > self.model.velocity_max:
                raise ValueError('max_speed_mps must not be negative and must be within velocity_max')
            limit = limit or self.config['navigation.track_max_speed'] or self.model.velocity_max
            limit = min(limit, self.model.velocity_max)
            if limit < self.track_settings.min_speed:
                raise ValueError('max_speed_mps is below navigation.track_min_speed')
            found = self._tracked_target(target_id)
            if found is None or not fresh(found[0].stamp, now, self.config['navigation.track_lost_timeout']):
                known = ', '.join(self._known_target_ids()) or 'none'
                raise ValueError(f'Target {target_id} is not in the current target list (known: {known})')
            target, heading, hull = found
            own = .5 * math.hypot(self.config['navigation.footprint_length'],
                                  self.config['navigation.footprint_width'])
            clearance = self.config['navigation.track_clearance']
            minimum = own + hull + clearance
            distance = math.hypot(forward, left)
            if distance < minimum:
                raise ValueError(f'Tracking distance {distance:.1f} m is closer than the minimum {minimum:.1f} m '
                                 f'(own radius {own:.1f} + target radius {hull:.1f} + clearance {clearance:g})')
        except ValueError as error:
            response.accepted, response.reason = False, str(error)
            return response
        signature = ('track', target_id, north_up, forward, left, duration, limit)
        previous = self._accepted_requests.get(request.request_id)
        if previous is not None:
            self._accepted_requests.move_to_end(request.request_id)
            response.task_id = previous[1]
            response.accepted = previous[0] == signature
            response.reason = ('IDEMPOTENT' if response.accepted else
                               'request_id was already accepted with different parameters')
            return response
        if self.goal is not None or self.motion_mode == 'BRAKE':
            response.accepted, response.reason = False, 'BUSY: an active navigation goal already exists'
            return response
        self._reset_task('WAITING_REFERENCE', publish=False)
        track = TrackTask(target_id, forward, left, duration, limit, now, north_up=north_up,
                          safe_distance=own + hull + .5 * clearance)
        track.observe(target.x, target.y, target.vx, target.vy, target.stamp, heading, self.track_settings)
        self.track = track
        # 航路适配器按航点数核对状态：跟踪任务对外算一个航点、一直没到。
        self.route_summary = dict(waypoint_count=1, waypoint_index=0, passed_waypoints=0,
                                  waypoint_radius=self._track_radius())
        self.request_id, self.accepted_task_id = request.request_id, self.task_id
        self._accepted_requests[request.request_id] = (signature, self.task_id)
        if len(self._accepted_requests) > 256:
            self._accepted_requests.popitem(last=False)
        self.goal = (*track.station_at(now), track.bow)
        self.desired_speed_mps = limit
        self.mode, self.reason = 'TRACKING', track.reason
        where = (f'{forward:+.1f} m north, {left:+.1f} m west (true bearing)' if north_up else
                 f'{forward:+.1f} m ahead, {left:+.1f} m to port')
        self.get_logger().info(
            f'Tracking target {target_id}: station {where}, duration {duration:g} s, speed limit {limit:.2f} m/s')
        self._update_track()
        self._publish_reference()
        self._planning()
        response.accepted, response.reason, response.task_id = True, 'ACCEPTED', self.accepted_task_id
        return response

    # 跟踪航点的到达半径，米：只影响轨迹在引导点处的拐角限速，取引导距离下限的一半。
    def _track_radius(self):
        return max(APPROACH_WAYPOINT_RADIUS, .5 * self.track_settings.lead_min)

    # 跟踪任务换阶段时换一个内部任务号（航控已关闭上一段，或要从零推力等待转回跟踪），对外的请求号、任务号不变。
    def _restart_track(self, phase):
        track = self.track
        self._reset_task('TRACKING', publish=False)
        self.track = track
        track.phase = phase
        track.holding_since = self.now_seconds() if phase == 'HOLDING' else None
        self.mode, self.reason = 'TRACKING', track.reason

    # 每拍更新跟踪任务：吸收目标快照，时长用完或目标丢失时结束任务，否则按阵位换航点和航速。
    # 目标在走时给两个航点（引导点、远端点），不进终段，航控不会到点结束；目标静止时只给阵位一个点，到点停下。
    def _update_track(self):
        track = self.track
        if track is None or self.goal is None or self.motion_mode != 'NAVIGATE':
            return
        now = self.now_seconds()
        found = self._tracked_target(track.target_id)
        if found is not None:
            target, heading, _ = found
            track.observe(target.x, target.y, target.vx, target.vy, target.stamp, heading, self.track_settings)
        if track.duration > 0. and now - track.accepted >= track.duration:
            self.get_logger().info(f'Tracking target {track.target_id}: duration {track.duration:g} s elapsed')
            self._reset_task('GOAL_REACHED', 'Tracking duration elapsed')
            return
        silent = now - track.stamp
        if silent > self.config['navigation.track_lost_timeout']:
            reason = f'Target {track.target_id} has not been reported for {silent:.0f} s'
            self.get_logger().warning(f'Tracking ended: {reason}')
            self._reset_task('TARGET_LOST', reason)
            return
        if self.state is None or not fresh(self.state.stamp, now, self.config['navigation.state_timeout']):
            return
        plan = track.plan((self.state.x, self.state.y), now, self.track_settings)
        station = PoseStamped()
        station.header.frame_id, station.header.stamp = self.frame, self.get_clock().now().to_msg()
        station.pose.position.x, station.pose.position.y = plan.station
        station.pose.orientation.z = math.sin(plan.direction / 2.)
        station.pose.orientation.w = math.cos(plan.direction / 2.)
        self.station_pub.publish(station)
        restarted = False
        if track.phase == 'HOLDING':
            if not plan.moving and plan.distance <= self.track_settings.hold_radius:
                self.goal = (*plan.station, self.state.psi)
                # 结束条件：目标停着、本船在位，连续满 track_finish_hold_time 秒，任务正常结束（0 为不因此结束）。
                finish = self.config['navigation.track_finish_hold_time']
                if finish > 0. and track.holding_since is not None and now - track.holding_since >= finish:
                    self.get_logger().info(f'Tracking target {track.target_id}: target stopped and the vessel '
                                           f'has been on station for {finish:g} s; task finished')
                    self._reset_task('GOAL_REACHED', 'Target stopped and the vessel is on station')
                return
            # 目标又走了，或船漂出了在位半径：换任务号重新跟上去。
            self._restart_track('FOLLOW')
            restarted = True
        single = self.route_progress is not None and len(self.route_progress.points) == 1
        self.route_progress = RouteProgress(plan.points, self._track_radius(),
                                            max_speed=self.model.velocity_max, frame_id=self.frame)
        if single != (len(plan.points) == 1):
            # 目标由走变停或由停变走：终段参考要重新认定，旧的到点回报不算数。
            self._terminal_reference_sequence = None
        self.goal, self.desired_speed_mps = plan.points[0][:3], plan.speed
        if restarted:
            self._publish_reference()
            self._planning()

    # 航控报到点结束（目标静止时开到了阵位；或目标刚起步、终段参考还没换掉时误到点）：这一段任务号已被航控关闭。
    # 目标静止就转入在位等待（零推力），否则换任务号接着跟。
    def _track_arrived(self):
        track = self.track
        plan = track.last
        if plan is not None and not plan.moving:
            self._restart_track('HOLDING')
            self.goal = (*plan.station, self.state.psi if self.state is not None else track.bow)
            self._publish_reference()
            return
        self._restart_track('FOLLOW')
        self.goal = (*track.station_at(self.now_seconds()), track.bow)
        self._update_track()
        self._publish_reference()
        self._planning()

    # 靠离泊入口：全部校验通过后才改任务。靠泊先按单航点航路去泊前点，到点后再平移；离泊直接开始平移。
    def _berth(self, request, response):
        """Validate a berthing or unberthing request before changing the active task."""
        response.planner_session, response.task_id = self.session, 0
        if self._request_is_stopped(request.request_id):
            response.accepted, response.reason = False, 'Request superseded by an active stop'
            return response
        try:
            if not request.request_id.strip():
                raise ValueError('request_id must not be empty')
            if not self.model.max_lateral_force > 0:
                raise ValueError('Vector translation requires a vessel that can produce lateral force')
            if request.operation not in (Berth.Request.BERTH, Berth.Request.UNBERTH):
                raise ValueError('operation must be BERTH (1) or UNBERTH (2)')
            berthing = request.operation == Berth.Request.BERTH
            values = (request.berth.x, request.berth.y, request.berth.theta,
                      request.approach.x, request.approach.y, request.desired_speed_mps)
            if not all(map(math.isfinite, values)):
                raise ValueError('Berth fields must be finite')
            speed = float(values[5]) if berthing else 0.
            if berthing and not 0. < speed <= self.model.velocity_max:
                raise ValueError('desired_speed_mps must be positive and within velocity_max')
            pose = Pose()
            pose.orientation.z = math.sin(values[2] / 2.)
            pose.orientation.w = math.cos(values[2] / 2.)
            pose.position.x, pose.position.y = values[:2]
            berth = self._pose(pose, request.header.frame_id, request.header.stamp)
            pose.position.x, pose.position.y = values[3:5]
            approach = self._pose(pose, request.header.frame_id, request.header.stamp)[:2]
            length = math.hypot(berth[0] - approach[0], berth[1] - approach[1])
            limit = self.config[C + 'translation_controller.max_path_length']
            if not .5 <= length <= limit:
                raise ValueError(f'berth and approach must be 0.5 to {limit:g} m apart')
        except (ValueError, TransformException) as error:
            response.accepted, response.reason = False, str(error)
            return response
        operation = 'BERTH' if berthing else 'UNBERTH'
        signature = ('berth', operation, berth, approach, speed)
        previous = self._accepted_requests.get(request.request_id)
        if previous is not None:
            self._accepted_requests.move_to_end(request.request_id)
            response.task_id = previous[1]
            response.accepted = previous[0] == signature
            response.reason = ('IDEMPOTENT' if response.accepted else
                               'request_id was already accepted with different parameters')
            return response
        if self.goal is not None or self.motion_mode == 'BRAKE':
            response.accepted, response.reason = False, 'BUSY: an active navigation goal already exists'
            return response
        if not berthing:
            # 离泊从当前船位直接平移：船必须就在泊位点附近。扫掠检查要等细代价地图，放到 PREPARE 阶段做。
            problem = self._unberth_start_problem(berth[:2])
            if problem:
                response.accepted, response.reason = False, problem
                return response
        self._reset_task('WAITING_REFERENCE', publish=False)
        self.route_summary = {}
        self.request_id, self.accepted_task_id = request.request_id, self.task_id
        self._accepted_requests[request.request_id] = (signature, self.task_id)
        if len(self._accepted_requests) > 256:
            self._accepted_requests.popitem(last=False)
        self.desired_speed_mps = speed if berthing else self.model.cruising_speed
        # 离泊受理时船舶状态一定新鲜（见 _unberth_start_problem）；开始平移时再按当时的艏向更新一次。
        self.berth_task = BerthTask(operation, berth, approach, 'APPROACH',
                                    hold_yaw=0. if berthing else self.state.psi)
        if berthing:
            # 泊前点按单航点航路处理，与 0211 航路同一套规划（plan_route_navigation）：每次从当前船位重新搜索，
            # 轨迹在拐角和终点按减速包络限速；只认终段参考之后的到点回报。theta 带上泊位艏向，只有 Hybrid A* 用它。
            self.route_progress = RouteProgress([(*approach, berth[2], speed)], APPROACH_WAYPOINT_RADIUS,
                                                max_speed=self.model.velocity_max, frame_id=self.frame)
            self._snapshot_route_progress()
            self.goal = self.route_progress.points[0][:3]
            self._update_costmap_profile()
            self._publish_reference()
            self._planning()
        else:
            self._enter_prepare(new_task=False)
        response.accepted, response.reason, response.task_id = True, 'ACCEPTED', self.accepted_task_id
        return response

    # 离泊受理前的检查：要有新鲜的船舶状态，且船就在泊位点附近。返回空串表示可以受理。
    def _unberth_start_problem(self, berth):
        if self.state is None or not fresh(self.state.stamp, self.now_seconds(),
                                           self.config['navigation.state_timeout']):
            return 'Vessel state is unavailable or stale'
        offset = math.hypot(self.state.x - berth[0], self.state.y - berth[1])
        tolerance = self.config['navigation.translation_start_tolerance']
        if offset > tolerance:
            return f'Vessel is {offset:.2f} m from the berth; unberthing must start within {tolerance:g} m'
        return ''

    # 离泊平移段刚完成：离泊后的艏向与平移保持的艏向相差超过平移的艏向容差时，还要在离泊点原地转艏。
    def _unberth_turn_pending(self):
        task = self.berth_task
        if task is None or task.operation != 'UNBERTH' or task.phase != 'TRANSLATE':
            return False
        tolerance = math.radians(self.config[C + 'translation_controller.heading_tolerance_deg'])
        return abs(wrap_angle(task.berth[2] - task.hold_yaw)) > tolerance

    # 代价地图档位状态机：没有靠离泊任务时用 route（航路原配置）；靠泊任务在船进入泊前点周围
    # berth_costmap_switch_distance 以内时切到 berth（细格），离泊受理后立即切；一旦切到 berth 就保持到任务结束。
    # 实际改参数由感知的监控节点完成，这里只发布想要的档位。
    def _update_costmap_profile(self):
        """Publish the costmap profile the current task needs; perception applies it."""
        task = self.berth_task
        desired = 'route'
        if task is not None:
            if task.phase != 'APPROACH' or self.costmap_profile == 'berth':
                desired = 'berth'
            elif self.state is not None and fresh(self.state.stamp, self.now_seconds(),
                                                  self.config['navigation.state_timeout']):
                distance = math.hypot(self.state.x - task.approach[0], self.state.y - task.approach[1])
                if distance <= self.config['navigation.berth_costmap_switch_distance']:
                    desired = 'berth'
        if desired != self.costmap_profile:
            self.costmap_profile = desired
            self.profile_pub.publish(String(data=desired))

    # 细代价地图是否就位：新鲜、分辨率不粗于 translation_max_resolution，并且已连续收到几张同一分辨率的地图。
    def _berth_map_ready(self):
        return (self.grid is not None
                and fresh(self.grid.stamp, self.now_seconds(), self.config['navigation.map_timeout'])
                and self.grid.resolution <= self.config['navigation.translation_max_resolution'] + 1e-9
                and self._map_resolution_count >= STABLE_MAP_COUNT)

    # 进入 PREPARE：靠泊航渡到点、离泊平移到点还要转艏（航控已关闭上一段任务，换一个内部任务号）或离泊受理之后调用。
    # 此时发给航控的是非活动参考，航控零推力等待；对外的请求号和任务号不变。
    def _enter_prepare(self, new_task=True):
        task = self.berth_task
        if new_task:
            self._reset_task('WAITING_BERTH_MAP', publish=False)
            self.berth_task = task
        task.phase = 'PREPARE'
        path, heading = task.translation
        self.goal = (*path[-1], heading)
        self.mode, self.reason = 'WAITING_BERTH_MAP', 'Waiting for the fine costmap before translation'
        self._prepare_started = self.now_seconds()
        self._update_costmap_profile()
        self._publish_reference()
        self._advance_prepare()

    # PREPARE 每拍调用：细地图和船舶状态就位后做平移前检查，通过就换任务号开始平移；
    # 等待超过 berth_map_timeout 或检查不通过，任务以 BERTH_FAILED 结束。
    def _advance_prepare(self):
        task = self.berth_task
        if task is None or task.phase != 'PREPARE':
            return
        now = self.now_seconds()
        waiting = ''
        if not self._berth_map_ready():
            waiting = 'Fine costmap for translation is not available'
        elif self.state is None or not fresh(self.state.stamp, now, self.config['navigation.state_timeout']):
            waiting = 'Vessel state is unavailable or stale'
        if waiting:
            if now - self._prepare_started > self.config['navigation.berth_map_timeout']:
                self._reset_task('BERTH_FAILED', waiting)
            return
        if task.operation == 'UNBERTH' and not task.turning:
            # 离泊平移保持船此刻的艏向。
            task.hold_yaw = self.state.psi
        path, heading = task.translation
        problem = self._translation_problem(path, heading)
        if problem:
            self._reset_task('BERTH_FAILED', problem)
            return
        self._reset_task('TRANSLATING', publish=False)
        self.berth_task = task
        self._start_translation(path, heading)

    # 平移前的检查，返回空串表示可以开始：状态和地图新鲜、当前船体无碰撞、
    # “原地转到目标艏向 + 沿折线平移”的整段扫掠无碰撞。折线与航控实际使用的一致（translation_polyline）。
    def _translation_problem(self, path, heading):
        """Return '' when translating along ``path`` at ``heading`` may start now."""
        now = self.now_seconds()
        if self.state is None or not fresh(self.state.stamp, now, self.config['navigation.state_timeout']):
            return 'Vessel state is unavailable or stale'
        if self.grid is None or not fresh(self.grid.stamp, now, self.config['navigation.map_timeout']):
            return 'Costmap is unavailable or stale'
        if self.grid.frame_id != self.state.frame_id:
            return 'Costmap and vessel state use different frames'
        if not self._current_footprint_clear():
            return 'Current vessel footprint intersects lethal or unknown map cells'
        polyline = translation_polyline((self.state.x, self.state.y), path)
        poses = [self.state.pose, *((x, y, heading) for x, y in polyline)]
        if not footprint_path_is_clear(
                self.grid, poses,
                self.config['navigation.footprint_length'] + 2. * TRANSLATION_SWEEP_MARGIN,
                self.config['navigation.footprint_width'] + 2. * TRANSLATION_SWEEP_MARGIN):
            return 'Translation sweep intersects lethal or unknown map cells'
        return ''

    # 切到矢量平移并发布参考：goal 为平移终点加保持艏向，折线随参考的 route_x/route_y 送给航控；
    # global_path 显示从当前船位接上折线的实际平移路线（与航控一致），离泊折线只有离泊点一个点，不接船位画不出线。
    def _start_translation(self, path, heading):
        self.berth_task.phase = 'TURN' if self.berth_task.turning else 'TRANSLATE'
        self.motion_mode = 'TRANSLATE'
        self.translation_path = np.asarray(path, dtype=float).reshape(-1, 2)
        self.goal = (float(self.translation_path[-1, 0]), float(self.translation_path[-1, 1]), heading)
        self.trajectory = None
        self.mode, self.reason = 'TRANSLATING', ''
        polyline = translation_polyline((self.state.x, self.state.y), self.translation_path)
        shown = np.column_stack((polyline, np.full(len(polyline), heading)))
        self._publish_global_path(self.get_clock().now().to_msg(), path=shown, force=True)
        self._publish_reference()

    def _request_is_stopped(self, request_id):
        return request_id in self._superseded_requests or request_id in self._stop_requests

    def _stop(self, request, response):
        """Preempt immediately; acceptance is not a measured stopped acknowledgement."""
        response.planner_session, response.task_id = self.session, 0
        request_id = request.request_id
        superseded = tuple(sorted(set(request.superseded_request_ids)))
        if (not request_id.strip() or len(request_id) > 256 or len(superseded) > 256
                or any(not value.strip() or len(value) > 256 for value in superseded)):
            response.accepted, response.reason = False, 'Invalid stop request identity'
            return response
        if request_id in self._accepted_requests:
            response.accepted, response.reason = False, 'Stop ID already used for navigation'
            return response
        previous = self._stop_requests.get(request_id)
        if previous is not None:
            response.task_id = previous[1]
            response.accepted = previous[0] == superseded
            response.reason = ('IDEMPOTENT' if response.accepted else
                               'Stop request_id was already accepted with different parameters')
            return response
        self._superseded_requests.update(superseded)
        if self.request_id:
            self._superseded_requests.add(self.request_id)
        self._reset_task('STOPPING', publish=False)
        self.motion_mode = 'BRAKE'
        self.request_id, self.accepted_task_id = request_id, self.task_id
        self._stop_requests[request_id] = (superseded, self.task_id)
        self._publish_reference()
        response.accepted, response.reason, response.task_id = True, 'ACCEPTED', self.task_id
        return response

    def _snapshot_route_progress(self):
        progress = self.route_progress
        # 目标跟踪的航点每拍都在换，对外的进度摘要固定为“一个航点、还没到”。
        if self.track is not None:
            return
        # 进入绕圆、随漂之后航路进度换成了绕圆航点或回位点，对外的进度摘要停在原航路走完时的样子。
        if self.guard is not None and self.guard.phase != 'ROUTE':
            return
        if progress is not None and self.loop is not None:
            # 循环寻迹：航点数和序号都按一遍算，另给出正在走第几遍和总遍数（0 为一直循环）。
            lap, index = self.loop.position(progress.index, progress.index >= len(progress.points))
            self.route_summary = dict(waypoint_count=len(self.loop.points), waypoint_index=index,
                                      passed_waypoints=index, waypoint_radius=progress.radius,
                                      loop_index=lap, loop_count=self.loop.total)
        elif progress is not None:
            self.route_summary = dict(waypoint_count=len(progress.points),
                waypoint_index=progress.index, passed_waypoints=progress.passed_count,
                waypoint_radius=progress.radius)

    def _update_route_progress(self):
        if self.motion_mode != 'NAVIGATE' or self.track is not None:
            # 目标跟踪的航点由 _update_track 每拍重给，不按到达盘推进。
            return
        progress = self.route_progress
        if progress is None or self.state is None or not fresh(
                self.state.stamp, self.now_seconds(), self.config['navigation.state_timeout']):
            return
        if progress.update(self.state):
            self._extend_orbit()
            self._extend_loop()
            progress = self.route_progress
            self.goal, self.desired_speed_mps = progress.remaining[0][:3], progress.remaining[0][3]
            # A waypoint is a planning revision, not a new control task. Keep the
            # safe existing reference while the worker computes the next one.
            self.version += 1
            # 到达盘已确认上一航点，新阶段不再回贴已完成的入航段；仅此次丢弃全局缓存。
            self.route = np.empty((0, 3))
            self.worker.invalidate()
            self._snapshot_route_progress()
            self._publish_reference()
            self._planning()

    # 取消服务等待对应任务和参考序号的实际零输出确认，墙钟两秒超时则返回失败。
    async def _cancel(self, request, response):
        # A late cancellation issued before 0332 must not turn off active braking.
        if self.motion_mode == 'BRAKE':
            response.success = False
            response.message = 'Active braking cannot be cancelled by navigation cancellation'
            return response
        if self.mode == 'STOPPED':
            self._publish_reference()
        else:
            self._reset_task('CANCELLED')
        future = Future()
        self.cancel_waiters.append((self.task_id, self.sequence, time.monotonic() + 2., future))
        acknowledged = await future
        response.success = acknowledged
        response.message = ('Navigation cancelled; zero thrust active' if acknowledged else
                            'Navigation cancelled; control zero-output acknowledgement timed out')
        return response

    # 导出当前节点有效参数的 ROS YAML 快照，区别于项目启动配置文件格式。
    def _export(self, request, response):
        values = {key: self.get_parameter(key).value for key in DEFAULTS}
        response.success = True
        response.message = yaml.safe_dump({self.get_fully_qualified_name(): {'ros__parameters': values}}, sort_keys=True)
        return response

    def _on_peer_available(self, role):
        self._publish_reference()

    def _on_peer_restart(self, role):
        if self.motion_mode == 'BRAKE':
            # Preserve the stop's external accepted ID, but fence the old
            # control instance with a new internal task ID and peer sessions.
            self._reset_task('STOPPING', role + ' restarted; awaiting fresh braking inputs',
                             publish=False)
            self.motion_mode = 'BRAKE'
            self._publish_reference()
        else:
            self._reset_task('MODULE_RESTART', role + ' restarted; submit a new goal')

    # 时刻表只管原航路：进入绕圆、随漂之后航路进度换成了值守用的航点，不再按它调速。
    def _active_schedule(self):
        if self.schedule is None or self.route_progress is None:
            return None
        if self.guard is not None and self.guard.phase != 'ROUTE':
            return None
        if len(self.schedule.deadlines) != len(self.route_progress.points):
            return None
        return self.schedule

    # 只在目标、状态和地图都存在且时间新鲜时投递副本，执行中的旧工作不阻塞回调。
    def _planning(self):
        now = self.now_seconds()
        if self.motion_mode != 'NAVIGATE':
            return
        if self.berth_task is not None and self.berth_task.phase != 'APPROACH':
            # PREPARE 阶段虽是 NAVIGATE 模式，但目标是平移终点，不能按普通导航去规划。
            return
        if self.guard is not None and self.guard.phase == 'DRIFTING':
            # 随漂时零推力，不规划；漂出半径后换成回位任务再规划。
            return
        if self.track is not None and (self.track.phase == 'HOLDING' or self.route_progress is None):
            # 目标跟踪在位等待时零推力，不规划；航点还没算出来（没有新鲜船位）时也不规划。
            return
        if self.goal is None or self.state is None or self.grid is None:
            return
        if not fresh(self.state.stamp, now, self.config['navigation.state_timeout']) or not fresh(
                self.grid.stamp, now, self.config['navigation.map_timeout']):
            return
        waypoints = self.route_progress.remaining if self.route_progress else ()
        schedule = self._active_schedule()
        if schedule is not None and waypoints:
            # 时间航渡：每次规划按时刻表重算后面各段的航速，原航点里占位的航速不用。
            speeds, self.schedule_lag = schedule.speeds(
                now, (self.state.x, self.state.y), self.route_progress.points, self.route_progress.index,
                speed=math.hypot(self.state.u, self.state.v))
            waypoints = tuple((*point[:3], speed) for point, speed in zip(waypoints, speeds))
            self.desired_speed_mps = speeds[0]
        try:
            self.worker.offer(PlanningRequest(self.version, self.goal, self.state, self._track_masked(self.grid),
                                               self.route.copy(), self._planning_parameters(),
                                               self.desired_speed_mps,
                                               waypoints,
                                               self.route_progress.radius if self.route_progress else 1.5,
                                               guide_grid=self.guide_grid,
                                               avoidance=self._avoidance_input(now)))
        except Exception as error:
            self.trajectory = None
            self.mode, self.reason = 'PLANNING_ERROR', str(error)
            self.counters['worker_errors'] += 1
            self._publish_reference()

    # 拒绝过期版本结果，并用最新地图复检工作进程产生的扫掠轨迹后才发布。
    def _consume_plan(self):
        try:
            result = self.worker.poll()
        except Exception as error:
            self.trajectory = None
            self.mode, self.reason = 'PLANNING_ERROR', str(error)
            self.counters['worker_errors'] += 1
            self._publish_reference()
            return
        if result is None:
            return
        self.timings['planning_ms'].append(result.elapsed * 1000)
        if result.version != self.version or self.goal is None or self.motion_mode != 'NAVIGATE':
            self.counters['stale_results'] += 1
            return
        self.counters['global_searches'] += int(result.searched)
        self.reason = result.message
        if result.avoidance is not None:
            self._absorb_avoidance(result.avoidance)
        elif self.avoidance_memory.maneuver is not None or self.avoidance_memory.encounters:
            # 这一拍没带避碰输入（目标都已过期）：机动随之结束。
            self._absorb_avoidance(AvoidanceOutcome(Memory(), {}))
        stamp = self.get_clock().now().to_msg()
        # 轨迹时间从全局搜索结束这一刻起算，不沿用搜索开始时的船位时间。
        trajectory = restart_trajectory_clock(result.trajectory, self.now_seconds())
        if result.status not in (AlgorithmStatus.SUCCESS, AlgorithmStatus.GOAL_REACHED):
            self.mode, self.trajectory = result.status.value.upper(), None
            # 局部轨迹失败可能仍带有已验证全局航路，保留候选供下一拍严格复检。
            # 候选缓存不代表可执行参考；先清空显示，成功恢复后再发布一次。
            self.route = result.route
            self._publish_global_path(stamp, path=np.empty((0, 3)))
        elif not self._trajectory_clear(trajectory):
            self.trajectory = None
            self.route = np.empty((0, 3))
            self.mode, self.reason = 'WAITING_REFERENCE', 'Worker reference conflicts with latest map'
            self.counters['unsafe_results'] += 1
            self._publish_global_path(stamp)
        else:
            self.route = result.route
            # 随参考附上艇附近的一段航线，航控的横向环据此求艇到航线的横向偏差。
            # 以轨迹起点（规划时的船位）为中心：向前取到本条轨迹的预测航程再加路点切换距离，向后留一个船长。
            # 避碰机动期间附上的是机动折线，横向环不会把船拉回原航线。
            lateral = self.route if self.avoidance_polyline is None else self.avoidance_polyline
            self.trajectory = trajectory.with_route(route_window(
                lateral, trajectory.points[0, 2:4],
                ahead=float(trajectory.points[-1, 1]) + self.config[T + 'los.switch_dist'],
                behind=self.config['navigation.footprint_length']))
            self.mode = 'NAVIGATING'
            # 显示本次已验收的裁剪结果。轨迹时钟已改到搜索结束时刻。
            self._publish_global_path(stamp)
            self.trajectory_pub.publish(make_path(self.trajectory.points[:, [2, 3, 4]], self.frame, stamp))
        self._publish_reference()

    # 改变内容时递增序号，定时重传时保持序号和轨迹源时间，不能靠重发延长轨迹有效期。
    def _publish_reference(self, changed=True):
        # BRAKE/HOLD/TRANSLATE have a fresh command lease, not a regenerating trajectory.
        if changed or self.motion_mode in ('BRAKE', 'HOLD', 'TRANSLATE'):
            self.sequence += 1
        # PREPARE 阶段任务还在（goal 不为空），但发给航控的是非活动参考：航控零推力等待，
        # 也不会拿还没切过来的粗格地图去判当前船体压到障碍。平移开始时换新的任务号。
        preparing = self.berth_task is not None and self.berth_task.phase == 'PREPARE'
        # 随漂阶段同样发非活动参考，航控零推力。
        drifting = (self.guard is not None and self.guard.phase == 'DRIFTING') or (
            self.track is not None and self.track.phase == 'HOLDING')
        # 只有定点保持要航控在终点接管值守；绕圆、随漂由决策在终点换阶段，航控按普通终点到点结束。
        hold_guard = self.guard_on_arrival and self.guard is None
        message = NavigationReference(
            planner_session=self.session, control_session=self.peers['control'].session,
            perception_session=self.peers['perception'].session,
            task_id=self.task_id, revision=self.version, sequence=self.sequence,
            active=(self.goal is not None and not preparing and not drifting) or self.motion_mode == 'BRAKE',
            motion_mode=self.motion_mode, state=self.mode, reason=self.reason,
            guard_on_arrival=hold_guard,
            guard_heading_enabled=self.guard_heading_enabled, guard_heading=self.guard_heading,
            parameters_json=json.dumps(self.config, sort_keys=True))
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.frame
        if self.goal is not None:
            message.goal.x, message.goal.y, message.goal.theta = self.goal
        set_message_trajectory(message, self.trajectory)
        if self.motion_mode == 'TRANSLATE' and self.translation_path is not None:
            # 平移没有轨迹点，折线借用 route_x/route_y 传给航控。
            message.route_x = [float(x) for x in self.translation_path[:, 0]]
            message.route_y = [float(y) for y in self.translation_path[:, 1]]
        if self.route_progress is not None:
            # Even after actual final-leg entry, a retained intermediate
            # trajectory cannot acquire terminal completion rights retroactively.
            message.pass_through = not (self.route_progress.terminal
                and self.trajectory is not None and self.trajectory.goal is not None)
            if not message.pass_through and self._terminal_reference_sequence is None:
                self._terminal_reference_sequence = self.sequence
            message.guard_on_arrival = hold_guard and not message.pass_through
        self.reference_pub.publish(message)

    # 先验证会话并处理取消确认，再允许当前任务报告更新决策状态。
    def _on_control_report(self, message):
        if (message.control_session != self.peers['control'].session
                or message.planner_session != self.session):
            self.counters['stale_control_reports'] += 1
            return
        # A later goal or cancellation must not hide a real zero ACK for an
        # earlier cancellation. Only current-task reports may update status.
        self._resolve_cancellations(message)
        if message.task_id != self.task_id:
            self.counters['stale_control_reports'] += 1
            return
        if self.motion_mode == 'BRAKE' and message.task_finished:
            if (message.state != 'STOPPED' or message.reference_sequence <= 0
                    or message.reference_sequence > self.sequence
                    or message.left != 0. or message.right != 0. or message.lateral != 0.):
                self.counters['stale_control_reports'] += 1
                return
        if self.motion_mode == 'HOLD' and message.task_finished:
            # Delayed terminal navigation reports cannot close persistent guard.
            self.counters['stale_control_reports'] += 1
            return
        if self.motion_mode == 'TRANSLATE' and message.task_finished:
            # 平移完成必须是到位停稳后的零推力回报，且对应已发出的参考。
            if (message.state != 'GOAL_REACHED' or message.reference_sequence <= 0
                    or message.reference_sequence > self.sequence
                    or message.left != 0. or message.right != 0. or message.lateral != 0.):
                self.counters['stale_control_reports'] += 1
                return
        if message.state in ('GUARDING', 'GUARD_BRAKING', 'GUARD_BLOCKED') and self.motion_mode == 'NAVIGATE':
            if (not self.guard_on_arrival or self.route_progress is None
                    or not self.route_progress.terminal
                    or self._terminal_reference_sequence is None
                    or not self._terminal_reference_sequence <= message.reference_sequence <= self.sequence
                    or message.task_finished or message.clock_reset):
                self.counters['stale_control_reports'] += 1
                return
            self.route_progress.finish()
            self._snapshot_route_progress()
            self.route_progress = None
            self.motion_mode, self.mode, self.reason = 'HOLD', 'GUARDING', ''
            self.version += 1
            self.worker.invalidate()
            self.trajectory = None
            self.route = np.empty((0, 3))
            self._publish_global_path(self.get_clock().now().to_msg())
            self.trajectory_pub.publish(make_path(self.route, self.frame, self.get_clock().now().to_msg()))
            self._publish_reference()
        if self.guard_on_arrival and self.guard is None and message.task_finished:
            # An older/non-guard-capable controller must not silently turn a
            # persistent task into an ordinary completed voyage.
            self.counters['unexpected_guard_completion'] += 1
            return
        if (message.task_finished and self.track is not None and self.goal is not None
                and self.motion_mode == 'NAVIGATE' and not message.clock_reset):
            # 目标跟踪：航控到点结束只是换阶段，整项任务一直执行到时长用完、取消、停船或新任务。
            if not 0 < message.reference_sequence <= self.sequence:
                self.counters['stale_control_reports'] += 1
                return
            self.control_report, self.control_report_wall = message, time.monotonic()
            self._track_arrived()
            return
        if message.task_finished and self.route_progress is not None:
            if (not self.route_progress.terminal or self._terminal_reference_sequence is None
                    or message.reference_sequence < self._terminal_reference_sequence
                    or message.reference_sequence > self.sequence):
                self.counters['stale_control_reports'] += 1
                return
        self.control_report, self.control_report_wall = message, time.monotonic()
        if message.clock_reset:
            self._reset_task('CLOCK_RESET', 'Simulation clock moved backwards', clear_inputs=True)
        elif message.task_finished and self.motion_mode == 'BRAKE':
            self._reset_task('STOPPED', 'Measured low speed and yaw rate confirmed; thrust is zero')
        elif (message.task_finished and self.goal is not None and self.berth_task is not None
              and self.berth_task.phase == 'APPROACH'):
            # 靠泊航渡段到点：整项任务还没完成，等细代价地图就位后接着做矢量平移。
            if self.route_progress is not None:
                self.route_progress.finish()
            self._enter_prepare()
        elif message.task_finished and self.goal is not None and self._unberth_turn_pending():
            # 离泊平移到点，要转到的艏向与平移保持的艏向差得多：在离泊点原地转艏，转完停稳才算完成。
            self.berth_task.turning = True
            self._enter_prepare()
        elif message.task_finished and self.goal is not None and self.guard is not None:
            # 绕圆、随漂值守：到点停稳只是换阶段，整项任务一直执行到取消、停船或新任务。
            self._guard_arrived()
        elif message.task_finished and self.goal is not None:
            if self.route_progress is not None:
                self.route_progress.finish()
            self._reset_task('GOAL_REACHED')
        elif (message.revoke_reference and message.reference_sequence == self.sequence
              and self.motion_mode == 'NAVIGATE'):
            self.trajectory = None
            self.route = np.empty((0, 3))
            self.mode, self.reason = message.state, message.reason
            self._publish_global_path(self.get_clock().now().to_msg())
            self._publish_reference()

    # 每个取消请求分别核对任务号、最低参考序号和三路零推力，不能用后续取消替代先前确认。
    def _resolve_cancellations(self, report=None):
        pending = []
        for task, sequence, deadline, future in self.cancel_waiters:
            acknowledged = (report is not None and report.task_id == task
                            and report.reference_sequence >= sequence
                            and report.left == report.right == report.lateral == 0.)
            if acknowledged or time.monotonic() >= deadline:
                if not future.done():
                    future.set_result(bool(acknowledged))
            else:
                pending.append((task, sequence, deadline, future))
        self.cancel_waiters = pending

    # 稳态定时回调处理时间倒退、参数、里程计、规划结果、参考重发与取消超时。
    def _tick(self):
        now = self.now_seconds()
        if now < self.last_clock - 1e-6:
            self._reset_task('CLOCK_RESET', 'Simulation clock moved backwards', clear_inputs=True)
            self.counters['clock_resets'] += 1
        self.last_clock = now
        self._apply_parameters()
        self._consume_odom()
        self._update_route_progress()
        self._update_guard()
        self._update_track()
        self._update_costmap_profile()
        self._advance_prepare()
        self._consume_plan()
        self._publish_reference(changed=False)
        self._resolve_cancellations()
        if time.perf_counter() - self.last_status_wall >= 1.:
            self._publish_status()

    # 汇总自身和新鲜控制报告的统计信息，发布 JSON 导航状态便于运行观察。
    def _publish_status(self):
        self.last_status_wall = time.perf_counter()
        # 档位随状态每秒重发一次，感知中途重启后也能重新拿到。
        self.profile_pub.publish(String(data=self.costmap_profile))
        self.counters['pending_replacements'] = self.worker.replaced
        metrics, counters, process = self.statistics()
        mode, reason = self.mode, self.reason
        control_process = {}
        report = self.control_report
        if report is not None and time.monotonic() - self.control_report_wall <= PEER_TIMEOUT:
            try:
                metrics.update(json.loads(report.metrics_json or '{}'))
                counters.update(json.loads(report.counters_json or '{}'))
                control_process = json.loads(report.process_json or '{}')
            except (ValueError, TypeError):
                self.counters['invalid_control_statistics'] += 1
            if self.goal is not None or self.motion_mode == 'BRAKE':
                if report.state != 'WAITING_REFERENCE' or self.trajectory is not None or not reason:
                    mode, reason = report.state, report.reason
        guard = self.guard
        if guard is not None and guard.phase != 'ROUTE' and self.goal is not None:
            # 绕圆、随漂进入值守后对外一律报 GUARDING（航路适配器据此确认到达、发 0052），原因里带上阶段；
            # 当前这段的航控状态不是正常航行时（如受阻、等参考）也附上。
            current = report is not None and report.task_id == self.task_id
            detail = '' if not current or mode in (guard.phase, 'NAVIGATING') else f'; {mode}: {reason}'
            mode, reason = 'GUARDING', f'{guard.phase}: {guard.reason}{detail}'
        track = self.track
        if track is not None and self.goal is not None:
            # 目标跟踪对外一律报 TRACKING，原因里带上阶段；当前这段不是正常航行时（如无路、等参考）也附上。
            detail = '' if mode in ('TRACKING', 'NAVIGATING') else f'; {mode}: {reason}'
            mode, reason = 'TRACKING', f'{track.phase}: {track.reason}{detail}'
        if (self.goal is not None or self.motion_mode == 'BRAKE') and not self.peers_ready('control', 'perception'):
            mode, reason = 'WAITING_MODULE', 'Waiting for onboard modules'
        self.status_pub.publish(String(data=json.dumps(dict(
            state=mode, reason=reason, version=self.version, stamp=self.now_seconds(),
            request_id=self.request_id, task_id=self.accepted_task_id,
            current_task_id=self.task_id,
            motion_mode=self.motion_mode, guard_on_arrival=self.guard_on_arrival,
            guard_heading_enabled=self.guard_heading_enabled, guard_heading=self.guard_heading,
            guard=None if guard is None else guard.summary(),
            track=None if track is None else track.summary(),
            desired_speed_mps=self.desired_speed_mps,
            # 时间航渡：下一个限时点的预计滞后（秒，正为晚到）；普通航路为 None。
            schedule=None if self._active_schedule() is None else dict(lag_s=self.schedule_lag),
            costmap_profile=self.costmap_profile,
            berth=None if self.berth_task is None else dict(
                operation=self.berth_task.operation, phase=self.berth_task.phase,
                berth=self.berth_task.berth, approach=self.berth_task.approach),
            avoidance=self._avoidance_summary(),
            **self.route_summary,
            controller=self.controller_name, goal=self.goal, metrics=metrics, counters=counters,
            process=process, modules={'decision': self.session, 'control': self.peers['control'].session,
                                      'perception': self.peers['perception'].session,
                                      'control_process': control_process}))))

    # 退出时发停用参考、结束未完成取消请求，并关闭规划执行器。
    def destroy_node(self):
        if self.context.ok():
            self._reset_task('SHUTDOWN')
        for _, _, _, future in self.cancel_waiters:
            if not future.done():
                future.set_result(False)
        self.worker.close()
        return super().destroy_node()


def main(args=None):
    run_node(DecisionNode, args)
