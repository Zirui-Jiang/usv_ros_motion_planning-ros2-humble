"""0211 航路适配节点：把完整 points 提交到 NavigateRoute；带泊位位姿的 0212 提交到靠离泊服务 Berth；
0254 完整航路按当前船位回 0255 当前航段。"""
from datetime import datetime
import json
import math
import time
from collections import deque
from dataclasses import replace

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rcl_interfaces.msg import ParameterDescriptor
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import String
from std_srvs.srv import Trigger
from usv_navigation_interfaces.msg import RouteWaypoint as RouteWaypointMessage
from usv_navigation_interfaces.srv import Berth, NavigateRoute, StopNavigation, TrackTarget
from common.geodesy import GeoReference

from .berth_task import BERTH_TASK_TYPES, UNBERTH_TASK_TYPES, parse_berth
from .envelope import SEND_PLATFORM
from .leg_state import LegBook
from .route_locate import locate_vessel, make_segment_report, parse_full_route
from .keepout import keepout_containing, segment_hits_keepouts
from .route_task import (END_DRIFT, END_GUARD_TYPES, GUARD_CIRCLE, GUARD_DRIFT, MODIFY_ROUTE, modify_resume_index,
                         parse_position_hold, parse_route, parse_task_terminate)
from .single_leg import KNOT_TO_METRES_PER_SECOND, make_completion, make_progress
from .stop_task import StopExecution
from .track_task import parse_track
from .task_feedback import (BERTHING, EXECUTION_ARRIVE_BERTH, EXECUTION_BERTH, EXECUTION_DYNAMIC_POSITIONING, EXECUTION_UNBERTH, GUARDING,
                            PATH_TRACKING, POSITION_HOLD, TARGET_TRACKING, TASK_FINISHED, TASK_RUNNING,
                            EXECUTION_TRACK_TARGET, make_execution, make_track_feedback, make_track_path,
                            make_hold_feedback, make_path_feedback, make_permission, make_platform_status,
                            make_receipt, RouteRemaining,
                            make_route_execution, make_trajectory_feedback, route_remaining, track_error)


NAVIGATION_STATUS_FRESHNESS = 2.5
# 禁航区发给 usv_ladds_rx 后等这么多秒再提交航线：代价地图 2 Hz 更新，决策 5 Hz 规划。
KEEPOUT_SETTLE = 2.0
# 离泊用到船位时（不带泊位中心或不带 berthHeading），船位须在这么多秒内更新过；不带泊位中心时以船位为泊位，
# 离泊点离船须在决策平移服务允许的 0.5～30 米内。
VESSEL_POSE_FRESHNESS = 2.0
UNBERTH_TRANSLATION_RANGE = (0.5, 30.0)
# 0254 到达时没有新鲜船位就先挂起，这么多秒内等到新鲜船位再回 0255，超时放弃并告警。
FULL_ROUTE_POSE_WAIT = 10.0
# 船离匹配到的航线边超过这么多米仍回 0255，但告警：多半是船已远离航线，或 0254 不是本船的航线。
FULL_ROUTE_OFF_ROUTE_WARNING = 100.0
# 前进速度不低于该值（米/秒）时才用艏向区分往返航线的去程和返程；低速、倒车时艏向不代表航迹方向。
FULL_ROUTE_HEADING_SPEED = 0.5
# 0211 值守类型 → 决策航路请求的值守方式（绕圆、随漂）；没带值守类型时为定点保持。
GUARD_REQUEST_MODES = {GUARD_CIRCLE: NavigateRoute.Request.GUARD_ORBIT, GUARD_DRIFT: NavigateRoute.Request.GUARD_DRIFT}


# 0211 航路适配：把完整 points 提交到 NavigateRoute。
class RouteNode(Node):
    def __init__(self):
        super().__init__('usv_ladds_route')
        defaults = dict(origin_latitude=30.5453, origin_longitude=114.392931,
                        map_frame='otter/map', navigation_namespace='/otter',
                        receive_topic='/ladds/rx', transmit_topic='/ladds/tx',
                        progress_topic='/ladds/progress_tx',
                        stop_receive_topic='/ladds/stop_rx',
                        berth_receive_topic='/ladds/berth_rx',
                        full_route_receive_topic='/ladds/full_route_rx',
                        segment_topic='/ladds/segment_tx',
                        status_topic='/ladds/task_status', service_timeout=5.0,
                        topic_tx_topic='/ladds/topic_tx', track_error_alarm_distance=50.0,
                        position_hold_receive_topic='/ladds/position_hold_rx',
                        terminate_receive_topic='/ladds/terminate_rx',
                        track_receive_topic='/ladds/track_rx', track_target_prefix='b',
                        position_hold_topic='/ladds/position_hold', position_hold_speed=4.0,
                        keepout_topic='/ladds/keepout', keepout_margin=5.0,
                        drive_mode=0, control_permission=6,
                        guard_min_radius=10.0, waypoint_radius=1.5)
        values = {k: self.declare_parameter(
            k, v, ParameterDescriptor(read_only=True)).value for k, v in defaults.items()}
        self.origin = GeoReference(values['origin_latitude'], values['origin_longitude'])
        self.frame = values['map_frame']
        if not self.frame:
            raise ValueError('map_frame is empty')
        namespace = values['navigation_namespace'].rstrip('/')
        self.client = self.create_client(
            NavigateRoute, namespace + '/navigation/navigate_route')
        # 带泊位中心和泊位艏向的 0212 走矢量平移靠离泊服务；应答字段与 NavigateRoute 相同。
        self.berth_client = self.create_client(Berth, namespace + '/navigation/berth')
        # 0221 目标跟踪走决策的目标跟踪服务；应答字段与 NavigateRoute 相同。
        self.track_client = self.create_client(TrackTarget, namespace + '/navigation/track_target')
        # 0141 的批号换成决策目标列表里的编号时加的前缀：usv_ladds_targets 把批号 7 发成 "b7"。
        self.track_target_prefix = str(values['track_target_prefix'])
        self.cancel_client = self.create_client(Trigger, namespace + '/cancel_navigation')
        self.stop_client = self.create_client(StopNavigation, namespace + '/navigation/stop')
        self.tx = self.create_publisher(String, values['transmit_topic'], 10)
        self.progress_tx = self.create_publisher(String, values['progress_topic'], 10)
        self.segment_tx = self.create_publisher(String, values['segment_topic'], 10)
        # 0001、0012、0234、0236、0237、0612 走 usv_ladds_tx 的通用发送通道。
        self.topic_tx = self.create_publisher(String, values['topic_tx_topic'], 10)
        # 0612 推进设备权限状态：本系统不知道真实的控制权归属，按参数固定上报，默认 0 无人、6 自主；先校验一遍。
        self.permission = make_permission(SEND_PLATFORM, values['drive_mode'], values['control_permission'])
        self.track_error_alarm_distance = float(values['track_error_alarm_distance'])
        # 0331 定点位控：开过去的航速（节，报文不带航速）；已到点、正在保持的任务；把保持目标告诉 CCS 适配节点的话题。
        self.position_hold_speed = float(values['position_hold_speed'])
        if not math.isfinite(self.position_hold_speed) or self.position_hold_speed <= 0:
            raise ValueError('position_hold_speed must be a positive finite number')
        self.holding_record = None
        # 0211 绕圆值守、随漂值守的最小半径（米）：报文给的 guardingRadius 比它小时按它执行。绕圆、随漂回位的航速
        # 用 position_hold_speed；报文不给半径时由决策参数 navigation.guard_radius 决定。
        self.guard_min_radius = float(values['guard_min_radius'])
        if not math.isfinite(self.guard_min_radius) or self.guard_min_radius <= 0:
            raise ValueError('guard_min_radius must be a positive finite number')
        # 当前任务的禁航区：锁存发给 usv_ladds_rx 画进障碍栅格；是哪次执行的、什么时候发的（等它进代价地图再提交）。
        self.keepout_tx = self.create_publisher(String, values['keepout_topic'], QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.keepout_key = ()
        # 禁航区向外扩的距离（米）：画进栅格时扩，航点落在扩出的范围里也拒收。要大于船宽的一半和跟线误差。
        self.keepout_margin = float(values['keepout_margin'])
        if not math.isfinite(self.keepout_margin) or self.keepout_margin < 0:
            raise ValueError('keepout_margin must be a non-negative finite number')
        self.keepout_owner = None
        self.keepout_at = float('-inf')
        self.hold_tx = self.create_publisher(String, values['position_hold_topic'], 10)
        self.create_subscription(String, values['position_hold_receive_topic'], self._receive_position_hold, 10)
        # 0235 任务终止：收到终止后，正在执行的任务要等决策受理过（有任务号）才能取消，这期间记着；
        # terminating 是已经发出取消、正在等确认的那次执行。
        self.terminate_pending = False
        self.terminating = None
        self.create_subscription(String, values['terminate_receive_topic'], self._receive_terminate, 10)
        self.create_subscription(String, values['track_receive_topic'], self._receive_track, 10)
        # 0236 的命令流水号：0211 不带它，本节点自增，0~65535 循环。
        self.command_number = 0
        # 决策当前的局部路径（地图坐标），0237 上报；任务结束后不再用。
        self.local_path = ()
        self.create_subscription(Path, namespace + '/local_trajectory', self._on_local_path, 1)
        self.status_pub = self.create_publisher(String, values['status_topic'], 10)
        self.create_subscription(String, values['receive_topic'], self._receive, 10)
        self.create_subscription(String, values['stop_receive_topic'], self._receive_stop, 10)
        self.create_subscription(String, values['berth_receive_topic'], self._receive_berth, 10)
        self.create_subscription(String, values['full_route_receive_topic'],
                                 self._receive_full_route, 10)
        # 还没回 0255 的 0254：(航路, 收到时刻)；新的 0254 替换旧的。
        self.pending_full_route = None
        self.create_subscription(String, namespace + '/navigation_status', self._navigation, 10)
        # 导航用的船位和艏向 (x, y, yaw)（LaDDS 联调时由 0411 解出）；用于离泊（不带泊位中心时以船位为泊位，
        # 不带 berthHeading 时离泊后的艏向取当前艏向，到点不转）和 0254 定位所在航段。
        self.vessel_pose = None
        self.vessel_pose_at = float('-inf')
        # 船的前进速度（米/秒），0254 定位时判断艏向能否代表航迹方向。
        self.vessel_speed = 0.
        self.create_subscription(Odometry, namespace + '/odom', self._odometry,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.book = LegBook()
        self.future = None
        self.submitted_at = 0.
        self.submitted_status_serial = 0
        self.retry_after_status_serial = 0
        self.navigation_status_serial = 0
        self.navigation_status_at = float('-inf')
        self.navigation_session = ''
        self.retired_navigation_sessions = deque(maxlen=8)
        self.waiting_record = None
        self.navigation_status = {}
        self.cancel_future = None
        self.cancel_required = False
        self.cancel_record = None
        self.cancel_generation = 0
        self.cancel_started_at = 0.
        self.cancel_retry_at = 0.
        self.cancel_timed_out = False
        self.cancel_session = ''
        self.stop_record = None
        self.stop_futures = set()
        self.stop_submitted_at = 0.
        self.stop_retry_at = 0.
        self.service_timeout = float(values['service_timeout'])
        if not 0 < self.service_timeout <= 60:
            raise ValueError('service_timeout must be in (0, 60] seconds')
        self.waypoint_radius = float(values['waypoint_radius'])
        if not math.isfinite(self.waypoint_radius) or self.waypoint_radius <= 0:
            raise ValueError('waypoint_radius must be a positive finite number')
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.5, self._tick, clock=self.steady_clock)
        self.create_timer(1., self._report_second, clock=self.steady_clock)
        self.last_warning = ('', 0.)
        self.get_logger().info(
            f'0211 route adapter: ENU origin {self.origin.latitude}, '
            f'{self.origin.longitude}; frame={self.frame}; speed unit=knots; '
            f'waypoint radius={self.waypoint_radius} m; '
            'configure DDS receive=0211+0331+0332+0235+0212+0221+0254 and send=0052+0053+0255; '
            '0212 with berthCenterLat/Lon and berthHeading runs as vector berthing; '
            '0254 is answered once with 0255 from the current pose and starts no navigation; '
            'each received 0211 or 0212 starts a new execution, so send once per execution')

    def _notice(self, state, reason='', record=None):
        data = dict(state=state, reason=reason)
        if record is not None:
            points = record.leg.points
            count = len(points)
            # 航路修改跳过的点算已走过；决策的序号从提交的第一个点数起。
            first = record.first_index
            index, passed = first, first
            radius = self.waypoint_radius
            status = self._correlated_status(record)
            if status is not None:
                candidate_index = status.get('waypoint_index')
                candidate_passed = status.get('passed_waypoints')
                candidate_radius = status.get('waypoint_radius')
                if type(candidate_index) is int and 0 <= candidate_index <= count - first:
                    index = first + candidate_index
                if type(candidate_passed) is int and 0 <= candidate_passed <= count - first:
                    passed = first + candidate_passed
                if (type(candidate_radius) in (int, float)
                        and math.isfinite(candidate_radius) and candidate_radius > 0):
                    radius = float(candidate_radius)
            target = points[min(index, count - 1)]
            data.update(travelId=record.leg.travel_id, request_id=record.request_id,
                        target_x=target.x, target_y=target.y,
                        desired_speed_mps=target.speed_mps,
                        waypoint_count=count, waypoint_index=index,
                        current_waypoint=min(index + 1, count),
                        passed_waypoints=passed, waypoint_radius=radius,
                        planner_session=record.planner_session, task_id=record.task_id)
            data.update(taskType=getattr(record.leg, 'task_type', 16),
                        protocol=getattr(record.leg, 'protocol', '0211'),
                        task_finish=getattr(record.leg, 'task_finish', 1),
                        guard_on_arrival=getattr(record.leg, 'guard_on_arrival', False),
                        guard_heading_yaw=getattr(record.leg, 'guard_heading', None),
                        guard_type=getattr(record.leg, 'guard_type', None),
                        guard_radius=getattr(record.leg, 'guard_radius', None),
                        warnings=list(getattr(record.leg, 'warnings', ())))
        elif self.stop_record is not None:
            data.update(protocol='0332', request_id=self.stop_record.request_id,
                        planner_session=self.stop_record.planner_session,
                        task_id=self.stop_record.task_id)
        self.status_pub.publish(String(data=json.dumps(data, ensure_ascii=False)))
        if record is not None:
            self._log_task_state(record, state, reason)
            self._report_task_state(record, state)

    # 任务被决策受理、拒绝或中途结束时各写一条日志（每次执行每种状态只写一次）：/ladds/task_status 不落盘，
    # 0212、0331 被拒时也不回 0001，过后只能靠日志查原因（2026-11-12 联调：0212 泊位坐标错，船不动却查不到原因）。
    def _log_task_state(self, record, state, reason):
        if state not in ('ACTIVE', 'REJECTED', 'ABORTED', 'COMPLETED'):
            return
        logged = record.__dict__.setdefault('logged_states', set())
        if state in logged:
            return
        logged.add(state)
        leg = record.leg
        text = (f"{getattr(leg, 'protocol', '0211')} 任务（taskType {getattr(leg, 'task_type', 16)}，"
                f"travelId {leg.travel_id}，taskId {getattr(leg, 'echo_task_id', None)}）")
        if state == 'ACTIVE':
            self.get_logger().info(f'{text}已被决策受理，开始执行')
        elif state == 'COMPLETED':
            self.get_logger().info(f'{text}已完成')
        else:
            self.get_logger().warning(
                f"{text}{'被决策拒绝' if state == 'REJECTED' else '中途结束'}：{reason or record.reason or '没有给出原因'}")

    # 最新导航状态属于这次执行时才返回它，航点进度只能取自同一会话、请求和任务。
    # 航路修改只提交了没走过的点，决策的航点数是它们的个数。
    def _correlated_status(self, record):
        status = self.navigation_status
        modules = status.get('modules') if isinstance(status, dict) else None
        correlated = (
            isinstance(modules, dict)
            and modules.get('decision') == record.planner_session
            and status.get('request_id') == record.request_id
            and (record.task_id < 0 or status.get('task_id') == record.task_id)
            and status.get('waypoint_count') == len(record.leg.points) - record.first_index
        )
        return status if correlated else None

    # 0053：航点进度前进时发一次，taskIndex 取决策确认的 waypoint_index。
    def _report_progress(self, record):
        """Send 0053 when this 0211 execution's confirmed waypoint index advances.

        Decision's ``waypoint_index`` already counts mandatory points reached by
        actual odometry and becomes ``count`` at final arrival or guard takeover.
        """
        if getattr(record.leg, 'protocol', '0211') != '0211':
            return
        status = self._correlated_status(record)
        if status is None:
            return
        index = status.get('waypoint_index')
        # 循环寻迹换了一遍：航点序号从头数，0053 的 taskIndex 回到 0。
        lap = status.get('loop_index')
        if type(lap) is int and lap != record.loop_index:
            record.loop_index, record.progress_index = lap, -1
        if type(index) is not int:
            return
        # 航路修改：taskIndex 接着原航线数，跳过的点算已抵达。
        index += record.first_index
        if not record.progress_index < index <= len(record.leg.points):
            return
        record.progress_index = index
        # 裸 JSON，发到 LaDDS 0053 前由 usv_ladds_tx 套 head/content。
        self.progress_tx.publish(String(
            data=json.dumps(make_progress(record.leg, index), ensure_ascii=False)))

    # 把业务对象发到通用发送通道；usv_ladds_tx 补 head 后发到 LaDDS 主题。给了 leg 且任务报文带 taskId 时原样带回。
    def _publish_topic(self, topic, content, leg=None):
        task_id = getattr(leg, 'echo_task_id', None)
        if task_id is not None:
            content = dict(content, taskId=task_id)
        self.topic_tx.publish(String(data=json.dumps(dict(topic=topic, content=content), ensure_ascii=False)))

    # 按任务状态发一次性报文：决策受理时发 0001（接收）、0236 和第一包 0234；拒收、撤销发 0001（拒绝）；
    # 开始过的任务结束时再发一包 0234。决策因 BUSY 拒绝且没有更新的航线排队时还会重试，这时什么都不发；
    # 提交结果未知（SUBMIT_UNKNOWN）时也不发，等有了结果再说。
    def _report_task_state(self, record, state):
        hold = getattr(record.leg, 'protocol', '0211') == '0331'
        started = state in ('ACTIVE', 'COMPLETED')
        # 0331 到点（COMPLETED）只是开始保持，任务要等新任务或 0332 才结束。
        ended = state in ('ABORTED', 'REJECTED') or (state == 'COMPLETED' and not hold)
        if ended or (state == 'COMPLETED' and hold):
            self._release_keepouts(record)
        if (state == 'REJECTED' and record.reason.upper().startswith('BUSY') and record.task_id < 0
                and self.waiting_record is None):
            return
        if not record.receipt_sent:
            if not started and not ended:
                return
            record.receipt_sent = True
            is_route = getattr(record.leg, 'protocol', '0211') == '0211'
            tracking = getattr(record.leg, 'protocol', '0211') == '0221'
            if is_route or tracking:
                self._publish_topic('0001', make_receipt(started), record.leg)
            if started:
                record.started = True
                record.started_wall = time.time()
                if self.vessel_pose is not None and record.start_position is None:
                    record.start_position = self.vessel_pose[:2]
                if is_route and self._task_type(record) == PATH_TRACKING:
                    self._send_path_feedback(record)
                if hold:
                    self._send_hold_feedback(record)
                if tracking:
                    self._send_track_feedback(record)
                self._send_execution(record)
        if ended and record.started and not record.finish_reported:
            record.finish_reported = True
            self._send_execution(record, finished=True)
            self.local_path = ()
            self._clear_route_feedback(record, state == 'COMPLETED')
            self._clear_track_feedback(record)
            if hold:
                self._publish_hold_target({})

    # 拒收的情况：航点（或泊位）离禁航区不到外扩距离，规划到不了；船已经在禁航区里，规划出不来。
    # 船在外扩的范围里、但不在禁航区本身里时只告警：有可能规划不出路线，先试。
    def _keepout_problem(self, leg):
        keepouts = getattr(leg, 'keepouts', ())
        if not keepouts:
            return ''
        margin = self.keepout_margin
        # 0221 目标跟踪的 points 只是占位点，不是要去的地方。
        points = () if getattr(leg, 'track', None) is not None else leg.points
        for index, point in enumerate(points):
            inside = keepout_containing(point.x, point.y, keepouts, margin)
            if inside is not None:
                return f'points[{index}] is within {margin:g} m of keep-out area {inside}'
        berth = getattr(leg, 'berth', None)
        if berth is not None and not berth.at_vessel:
            inside = keepout_containing(berth.x, berth.y, keepouts, margin)
            if inside is not None:
                return f'the berth is within {margin:g} m of keep-out area {inside}'
        position = self._fresh_position()
        if position is None:
            return ''
        inside = keepout_containing(position[0], position[1], keepouts)
        if inside is not None:
            return f'the vessel is inside keep-out area {inside}'
        near = keepout_containing(position[0], position[1], keepouts, margin)
        if near is not None:
            self._warning(f'船离禁航区 {near} 不到 {margin:g} 米（keepout_margin），可能规划不出路线')
        return ''

    # 把这次执行的禁航区发给 usv_ladds_rx（内容变了才发）；返回是否已发出超过 KEEPOUT_SETTLE 秒，即代价地图应已更新。
    def _keepouts_settled(self, record):
        keepouts = tuple(getattr(record.leg, 'keepouts', ()))
        if keepouts != self.keepout_key:
            self.keepout_tx.publish(String(data=json.dumps(dict(
                polygons=[list(map(list, polygon)) for polygon in keepouts], margin=self.keepout_margin))))
            self.keepout_key, self.keepout_at = keepouts, time.monotonic()
        if keepouts:
            self.keepout_owner = record.request_id
        return not keepouts or time.monotonic() - self.keepout_at >= KEEPOUT_SETTLE

    # 这次执行结束（或 0331 到点开始保持）时撤销它的禁航区；已换成别的执行的不动。
    def _release_keepouts(self, record):
        if self.keepout_key and self.keepout_owner == record.request_id:
            self.keepout_tx.publish(String(data=json.dumps(dict(polygons=[], margin=self.keepout_margin))))
            self.keepout_key, self.keepout_owner = (), None

    # 任务种类（0236 的任务类型编码）：0212 为离靠泊，0211 的 0x50 为定点值守，其余为路径跟踪。
    def _task_type(self, record):
        leg = record.leg
        if getattr(leg, 'protocol', '0211') == '0331':
            return POSITION_HOLD
        if getattr(leg, 'protocol', '0211') == '0212':
            return BERTHING
        if getattr(leg, 'protocol', '0211') == '0221':
            return TARGET_TRACKING
        # 带 endType 1、2 的航渡到终点后已转成值守，不再按路径跟踪上报。
        if self._switched(record):
            return GUARDING
        return GUARDING if getattr(leg, 'task_type', 16) == 80 else PATH_TRACKING

    # 航渡按 endType 转成随漂值守或定点位控之后为 True（终点到达已确认）。
    def _switched(self, record):
        return getattr(record.leg, 'end_type', None) in END_GUARD_TYPES and record.arrival_confirmed

    # 0234、0236 的当前任务类型（1110 版编码；0236 按前端要求也用它）：0331 报 48 动力定位，0212 报 63 抵泊 / 64 离泊 / 65 靠泊（旧编码的报文也换成新编码），
    # 0211 原样报它的 taskType；航渡按 endType 转成随漂值守后报 80，转成定点位控后报 48。
    def _execution_type(self, record, switched=None):
        leg = record.leg
        protocol = getattr(leg, 'protocol', '0211')
        if self._switched(record) if switched is None else switched:
            return 80 if leg.end_type == END_DRIFT else EXECUTION_DYNAMIC_POSITIONING
        if protocol == '0331':
            return EXECUTION_DYNAMIC_POSITIONING
        if protocol == '0221':
            return EXECUTION_TRACK_TARGET
        task_type = getattr(leg, 'task_type', 16)
        if protocol == '0212':
            if task_type in UNBERTH_TASK_TYPES:
                return EXECUTION_UNBERTH
            return EXECUTION_BERTH if task_type in BERTH_TASK_TYPES else EXECUTION_ARRIVE_BERTH
        return task_type

    # 路径跟踪任务结束（到达、取消、被替换、停船）时把前端显示的航线清掉（2026-11-12 前端要求）：发一包不带点的
    # 0236（taskState 2，全局航线）和一包不带点的 0237（局部航线）。0235 终止的那包 0236 由取消确认后发，这里不重复。
    # switched：航渡按 endType 转成值守的那一刻也清一次（这时任务种类已不是路径跟踪）。
    def _clear_route_feedback(self, record, completed, switched=False):
        leg = record.leg
        if getattr(leg, 'protocol', '0211') != '0211' or (self._task_type(record) != PATH_TRACKING and not switched):
            return
        # 被排队中的新任务替换时不清：新任务受理时的 0236 会换掉航线，这里再发一包旧任务的 0236 会被前端当成对新任务的回复。
        if self.waiting_record is not None:
            return
        if record is not self.terminating:
            self._send_path_feedback(record, TASK_FINISHED)
        platform = getattr(leg, 'platform', None)
        remaining = RouteRemaining(max(len(leg.points) - 1, 0) if completed else self._target_index(record),
                                   0., 0., 0., 0., 100 if completed else 0)
        self._publish_topic('0237', make_route_execution(
            remaining, datetime.now(), (), 0., self.origin, SEND_PLATFORM if platform is None else platform), leg)

    # 0211 的 0236：时间航渡（taskType 20）用轨迹跟踪形式，带受理时刻和各点的到达耗时；其余用路径跟踪形式。
    # 任务结束（taskState 2）的那包不带路径点，前端据此清掉全局航线。
    def _send_path_feedback(self, record, task_state=TASK_RUNNING):
        leg = record.leg
        platform = getattr(leg, 'platform', None)
        platform = SEND_PLATFORM if platform is None else platform
        points = () if task_state == TASK_FINISHED else leg.points
        if getattr(leg, 'timed', False):
            content = make_trajectory_feedback(
                points, self.command_number, platform, self.origin, record.started_wall or time.time(),
                task_state, self._execution_type(record, switched=False))
        else:
            content = make_path_feedback(
                points, self.command_number, platform,
                self.waypoint_radius, self.origin, time.time(), task_state,
                self._execution_type(record, switched=False), getattr(leg, 'loop_count', 1))
        self._publish_topic('0236', content, leg)
        self.command_number = (self.command_number + 1) % 65536

    # 0221 的 0236（目标跟踪形式）：批号、跟踪距离、相对方位原样回下发的值。
    def _send_track_feedback(self, record, task_state=TASK_RUNNING):
        leg = record.leg
        order = leg.track
        platform = SEND_PLATFORM if leg.platform is None else leg.platform
        self._publish_topic('0236', make_track_feedback(
            order.batch, order.distance, order.bearing, self.command_number, platform, task_state,
            self._execution_type(record)), leg)
        self.command_number = (self.command_number + 1) % 65536

    # 0238 目标跟踪路径反馈：决策当前的局部路径和最近的规划耗时（决策状态里 planning_ms 的中位数）。
    def _send_track_path(self, record, path=None):
        leg = record.leg
        status = self._correlated_status(record)
        metrics = status.get('metrics') if status is not None else None
        planning = metrics.get('planning_ms') if isinstance(metrics, dict) else None
        elapsed = planning.get('p50') if isinstance(planning, dict) else None
        if type(elapsed) not in (int, float):
            elapsed = 0.
        platform = SEND_PLATFORM if leg.platform is None else leg.platform
        self._publish_topic('0238', make_track_path(
            self.local_path if path is None else path, elapsed, self.origin, platform), leg)

    # 目标跟踪任务结束（时长用完、目标丢失、取消、被替换、停船）时发一包结束的 0236 和一包不带点的 0238，前端据此清掉显示。
    # 0235 终止的那包 0236 由取消确认后发，被排队中的新任务替换时由新任务受理的 0236 顶替，这里都不重复发。
    def _clear_track_feedback(self, record):
        if getattr(record.leg, 'track', None) is None:
            return
        if self.waiting_record is None and record is not self.terminating:
            self._send_track_feedback(record, TASK_FINISHED)
        self._send_track_path(record, path=())

    # 时间航渡的点不带航速：0237 的航时和航速按决策当前给的航速估，没有时用船的实际航速；都太小时返回 None（这一拍不发）。
    def _timed_speed(self, record):
        status = self._correlated_status(record)
        speed = status.get('desired_speed_mps') if status is not None else None
        if type(speed) not in (int, float) or not math.isfinite(speed) or speed <= 0.:
            speed = abs(self.vessel_speed)
        return speed if speed > 1e-3 else None

    # 0331 的 0236；受理时把保持目标发给 CCS 适配节点（到点后它负责保持位置和艏向，主目录由决策的值守模式负责）。
    def _send_hold_feedback(self, record, task_state=TASK_RUNNING, publish_target=True):
        leg = record.leg
        point = leg.points[0]
        cmd_num = self.command_number if leg.cmd_num is None else leg.cmd_num
        platform = SEND_PLATFORM if leg.platform is None else leg.platform
        self._publish_topic('0236', make_hold_feedback(point, leg.hold_heading, cmd_num, platform, self.origin,
                                                       task_state, self._execution_type(record)), leg)
        if leg.cmd_num is None:
            self.command_number = (self.command_number + 1) % 65536
        if publish_target:
            self._publish_hold_target(dict(x=point.x, y=point.y, heading=leg.hold_heading))

    # 收到 0235 后发一次 0236（1111 版）：形式与受理时发的一样（0211 路径跟踪、0331 阵位保持），其余任务受理时
    # 本来就不发 0236，这里也不发。task_state 为 1 执行中（任务继续）或 2 结束（任务终止）。
    def _send_task_feedback(self, record, task_state):
        protocol = getattr(record.leg, 'protocol', '0211')
        if protocol == '0211' and self._task_type(record) == PATH_TRACKING:
            self._send_path_feedback(record, task_state)
        elif protocol == '0331':
            self._send_hold_feedback(record, task_state, publish_target=False)
        elif protocol == '0221':
            self._send_track_feedback(record, task_state)

    def _publish_hold_target(self, target):
        self.hold_tx.publish(String(data=json.dumps(target)))

    # 正在保持的 0331 结束（新任务、0332、决策重启）：发结束的 0234，撤销保持目标。
    def _end_hold(self):
        record, self.holding_record = self.holding_record, None
        if record is None or record.finish_reported:
            return
        record.finish_reported = True
        self._send_execution(record, finished=True)
        self._publish_hold_target({})

    # 决策确认的下一个航点（本航线的序号，从 0 起）；还没有属于这次执行的状态时为提交的第一个点。
    def _target_index(self, record):
        status = self._correlated_status(record)
        index = status.get('waypoint_index') if status is not None else None
        return record.first_index + (index if type(index) is int and index >= 0 else 0)

    # 船位新鲜时返回 (x, y)，否则 None。
    def _fresh_position(self):
        pose = self.vessel_pose
        if pose is None or time.monotonic() - self.vessel_pose_at > VESSEL_POSE_FRESHNESS:
            return None
        return pose[:2]

    # 0234：航迹误差过大报警只看路径跟踪；避碰机动时船是有意离开航线的，不报。
    def _send_execution(self, record, finished=False):
        points = record.leg.points
        index = self._target_index(record)
        status = self._correlated_status(record)
        avoidance = status.get('avoidance') if status is not None else None
        avoiding = isinstance(avoidance, dict) and bool(avoidance.get('active'))
        task_type = self._task_type(record)
        position = self._fresh_position()
        alarm = False
        if position is not None and task_type == PATH_TRACKING and not avoiding and not finished:
            # 循环寻迹第二遍起，第一段是从最后一个航点回第一个航点。航路修改后的第一段与决策一样，
            # 从受理时的船位连到第一个没走过的点，不从已走过的点连。
            first = record.first_index
            start = record.start_position if record.loop_index <= 1 else (points[-1].x, points[-1].y)
            error = track_error(points[first:], index - first, *position, start=start)
            alarm = error is not None and error > self.track_error_alarm_distance
            # 当前航段穿过禁航区时，绕开它而偏离原航线是有意的，不报。
            if alarm:
                previous = (points[index - 1].x, points[index - 1].y) if index > first else start
                target = (points[index].x, points[index].y) if index < len(points) else None
                if previous is not None and target is not None and segment_hits_keepouts(
                        previous, target, getattr(record.leg, 'keepouts', ()), self.keepout_margin):
                    alarm = False
        self._publish_topic('0234', make_execution(finished, self._execution_type(record),
                                                   min(index, len(points) - 1), alarm, avoiding), record.leg)

    # 每秒上报：0612 推进设备权限状态（一直发）；0053 当前航点（0211）、0234 执行情况、0237 航路执行情况（路径跟踪）
    # 只在任务执行中发，值守和 0331 到点后继续发 0234，直到它们被结束。
    def _report_second(self):
        self._publish_topic('0612', self.permission)
        # 0012 平台状态：转速按当前航速（节）估算，船位过期时按航速 0。
        speed = self.vessel_speed if self._fresh_position() is not None else 0.
        self._publish_topic('0012', make_platform_status(speed / KNOT_TO_METRES_PER_SECOND))
        record = self.book.active or self.holding_record
        if (record is None or not record.started
                or (record.state not in ('ACTIVE', 'GUARDING') and record is not self.holding_record)):
            return
        if self.vessel_pose is not None and record.start_position is None:
            record.start_position = self.vessel_pose[:2]
        if getattr(record.leg, 'protocol', '0211') == '0211':
            self.progress_tx.publish(String(data=json.dumps(
                make_progress(record.leg, max(record.progress_index, record.first_index, 0)), ensure_ascii=False)))
        self._send_execution(record)
        if self._task_type(record) == TARGET_TRACKING:
            self._send_track_path(record)
        position = self._fresh_position()
        if self._task_type(record) == PATH_TRACKING and position is not None:
            points = record.leg.points
            index = self._target_index(record)
            speed = None
            if getattr(record.leg, 'timed', False):
                speed = self._timed_speed(record)
                if speed is None:
                    return
            # 航路修改后受理时的船位在航线中间，完成度只按航点之间的总航程算。
            start = record.start_position if record.first_index == 0 else None
            remaining = route_remaining(points, index, *position, start=start, speed=speed)
            platform = getattr(record.leg, 'platform', None)
            self._publish_topic('0237', make_route_execution(
                remaining, datetime.now(), self.local_path,
                (speed or points[remaining.leg].speed_mps) / KNOT_TO_METRES_PER_SECOND, self.origin,
                SEND_PLATFORM if platform is None else platform), record.leg)

    def _on_local_path(self, message):
        self.local_path = tuple((item.pose.position.x, item.pose.position.y) for item in message.poses)

    def _warning(self, text):
        now = time.monotonic()
        if self.last_warning[0] != text or now - self.last_warning[1] >= 5:
            self.get_logger().warning(text)
            self.last_warning = (text, now)

    def _receive(self, message):
        try:
            leg = parse_route(message.data, self.origin)
        except (ValueError, TypeError) as error:
            self._notice('INVALID_TASK', str(error))
            self._warning(str(error))
            self._publish_topic('0001', make_receipt(False))
            return
        problem = self._keepout_problem(leg)
        if problem:
            self._notice('INVALID_TASK', problem)
            self._warning(f'0211 航线拒收：{problem}')
            self._publish_topic('0001', make_receipt(False), leg)
            return
        self._queue_route(self._guard_radius_checked(leg))

    # 绕圆、随漂的半径太小时船来回打转（随漂时到点判定的误差就可能超出半径），抬到 guard_min_radius 并告警。
    def _guard_radius_checked(self, leg):
        radius = getattr(leg, 'guard_radius', None)
        if getattr(leg, 'guard_type', None) is None or not radius or radius >= self.guard_min_radius:
            return leg
        return replace(leg, guard_radius=self.guard_min_radius, warnings=leg.warnings + (
            f'guardingRadius {radius:g} 米太小，按 {self.guard_min_radius:g} 米（guard_min_radius）执行',))

    def _receive_berth(self, message):
        """0212 靠离泊：与 0211 进同一条执行队列、互相替换；提交到哪个服务由 _client_for 决定。"""
        try:
            leg = parse_berth(message.data, self.origin)
        except (ValueError, TypeError) as error:
            self._notice('INVALID_TASK', str(error))
            self._warning(str(error))
            return
        problem = self._keepout_problem(leg)
        if problem:
            self._notice('INVALID_TASK', problem)
            self._warning(f'0212 靠离泊拒收：{problem}')
            return
        self._queue_route(self._resolve_unberth(leg))

    # 0221 目标跟踪：与 0211、0212 进同一条执行队列、互相替换。报文无效时回 0001 拒绝，不打断正在执行的任务。
    def _receive_track(self, message):
        try:
            leg = parse_track(message.data, self.origin)
        except (ValueError, TypeError) as error:
            self._notice('INVALID_TASK', str(error))
            self._warning(f'0221 目标跟踪报文无效，已丢弃：{error}')
            self._publish_topic('0001', make_receipt(False))
            return
        problem = self._keepout_problem(leg)
        if problem:
            self._notice('INVALID_TASK', problem)
            self._warning(f'0221 目标跟踪拒收：{problem}')
            self._publish_topic('0001', make_receipt(False), leg)
            return
        order = leg.track
        self.get_logger().info(
            f'收到 0221 目标跟踪：批号 {order.batch}，距离 {order.distance:g} 米，相对方位 {order.bearing:g} 度，'
            f'时长 {order.duration:g} 秒（0 为不限时）')
        self._queue_route(leg)

    def _odometry(self, message):
        pose = message.pose.pose
        q = pose.orientation
        yaw = math.atan2(2. * (q.w * q.z + q.x * q.y), 1. - 2. * (q.y * q.y + q.z * q.z))
        if all(map(math.isfinite, (pose.position.x, pose.position.y, yaw))):
            self.vessel_pose = (pose.position.x, pose.position.y, yaw)
            self.vessel_pose_at = time.monotonic()
            speed = message.twist.twist.linear.x
            self.vessel_speed = speed if math.isfinite(speed) else 0.

    # 0254 完整航路只是查询，不启动也不打断导航；按当前船位算出所在航段与下一个航点后回一次 0255。
    def _receive_full_route(self, message):
        try:
            route = parse_full_route(message.data, self.origin)
        except (ValueError, TypeError) as error:
            self._notice('INVALID_FULL_ROUTE', str(error))
            self._warning(str(error))
            return
        self.pending_full_route = (route, time.monotonic())
        self._answer_full_route()

    # 有新鲜船位就回 0255；没有就由定时器继续等，超过 FULL_ROUTE_POSE_WAIT 秒放弃。每个 0254 最多回一次。
    def _answer_full_route(self):
        if self.pending_full_route is None:
            return
        route, received_at = self.pending_full_route
        now = time.monotonic()
        pose = self.vessel_pose
        if pose is None or now - self.vessel_pose_at > VESSEL_POSE_FRESHNESS:
            if now - received_at > FULL_ROUTE_POSE_WAIT:
                self.pending_full_route = None
                reason = (f'0254 travelId {route.travel_id}：{FULL_ROUTE_POSE_WAIT:g} 秒内'
                          '没有新鲜船位，未回 0255')
                self._notice('FULL_ROUTE_UNANSWERED', reason)
                self._warning(reason)
            return
        self.pending_full_route = None
        yaw = pose[2] if self.vessel_speed >= FULL_ROUTE_HEADING_SPEED else None
        location = locate_vessel(route, pose[0], pose[1], self.waypoint_radius, yaw=yaw)
        # 裸 JSON，发到 LaDDS 0255 前由 usv_ladds_tx 套 head/content。
        self.segment_tx.publish(String(data=json.dumps(
            make_segment_report(route, location), ensure_ascii=False)))
        reason = (f'0254 travelId {route.travel_id}：下一个点是航段 {location.task_no} 的 '
                  f'taskIndex {location.task_index}，船离航线 {location.distance:.1f} 米')
        self._notice('SEGMENT_REPORTED', reason)
        if location.distance > FULL_ROUTE_OFF_ROUTE_WARNING:
            self._warning(f'{reason}，超过 {FULL_ROUTE_OFF_ROUTE_WARNING:g} 米，0255 可能不可靠')

    # 离泊：决策保持船的当前艏向平移到离泊点，再原地转到服务请求里的泊位艏向（在泊位里先转艏可能碰码头）。
    # 报文给了 berthHeading 就用它作离泊后的艏向；不给时填船的当前艏向，到点不转。不带泊位中心时以当前船位为泊位，
    # 离泊点须在平移距离内。需要船位却没有新鲜船位、或离泊点不在平移距离内时退回单点航路，开到离泊点，并给出告警。
    def _resolve_unberth(self, leg):
        berth = getattr(leg, 'berth', None)
        if berth is None or berth.operation != 'UNBERTH' or not (berth.at_vessel or berth.yaw is None):
            return leg
        pose = self.vessel_pose
        if pose is None or time.monotonic() - self.vessel_pose_at > VESSEL_POSE_FRESHNESS:
            reason = '没有新鲜的船位'
        else:
            x, y = (pose[0], pose[1]) if berth.at_vessel else (berth.x, berth.y)
            point = leg.points[0]
            distance = math.hypot(point.x - x, point.y - y)
            low, high = UNBERTH_TRANSLATION_RANGE
            # 给了泊位中心时距离由决策的靠离泊服务校验，这里只检查以船位为泊位的情况。
            if not berth.at_vessel or low <= distance <= high:
                yaw = pose[2] if berth.yaw is None else berth.yaw
                return replace(leg, berth=replace(berth, x=x, y=y, yaw=yaw, at_vessel=False))
            reason = f'离泊点离船 {distance:.1f} 米，不在平移的 {low:g}～{high:g} 米内'
        return replace(leg, berth=None, warnings=leg.warnings + (f'离泊不平移：{reason}，按单点航路开到离泊点',))

    # 0331 定点位控：与 0211 进同一条执行队列、互相替换。报文无效时不打断正在执行的任务。
    def _receive_position_hold(self, message):
        try:
            leg = parse_position_hold(message.data, self.origin, self.position_hold_speed)
        except (ValueError, TypeError) as error:
            self._notice('INVALID_TASK', str(error))
            self._warning(f'0331 定点位控报文无效，已丢弃：{error}')
            return
        self._queue_route(leg)

    # 0235（1111 版）：taskTerminate 1 终止当前任务，0 任务继续（什么都不改）。终止走取消导航：航控零推力、船靠阻力减速，
    # 不主动刹车（刹车用 0332），不发 0052。收到后发一次 0236：终止时在决策确认取消后发 2（结束），继续时发 1（执行中）；
    # 没有任务时只在 /ladds/task_status 记一笔。继续时若有新任务在排队（前端常在 0211 后紧跟 0235），不拿将被替换的旧任务回，
    # 新任务受理时发的那包 0236 就是回复（2026-11-11 联调：曾把 taskType 20 的新航线回成旧航线的 16）。
    def _receive_terminate(self, message):
        try:
            terminate, _ = parse_task_terminate(message.data)
        except (ValueError, TypeError) as error:
            self._notice('INVALID_TASK', str(error))
            self._warning(f'0235 任务终止报文无效，已丢弃：{error}')
            return
        if not terminate:
            if self.waiting_record is not None:
                self._notice('TASK_CONTINUE', '0235 taskTerminate=0: a newer task is queued; '
                             'its 0236 is sent when it is accepted', self.waiting_record)
                return
            record = self.book.active or self.holding_record
            if record is not None and record.started and not record.finish_reported:
                self._send_task_feedback(record, TASK_RUNNING)
            self._notice('TASK_CONTINUE', '0235 taskTerminate=0: the current task continues')
            return
        self.get_logger().info('收到 0235 任务终止')
        waiting = self.waiting_record
        if waiting is not None:
            waiting.state, waiting.reason = 'ABORTED', 'Terminated by 0235 before navigation started'
            self.waiting_record = None
            self._notice(waiting.state, waiting.reason, waiting)
        held = self.holding_record
        self._end_hold()
        if self.book.active is None:
            if held is not None:
                # 由适配节点保持的 0331（CCS）：决策那边任务早已到点结束，撤掉保持目标就终止了。
                self._send_task_feedback(held, TASK_FINISHED)
            else:
                self._notice('TASK_TERMINATE', '0235 taskTerminate=1: no running task to terminate')
            return
        self.terminate_pending = True
        self._try_terminate()

    # 0235 终止：决策受理过当前任务（有任务号）后才发取消，受理前取消可能被迟到的受理顶回来；被决策拒绝就没什么可终止的。
    def _try_terminate(self):
        if not self.terminate_pending:
            return
        active = self.book.active
        if active is None:
            self.terminate_pending = False
            return
        if active.task_id < 0 or self.cancel_future is not None:
            return
        session = self._fresh_navigation_session()
        if not session:
            return
        self.terminating = active
        self.cancel_required = True
        self.cancel_record = active
        self._cancel_previous(session)
        # 取消服务没就绪或在退避时没发出去，留着下一拍再试。
        if self.cancel_future is not None:
            self.terminate_pending = False

    def _queue_route(self, leg):
        """把 0211/0212 任务排进同一条执行队列，后到的合法包替换未完成的执行。"""
        self.terminate_pending = False
        self._end_hold()
        protocol = getattr(leg, 'protocol', '0211')
        modifies = self._route_being_modified(leg)
        # Each legal packet is a new execution. Even identical content is an
        # explicit restart, while service retries retain their request_id.
        if self.waiting_record is not None:
            previous = self.waiting_record
            previous.state = 'ABORTED'
            previous.reason = f'Replaced by a newer {protocol} before navigation started'
            self._notice(previous.state, previous.reason, previous)
        self.waiting_record = self.book.prepare(leg)
        self.waiting_record.modifies = modifies
        self._keepouts_settled(self.waiting_record)
        for warning in leg.warnings:
            self._warning(warning)
            self._notice('UNAPPLIED_CONSTRAINT', warning, self.waiting_record)
        if self.book.active is not None:
            self.cancel_required = True
            self.cancel_record = self.book.active
        self._advance()

    # 航路修改（0211 taskType 0）改的是哪次执行：排队中的修改沿用它要改的那次；排队中的是还没开始的新任务时，
    # 它一个点也没走过；否则是正在执行的 0211 航线。没有可改的航线（空闲、在执行 0212/0331/0221）时返回 None，
    # 新航线从第一个点走。
    def _route_being_modified(self, leg):
        if getattr(leg, 'protocol', '0211') != '0211' or getattr(leg, 'task_type', 16) != MODIFY_ROUTE:
            return None
        if self.waiting_record is not None:
            return self.waiting_record.modifies
        active = self.book.active
        if active is None or getattr(active.leg, 'protocol', '0211') != '0211':
            self._warning('航路修改：没有正在执行的 0211 航线，新航线从第一个点走')
            return None
        return active

    # 航路修改提交前（原任务已取消、进度不再变）算出从新航线的哪个点接着走：原任务已走过的点数取它最后报的 0053 进度。
    # 只算一次：决策 BUSY 退回重排时沿用。
    def _resume_modified_route(self, record):
        base, record.modifies = record.modifies, None
        if base is None:
            return
        passed = max(base.progress_index, base.first_index, 0)
        record.first_index, warning = modify_resume_index(base.leg.points, record.leg.points, passed)
        self.get_logger().info(
            f'航路修改：原航线已走过 {passed} 个航点，从新航线（共 {len(record.leg.points)} 个点）'
            f'的第 {record.first_index + 1} 个点接着走')
        if warning:
            self._warning(warning)
            self._notice('UNAPPLIED_CONSTRAINT', warning, record)

    def _receive_stop(self, message):
        """0332 preempts even an unacknowledged route; no fresh pose/status gate."""
        self.terminate_pending, self.terminating = False, None
        self._end_hold()
        previous = self.book.active
        waiting = self.waiting_record
        if waiting is not None:
            waiting.state, waiting.reason = 'ABORTED', 'Superseded by 0332 active braking'
            self._notice(waiting.state, waiting.reason, waiting)
            self.waiting_record = None
        if previous is not None:
            self.book.abort(previous, 'Superseded by 0332 active braking')
            self._notice(previous.state, previous.reason, previous)
        # Late NavigateRoute callbacks now fail the active-record identity test.
        # Decision also blacklists these IDs so a delayed request cannot start.
        self.future = None
        self.cancel_required = False
        self.cancel_record = None
        if self.stop_record is None or self._stop_ready():
            self.stop_record = StopExecution(tuple(self.book.records))
            self.stop_retry_at = 0.
        # Repeated 0332 during braking is idempotent and cancels queued routes.
        self._try_stop()

    def _stop_ready(self):
        stop = self.stop_record
        return (stop is not None and stop.accepted and stop.stopped
                and not self.stop_futures and self.cancel_future is None)

    def _try_stop(self):
        stop = self.stop_record
        if stop is None or stop.accepted:
            return
        now = time.monotonic()
        if now < self.stop_retry_at:
            return
        if stop.attempts >= 4:
            stop.state = 'STOP_UNKNOWN'
            self._notice(stop.state, 'Stop reply unknown after retries; navigation remains blocked')
            return
        if not self.stop_client.service_is_ready():
            self._notice('WAITING_STOP', 'Active-braking service unavailable; navigation remains blocked')
            return
        request = StopNavigation.Request()
        request.request_id = stop.request_id
        request.superseded_request_ids = list(stop.superseded_request_ids)
        stop.attempts += 1
        stop.state = 'STOP_REQUESTED'
        self.stop_submitted_at = now
        self.stop_retry_at = now + self.service_timeout
        try:
            future = self.stop_client.call_async(request)
            self.stop_futures.add(future)
            future.add_done_callback(lambda result: self._stop_accepted(stop, result))
        except Exception as error:
            self._notice('STOP_UNKNOWN', str(error))
            return
        self._notice(stop.state, 'Active braking requested; acceptance is not stopped confirmation')

    def _stop_accepted(self, stop, future):
        self.stop_futures.discard(future)
        if self.stop_record is not stop:
            return
        try:
            response = future.result()
        except Exception as error:
            self._notice('STOP_UNKNOWN', str(error))
            return
        if response.planner_session in self.retired_navigation_sessions:
            return
        if not response.accepted:
            if not stop.accepted:
                stop.state = 'STOP_REJECTED'
            self._notice(stop.state, response.reason)
            return
        self._select_navigation_session(response.planner_session)
        if stop.task_id >= 0 and stop.task_id != response.task_id:
            stop.accepted = False
            stop.stopped = False
            stop.attempts = 4
            self._notice('STOP_UNKNOWN', 'Stop response and status disagree on task ID')
            return
        stop.accepted = True
        stop.planner_session = response.planner_session
        stop.task_id = response.task_id
        if not stop.stopped:
            stop.state = 'STOPPING'
        self._notice(stop.state, response.reason)
        self._advance()

    def _observe_stop(self, status):
        stop = self.stop_record
        if stop is None or not isinstance(status, dict):
            return
        modules = status.get('modules', {})
        if not isinstance(modules, dict):
            return
        session, task_id = modules.get('decision'), status.get('task_id')
        if (status.get('request_id') != stop.request_id
                or not isinstance(session, str) or not session
                or type(task_id) is not int or task_id < 0
                or (stop.planner_session and stop.planner_session != session)
                or (stop.task_id >= 0 and stop.task_id != task_id)):
            return
        stop.planner_session, stop.task_id = session, task_id
        if status.get('state') == 'STOPPED':
            stop.stopped = True
            stop.state = 'STOPPED'
            self._notice('STOPPED', 'Navigation confirmed low speed; no position hold; no 0052')
        elif status.get('state') == 'STOPPING':
            stop.state = 'STOPPING'

    def _advance(self):
        """Progress one received execution without requiring another DDS packet."""
        if self.stop_record is not None:
            self._try_stop()
            if not self._stop_ready():
                if self.waiting_record is not None:
                    self._notice('WAITING_STOP',
                                 'Waiting for STOPPED and all earlier stop/cancel replies',
                                 self.waiting_record)
                return
        waiting = self.waiting_record
        if waiting is None:
            return
        session = self._fresh_navigation_session()
        if not session:
            self._notice('WAITING_NAVIGATION', 'Waiting for a fresh navigation status', waiting)
            return
        active = self.book.active
        if active is not None and active.task_id < 0:
            # Cancelling before a delayed NavigateRoute request is accepted could
            # let that request start after cancellation and after its replacement.
            self._notice('WAITING_PREVIOUS_ACCEPTANCE', active.reason, waiting)
            return
        if active is not None or self.navigation_status.get('goal') is not None:
            self.cancel_required = True
            if active is not None:
                self.cancel_record = active
        if self.cancel_required:
            self._cancel_previous(session)
            return
        if not self._client_for(waiting.leg).service_is_ready():
            self._notice('WAITING_NAVIGATION', 'Navigation service unavailable', waiting)
            return
        if not self._keepouts_settled(waiting):
            self._notice('WAITING_KEEPOUT', 'Waiting for the keep-out areas to reach the costmap', waiting)
            return
        self._resume_modified_route(waiting)
        self.stop_record = None
        self.waiting_record = None
        self.book.activate(waiting, planner_session=session)
        self._submit(waiting)

    def _cancel_previous(self, session):
        if self.cancel_future is not None or time.monotonic() < self.cancel_retry_at:
            return
        if not self.cancel_client.service_is_ready():
            self._notice('WAITING_CANCEL', 'Navigation cancellation service unavailable',
                         self.waiting_record)
            return
        self.cancel_generation += 1
        generation = self.cancel_generation
        self.cancel_session = session
        self.cancel_started_at = time.monotonic()
        self.cancel_timed_out = False
        try:
            future = self.cancel_client.call_async(Trigger.Request())
            self.cancel_future = future
            future.add_done_callback(
                lambda result: self._cancelled(session, generation, result))
            self._notice('CANCELLING', 'Waiting for confirmed zero thrust before replacement',
                         self.waiting_record)
        except Exception as error:
            self.cancel_retry_at = time.monotonic() + 2.
            self._notice('WAITING_CANCEL', str(error), self.waiting_record)

    def _cancelled(self, session, generation, future):
        if (self.cancel_future is not future or generation != self.cancel_generation
                or session != self.navigation_session):
            return
        if self.stop_record is not None:
            # This Trigger predates 0332. Decision refuses to cancel BRAKE;
            # wait for its result before allowing any later route to start.
            try:
                future.result()
            except Exception as error:
                self.cancel_timed_out = True
                self._notice('CANCEL_UNKNOWN', str(error), self.waiting_record)
                return
            self.cancel_future = None
            self.cancel_required = False
            self._advance()
            return
        try:
            response = future.result()
        except Exception as error:
            # No request identity exists on Trigger: an unresolved old cancel
            # must never be allowed to run later against the replacement.
            self.cancel_timed_out = True
            self._notice('CANCEL_UNKNOWN', str(error), self.waiting_record)
            return
        self.cancel_future = None
        if not response.success:
            self.cancel_retry_at = time.monotonic() + 2.
            self._notice('WAITING_CANCEL', response.message, self.waiting_record)
            return
        previous = self.cancel_record
        if previous is not None:
            protocol = getattr(
                self.waiting_record.leg if self.waiting_record is not None else None,
                'protocol',
                '0211',
            )
            terminated = previous is self.terminating
            reason = 'Terminated by 0235' if terminated else f'Replaced by a newly received {protocol}'
            self.book.abort(previous, reason)
            # A matching CANCELLED/GOAL_REACHED status may have arrived first.
            previous.state, previous.reason = 'ABORTED', reason
            self._notice(previous.state, previous.reason, previous)
            if terminated:
                # 0235 终止确认：决策已清目标、航控已零推力，发一次结束的 0236。
                self.terminating = None
                self._send_task_feedback(previous, TASK_FINISHED)
        self.cancel_required = False
        self.cancel_record = None
        self.cancel_retry_at = 0.
        # Cancel success is newer than the cached pre-cancel status, and
        # already certifies goal clearing plus actual zero-output acknowledgement.
        self.navigation_status = dict(self.navigation_status, goal=None)
        self._advance()

    # 带泊位位姿的 0212 用靠离泊服务，0221 用目标跟踪服务，其余用航路服务。
    def _client_for(self, leg):
        if getattr(leg, 'track', None) is not None:
            return self.track_client
        return self.berth_client if getattr(leg, 'berth', None) is not None else self.client

    # 目标跟踪请求：批号加前缀成目标编号；距离、方位换成目标船体系里的前、左偏移；航速上限不给，由决策参数决定。
    def _track_request(self, record):
        order = record.leg.track
        request = TrackTarget.Request()
        request.request_id = record.request_id
        request.target_id = f'{self.track_target_prefix}{order.batch}'
        request.offset_forward, request.offset_left = order.forward, order.left
        request.duration_s = float(order.duration)
        request.max_speed_mps = 0.0
        return request

    # 靠离泊请求：泊位位姿取自 berthCenter/berthHeading，泊前点（离泊点）和航渡航速取自 outBerth 这个航路点。
    def _berth_request(self, record):
        leg = record.leg
        request = Berth.Request()
        request.request_id = record.request_id
        request.header.frame_id = self.frame
        request.header.stamp = self.get_clock().now().to_msg()
        berthing = leg.berth.operation == 'BERTH'
        request.operation = Berth.Request.BERTH if berthing else Berth.Request.UNBERTH
        request.berth.x, request.berth.y, request.berth.theta = leg.berth.x, leg.berth.y, leg.berth.yaw
        request.approach.x, request.approach.y = leg.points[0].x, leg.points[0].y
        request.desired_speed_mps = leg.points[0].speed_mps if berthing else 0.0
        return request

    def _submit(self, record):
        try:
            generation = self.book.begin_submission(record.request_id)
        except ValueError:
            return
        if getattr(record.leg, 'track', None) is not None:
            self._call(self.track_client, self._track_request(record), record, generation)
            return
        if getattr(record.leg, 'berth', None) is not None:
            self._call(self.berth_client, self._berth_request(record), record, generation)
            return
        request = NavigateRoute.Request()
        request.request_id = record.request_id
        request.header.frame_id = self.frame
        request.header.stamp = self.get_clock().now().to_msg()
        request.waypoint_radius = self.waypoint_radius
        request.guard_on_arrival = getattr(record.leg, 'guard_on_arrival', False)
        guard_heading = getattr(record.leg, 'guard_heading', None)
        request.guard_heading_enabled = guard_heading is not None
        request.guard_heading = 0.0 if guard_heading is None else guard_heading
        guard_type = getattr(record.leg, 'guard_type', None) if request.guard_on_arrival else None
        if guard_type in GUARD_REQUEST_MODES:
            # 绕圆、随漂：半径 0 表示用决策的默认半径；航速与 0331 定点位控开过去的航速相同。
            request.guard_mode = GUARD_REQUEST_MODES[guard_type]
            request.guard_radius = float(getattr(record.leg, 'guard_radius', None) or 0.0)
            request.guard_speed_mps = self.position_hold_speed * KNOT_TO_METRES_PER_SECOND
        # 循环寻迹：报文的 0 是一直循环。
        loops = getattr(record.leg, 'loop_count', 1)
        request.loop_forever, request.loop_count = loops == 0, max(loops, 1)
        # 航路修改只提交没走过的点，决策从当前船位连到其中第一个。
        for point in record.leg.points[record.first_index:]:
            waypoint = RouteWaypointMessage()
            waypoint.pose.x = point.x
            waypoint.pose.y = point.y
            # A type=1 point has no heading constraint in this protocol subset.
            waypoint.pose.theta = 0.0
            waypoint.desired_speed_mps = point.speed_mps
            # 时间航渡：到达耗时相对决策受理这次请求的时刻；不限定的点和其余任务填 0。
            waypoint.arrival_time_s = float(getattr(point, 'arrive_time', None) or 0.0)
            request.waypoints.append(waypoint)
        self._call(self.client, request, record, generation)

    def _call(self, client, request, record, generation):
        self.submitted_at = time.monotonic()
        self.submitted_status_serial = self.navigation_status_serial
        try:
            future = client.call_async(request)
            self.future = future
            future.add_done_callback(
                lambda result: self._accepted(record.request_id, generation, result))
        except Exception as error:
            self.book.submission_failed(record.request_id, generation, str(error))
            self.retry_after_status_serial = self.navigation_status_serial
        self._notice(record.state, record.reason, record)

    def _accepted(self, request_id, generation, future):
        record = self.book.active
        if (record is None or record.request_id != request_id
                or record.generation != generation):
            return
        try:
            response = future.result()
            if response.planner_session in self.retired_navigation_sessions:
                return
            if response.accepted and response.planner_session:
                # The service can discover a restarted decision node before its
                # first status arrives. Preserve this current request's binding.
                self._select_navigation_session(response.planner_session)
            self.book.acknowledge(request_id, response.accepted, response.planner_session,
                                  response.task_id, response.reason, generation)
        except Exception as error:
            self.book.submission_failed(request_id, generation, str(error))
            self.retry_after_status_serial = self.navigation_status_serial
        self._notice(record.state, record.reason, record)
        if (record.state == 'REJECTED' and record.reason.upper().startswith('BUSY')
                and record.task_id < 0):
            # A GUI target may win between an IDLE status and our service call.
            # Keep this received execution unless a newer packet superseded it.
            if self.waiting_record is None and self.book.defer_busy(record):
                self.waiting_record = record
            self.cancel_required = True
            self.cancel_record = None
        elif record.state in {'REJECTED', 'ABORTED'} and record.task_id < 0:
            self.cancel_required = False
            self.cancel_record = None
        if self.future is future:
            self.future = None
        self._advance()

    def _navigation(self, message):
        try:
            status = json.loads(message.data)
        except (ValueError, TypeError):
            return
        modules = status.get('modules') if isinstance(status, dict) else None
        session = modules.get('decision') if isinstance(modules, dict) else None
        if isinstance(session, str) and session:
            if not self._select_navigation_session(session):
                return
            self.navigation_status = status
            self.navigation_status_at = time.monotonic()
            self.navigation_status_serial += 1
        self._observe_stop(status)
        previous = self.book.active
        arrived = self.book.observe(status)
        if arrived is not None:
            if self.waiting_record is None and not self.cancel_required:
                self._report_arrival(arrived)
            else:
                protocol = getattr(
                    self.waiting_record.leg if self.waiting_record is not None else None,
                    'protocol',
                    '0211',
                )
                reason = f'Replaced by a newly received {protocol}'
                self.book.abort(arrived, reason)
                arrived.state, arrived.reason = 'ABORTED', reason
                self._notice(arrived.state, arrived.reason, arrived)
        elif previous is not None:
            if previous is self.book.active:
                self._report_progress(previous)
            self._notice(previous.state, previous.reason, previous)
        record = self.book.active
        if (record is not None and record.state == 'RETRY_PENDING'
                and record.planner_session == session
                and self.navigation_status_serial > self.retry_after_status_serial
                and self._client_for(record.leg).service_is_ready()
                and not (self.waiting_record is not None and record.task_id >= 0)):
            self._submit(record)
        self._advance()

    def _select_navigation_session(self, session):
        if session in self.retired_navigation_sessions:
            return False
        if session != self.navigation_session:
            self._end_hold()
            if self.navigation_session:
                self.retired_navigation_sessions.append(self.navigation_session)
            self.navigation_session = session
            self.navigation_status = {}
            self.navigation_status_at = float('-inf')
            self.cancel_generation += 1
            self.cancel_future = None
            self.cancel_required = False
            self.cancel_record = None
            self.cancel_retry_at = 0.
            stop = self.stop_record
            if stop is not None and stop.planner_session and stop.planner_session != session:
                # Decision restarted: repeat the same stop identity on the new
                # process. Never infer STOPPED from loss of the previous server.
                stop.planner_session = ''
                stop.task_id = -1
                stop.accepted = False
                stop.stopped = False
                stop.attempts = 0
                self.stop_retry_at = 0.
        return True

    def _report_arrival(self, record):
        # 0331 到点开始保持：协议没有给它定义 0052，只继续发 0234。
        if getattr(record.leg, 'protocol', '0211') == '0331':
            self.holding_record = record
            self.get_logger().info(f'0331 定点位控：已到点，开始保持（taskId={record.leg.travel_id}）')
            self._notice(record.state, record.reason, record)
            return
        # 0221 目标跟踪正常结束（时长用完，或目标停下、本船在位满规定时间）：协议的 0052 没有给它定义完成码，不发；
        # 结束的 0234、0236 已在状态回报里发出。
        if getattr(record.leg, 'track', None) is not None:
            self.get_logger().info('0221 目标跟踪：任务正常结束（跟踪时长已到，或目标停下且本船已在位）')
            self._notice(record.state, record.reason, record)
            return
        # 0052 业务对象在这里仍是裸 JSON。发到 LaDDS 前由 usv_ladds_tx 套 head/content。
        # A guard route reports arrival but keeps holding.
        # 0053 的终点进度先于 0052 发出，使 taskIndex 在完成回报前已等于 count。
        self._report_progress(record)
        self.tx.publish(String(data=json.dumps(make_completion(record.leg), ensure_ascii=False)))
        # 航渡按 endType 转成随漂值守或定点位控：0052 报航渡完成，前端的航线清掉，之后的 0234 按新任务类型报。
        if self._switched(record):
            self.local_path = ()
            self._clear_route_feedback(record, True, switched=True)
        self._notice(record.state, record.reason, record)

    def _tick(self):
        self._answer_full_route()
        if (self.stop_record is not None and not self.stop_record.accepted
                and time.monotonic() - self.stop_submitted_at > self.service_timeout):
            self.stop_retry_at = 0.
        record = self.book.active
        if record is not None and record.state == 'SUBMITTING':
            if time.monotonic() - self.submitted_at > self.service_timeout:
                self.book.submission_timed_out(record.request_id, record.generation)
                self.retry_after_status_serial = self.navigation_status_serial
                self._notice(record.state, record.reason, record)
        if (self.cancel_future is not None and not self.cancel_timed_out
                and time.monotonic() - self.cancel_started_at > self.service_timeout):
            self.cancel_timed_out = True
            self._notice('CANCEL_UNKNOWN',
                         'Cancellation reply timed out; waiting for its result before starting replacement',
                         self.waiting_record)
        self._try_terminate()
        self._advance()

    def _fresh_navigation_session(self):
        if (not self.navigation_session
                or time.monotonic() - self.navigation_status_at
                > NAVIGATION_STATUS_FRESHNESS):
            return ''
        return self.navigation_session


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = RouteNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
