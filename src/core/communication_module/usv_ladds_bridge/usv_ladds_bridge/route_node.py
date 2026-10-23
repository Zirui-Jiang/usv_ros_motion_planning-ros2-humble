"""0211 航路适配节点：把完整 points 提交到 NavigateRoute；带泊位位姿的 0212 提交到靠离泊服务 Berth；
0254 完整航路按当前船位回 0255 当前航段。"""
import json
import math
import time
from collections import deque
from dataclasses import replace

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rcl_interfaces.msg import ParameterDescriptor
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import Trigger
from usv_navigation_interfaces.msg import RouteWaypoint as RouteWaypointMessage
from usv_navigation_interfaces.srv import Berth, NavigateRoute, StopNavigation
from common.geodesy import GeoReference

from .berth_task import parse_berth
from .leg_state import LegBook
from .route_locate import locate_vessel, make_segment_report, parse_full_route
from .route_task import parse_route
from .single_leg import make_completion, make_progress
from .stop_task import StopExecution, parse_stop


NAVIGATION_STATUS_FRESHNESS = 2.5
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
                        waypoint_radius=1.5)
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
        self.cancel_client = self.create_client(Trigger, namespace + '/cancel_navigation')
        self.stop_client = self.create_client(StopNavigation, namespace + '/navigation/stop')
        self.tx = self.create_publisher(String, values['transmit_topic'], 10)
        self.progress_tx = self.create_publisher(String, values['progress_topic'], 10)
        self.segment_tx = self.create_publisher(String, values['segment_topic'], 10)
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
        self.last_warning = ('', 0.)
        self.get_logger().info(
            f'0211 route adapter: ENU origin {self.origin.latitude}, '
            f'{self.origin.longitude}; frame={self.frame}; speed unit=knots; '
            f'waypoint radius={self.waypoint_radius} m; '
            'configure DDS receive=0211+0331+0212+0254 and send=0052+0053+0255; '
            '0212 with berthCenterLat/Lon and berthHeading runs as vector berthing; '
            '0254 is answered once with 0255 from the current pose and starts no navigation; '
            'each received 0211 or 0212 starts a new execution, so send once per execution')

    def _notice(self, state, reason='', record=None):
        data = dict(state=state, reason=reason)
        if record is not None:
            points = record.leg.points
            count = len(points)
            index, passed = 0, 0
            radius = self.waypoint_radius
            status = self._correlated_status(record)
            if status is not None:
                candidate_index = status.get('waypoint_index')
                candidate_passed = status.get('passed_waypoints')
                candidate_radius = status.get('waypoint_radius')
                if type(candidate_index) is int and 0 <= candidate_index <= count:
                    index = candidate_index
                if type(candidate_passed) is int and 0 <= candidate_passed <= count:
                    passed = candidate_passed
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
                        warnings=list(getattr(record.leg, 'warnings', ())))
        elif self.stop_record is not None:
            data.update(protocol='0331', request_id=self.stop_record.request_id,
                        planner_session=self.stop_record.planner_session,
                        task_id=self.stop_record.task_id)
        self.status_pub.publish(String(data=json.dumps(data, ensure_ascii=False)))

    # 最新导航状态属于这次执行时才返回它，航点进度只能取自同一会话、请求和任务。
    def _correlated_status(self, record):
        status = self.navigation_status
        modules = status.get('modules') if isinstance(status, dict) else None
        correlated = (
            isinstance(modules, dict)
            and modules.get('decision') == record.planner_session
            and status.get('request_id') == record.request_id
            and (record.task_id < 0 or status.get('task_id') == record.task_id)
            and status.get('waypoint_count') == len(record.leg.points)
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
        if (type(index) is not int
                or not record.progress_index < index <= len(record.leg.points)):
            return
        record.progress_index = index
        # 裸 JSON，发到 LaDDS 0053 前由 usv_ladds_tx 套 head/content。
        self.progress_tx.publish(String(
            data=json.dumps(make_progress(record.leg, index), ensure_ascii=False)))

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
            return
        self._queue_route(leg)

    def _receive_berth(self, message):
        """0212 靠离泊：与 0211 进同一条执行队列、互相替换；提交到哪个服务由 _client_for 决定。"""
        try:
            leg = parse_berth(message.data, self.origin)
        except (ValueError, TypeError) as error:
            self._notice('INVALID_TASK', str(error))
            self._warning(str(error))
            return
        self._queue_route(self._resolve_unberth(leg))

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

    def _queue_route(self, leg):
        """把 0211/0212 任务排进同一条执行队列，后到的合法包替换未完成的执行。"""
        protocol = getattr(leg, 'protocol', '0211')
        # Each legal packet is a new execution. Even identical content is an
        # explicit restart, while service retries retain their request_id.
        if self.waiting_record is not None:
            previous = self.waiting_record
            previous.state = 'ABORTED'
            previous.reason = f'Replaced by a newer {protocol} before navigation started'
            self._notice(previous.state, previous.reason, previous)
        self.waiting_record = self.book.prepare(leg)
        for warning in leg.warnings:
            self._warning(warning)
            self._notice('UNAPPLIED_CONSTRAINT', warning, self.waiting_record)
        if self.book.active is not None:
            self.cancel_required = True
            self.cancel_record = self.book.active
        self._advance()

    def _receive_stop(self, message):
        """0331 preempts even an unacknowledged route; no fresh pose/status gate."""
        try:
            warnings = parse_stop(message.data)
        except (ValueError, TypeError) as error:
            self._notice('INVALID_STOP', str(error))
            self._warning(str(error))
            return
        for warning in warnings:
            self._warning(warning)
        previous = self.book.active
        waiting = self.waiting_record
        if waiting is not None:
            waiting.state, waiting.reason = 'ABORTED', 'Superseded by 0331 active braking'
            self._notice(waiting.state, waiting.reason, waiting)
            self.waiting_record = None
        if previous is not None:
            self.book.abort(previous, 'Superseded by 0331 active braking')
            self._notice(previous.state, previous.reason, previous)
        # Late NavigateRoute callbacks now fail the active-record identity test.
        # Decision also blacklists these IDs so a delayed request cannot start.
        self.future = None
        self.cancel_required = False
        self.cancel_record = None
        if self.stop_record is None or self._stop_ready():
            self.stop_record = StopExecution(tuple(self.book.records))
            self.stop_retry_at = 0.
        # Repeated 0331 during braking is idempotent and cancels queued routes.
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
            # This Trigger predates 0331. Decision refuses to cancel BRAKE;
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
            self.book.abort(previous, f'Replaced by a newly received {protocol}')
            # A matching CANCELLED/GOAL_REACHED status may have arrived first.
            previous.state, previous.reason = (
                'ABORTED', f'Replaced by a newly received {protocol}')
            self._notice(previous.state, previous.reason, previous)
        self.cancel_required = False
        self.cancel_record = None
        self.cancel_retry_at = 0.
        # Cancel success is newer than the cached pre-cancel status, and
        # already certifies goal clearing plus actual zero-output acknowledgement.
        self.navigation_status = dict(self.navigation_status, goal=None)
        self._advance()

    # 带泊位位姿的 0212 用靠离泊服务，其余用航路服务。
    def _client_for(self, leg):
        return self.berth_client if getattr(leg, 'berth', None) is not None else self.client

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
        for point in record.leg.points:
            waypoint = RouteWaypointMessage()
            waypoint.pose.x = point.x
            waypoint.pose.y = point.y
            # A type=1 point has no heading constraint in this protocol subset.
            waypoint.pose.theta = 0.0
            waypoint.desired_speed_mps = point.speed_mps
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
        # 0052 业务对象在这里仍是裸 JSON。发到 LaDDS 前由 usv_ladds_tx 套 head/content。
        # A guard route reports arrival but keeps holding.
        # 0053 的终点进度先于 0052 发出，使 taskIndex 在完成回报前已等于 count。
        self._report_progress(record)
        self.tx.publish(String(data=json.dumps(make_completion(record.leg), ensure_ascii=False)))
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
