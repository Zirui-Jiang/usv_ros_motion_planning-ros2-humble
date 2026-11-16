# 决策节点的绕圆值守、随漂值守：请求校验，绕圆在终段进入半径时切入并不断接圈，随漂到点后零推力、漂出半径开回中心，
# 对外一直报 GUARDING，进度摘要停在原航路走完的样子。
"""Orbit and drift guarding in the decision node."""
import json
import math
import time

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
from common.models import GridSnapshot, VesselState
from trajectory_planner.trajectory import Trajectory
from usv_decision.decision import DecisionNode
from usv_decision.guard import ORBIT_LAPS, orbit_point_count
from usv_navigation_interfaces.msg import ControlReport, RouteWaypoint
from usv_navigation_interfaces.srv import NavigateRoute

# 值守中心（航路最后一个点）；地图覆盖 x -50~150、y -100~100。
CENTER = (40., 0.)


@pytest.fixture
def decision():
    rclpy.init(args=['--ros-args', '-r', '__ns:=/guard_decision'])
    node = DecisionNode()
    for role in ('control', 'perception'):
        node.peers[role].observe(role, 1, time.monotonic())
    node.references, node.statuses = [], []
    node.reference_pub.publish = node.references.append
    node.status_pub.publish = lambda message: node.statuses.append(json.loads(message.data))
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.shutdown()


def route(node, mode=NavigateRoute.Request.GUARD_DRIFT, radius=15., speed=1., guard=True, request_id='guard',
          points=(CENTER,)):
    request = NavigateRoute.Request(request_id=request_id, waypoint_radius=1.5, guard_on_arrival=guard,
                                    guard_mode=mode, guard_radius=radius, guard_speed_mps=speed)
    request.header.frame_id = node.frame
    for x, y in points:
        point = RouteWaypoint(desired_speed_mps=.8)
        point.pose.x, point.pose.y = x, y
        request.waypoints.append(point)
    return request


def send(node, request):
    return node._navigate_route(request, NavigateRoute.Response())


# 给决策新鲜的船舶状态和一张空的代价地图。
def place(node, x, y, psi=0.):
    now = node.now_seconds()
    node.state = VesselState(x, y, psi, stamp=now, frame_id=node.frame)
    node.grid = GridSnapshot(np.zeros((200, 200), dtype=np.uint8), 1., -50., -100., now, node.frame)


def report(node, **kwargs):
    return ControlReport(control_session='control', planner_session=node.session,
                         task_id=node.task_id, reference_sequence=node.sequence, **kwargs)


# 发一条到当前目标的终段轨迹，再由航控回报到点停稳。
def arrive(node, x, y, psi=0.):
    place(node, x, y, psi)
    node.trajectory = Trajectory([[0., 0., x, y, psi, 0., 0., 0.]], node.now_seconds(), node.frame,
                                 node.goal[:2])
    node._publish_reference()
    node._on_control_report(report(node, task_finished=True, state='GOAL_REACHED'))


def status(node):
    node._publish_status()
    return node.statuses[-1]


@pytest.mark.parametrize('changes, message', [
    (dict(mode=3), 'guard_mode'),
    (dict(guard=False), 'guard_on_arrival'),
    (dict(radius=-1.), 'guard_radius'),
    (dict(radius=math.nan), 'guard_radius'),
    (dict(speed=-1.), 'guard_speed_mps'),
    (dict(speed=100.), 'guard_speed_mps'),
])
def test_invalid_guard_requests_do_not_replace_any_task(decision, changes, message):
    response = send(decision, route(decision, **changes))
    assert not response.accepted and message in response.reason
    assert decision.goal is None and decision.guard is None


# 半径给 0 用 navigation.guard_radius，航速给 0 用最后一个点的航速；值守方式、半径、航速都算进幂等签名。
def test_defaults_and_idempotency(decision):
    accepted = send(decision, route(decision, radius=0., speed=0.))
    assert accepted.accepted
    guard = decision.guard
    assert guard.radius == decision.config['navigation.guard_radius'] and guard.speed == pytest.approx(.8)
    assert guard.center == CENTER and guard.phase == 'ROUTE'
    assert send(decision, route(decision, radius=0., speed=0.)).reason == 'IDEMPOTENT'
    assert not send(decision, route(decision, mode=NavigateRoute.Request.GUARD_ORBIT, radius=0., speed=0.)).accepted
    assert decision.task_id == accepted.task_id


# 定点保持（guard_mode 0）照旧：不建值守任务，终段参考仍要航控接管值守。
def test_hold_mode_keeps_the_control_terminal_guard(decision):
    assert send(decision, route(decision, mode=NavigateRoute.Request.GUARD_HOLD)).accepted
    assert decision.guard is None
    place(decision, *CENTER)
    decision.trajectory = Trajectory([[0., 0., *CENTER, 0., 0., 0., 0.]], decision.now_seconds(), decision.frame,
                                     CENTER)
    decision._publish_reference()
    assert decision.references[-1].guard_on_arrival


def test_drift_guard_drifts_returns_and_drifts_again(decision):
    assert send(decision, route(decision)).accepted
    accepted_task = decision.accepted_task_id
    place(decision, 0., 0.)
    decision._publish_reference()
    # 绕圆、随漂由决策换阶段：终段参考不叫航控接管值守，航控按普通终点到点结束。
    assert not decision.references[-1].guard_on_arrival
    arrive(decision, *CENTER)
    assert decision.guard.phase == 'DRIFTING' and decision.goal is not None
    assert not decision.references[-1].active
    first_drift = decision.task_id
    assert first_drift > accepted_task
    summary = status(decision)
    assert summary['state'] == 'GUARDING' and summary['reason'].startswith('DRIFTING')
    assert summary['task_id'] == accepted_task and summary['request_id'] == 'guard'
    assert (summary['waypoint_count'], summary['waypoint_index']) == (1, 1)
    assert summary['guard']['mode'] == 'DRIFT' and summary['guard']['phase'] == 'DRIFTING'
    # 半径内随漂不动作。
    place(decision, CENTER[0] + 14., 0.)
    decision._update_guard()
    assert decision.guard.phase == 'DRIFTING'
    # 漂出半径：换内部任务号开回中心。
    place(decision, CENTER[0] + 16., 0.)
    decision._update_guard()
    assert decision.guard.phase == 'RETURNING' and decision.task_id > first_drift
    assert decision.references[-1].active and decision.goal[:2] == CENTER
    assert decision.route_progress.points[0][:2] == CENTER and decision.desired_speed_mps == 1.
    assert status(decision)['state'] == 'GUARDING'
    assert (status(decision)['waypoint_count'], status(decision)['waypoint_index']) == (1, 1)
    arrive(decision, *CENTER)
    assert decision.guard.phase == 'DRIFTING' and not decision.references[-1].active
    # 取消、停船、新任务都会结束值守。
    decision._reset_task('CANCELLED')
    assert decision.guard is None


def test_orbit_guard_enters_on_the_radius_without_stopping_and_keeps_extending(decision):
    radius = 20.
    assert send(decision, route(decision, mode=NavigateRoute.Request.GUARD_ORBIT, radius=radius,
                                points=((0., 0.), CENTER))).accepted
    task = decision.task_id
    place(decision, 15., 0.)
    decision._update_guard()
    # 还在第一段（终段之前），即使进了半径也不切入。
    decision.route_progress.index = 0
    place(decision, 25., 0.)
    decision._update_guard()
    assert decision.guard.phase == 'ROUTE'
    decision.route_progress.index = 1
    place(decision, 19., 0., 0.)
    decision._update_guard()
    assert decision.guard.phase == 'ROUTE'
    place(decision, 21., 0., 0.)
    decision._update_guard()
    guard = decision.guard
    assert guard.phase == 'ORBITING' and decision.task_id == task
    lap = orbit_point_count(radius, decision.config['navigation.guard_orbit_spacing'])
    points = decision.route_progress.points
    assert len(points) == ORBIT_LAPS * lap
    assert decision.route_progress.radius == decision.config['navigation.guard_orbit_waypoint_radius']
    assert all(math.hypot(x - CENTER[0], y - CENTER[1]) == pytest.approx(radius) for x, y, _, _ in points)
    # 船在圆心正西，顺时针绕：第一个点在西偏北。
    assert points[0][0] < CENTER[0] and points[0][1] > 0.
    reference = decision.references[-1]
    assert reference.active and reference.pass_through and not reference.guard_on_arrival
    summary = status(decision)
    assert summary['state'] == 'GUARDING' and (summary['waypoint_count'], summary['waypoint_index']) == (2, 2)
    # 旧终段轨迹迟到的到点回报不能结束绕圆。
    decision._on_control_report(report(decision, task_finished=True, state='GOAL_REACHED'))
    assert decision.guard is not None and decision.guard.phase == 'ORBITING'
    # 剩下不足一圈时接上一圈，接在上一个点之后。
    progress = decision.route_progress
    progress.index = len(progress.points) - lap
    last = progress.points[-1]
    decision._extend_orbit()
    extended = decision.route_progress
    assert len(extended.remaining) == 2 * lap and extended.remaining[lap - 1] == last
    step = math.atan2(extended.remaining[lap][1] - CENTER[1], extended.remaining[lap][0] - CENTER[0]) - math.atan2(
        last[1] - CENTER[1], last[0] - CENTER[0])
    assert math.cos(step) == pytest.approx(math.cos(2. * math.pi / lap))


# 绕圆值守若在终点停了下来（没在半径上切入），换内部任务号从值守中心按船头方向开出去绕圆。
def test_orbit_guard_starts_from_the_centre_after_a_stop(decision):
    assert send(decision, route(decision, mode=NavigateRoute.Request.GUARD_ORBIT, radius=20.)).accepted
    task = decision.task_id
    arrive(decision, *CENTER, psi=math.pi / 2.)
    assert decision.guard.phase == 'ORBITING' and decision.task_id > task
    first = decision.route_progress.points[0]
    # 船头朝北，顺时针：第一个点在北偏东。
    assert first[0] > CENTER[0] and first[1] > 0.
    assert decision.references[-1].active and decision.references[-1].pass_through


# 循环寻迹：两个点走三遍。每遍的最后一个点当中间点过（不进终段），进度摘要按一遍算并给出第几遍；
# 最后一遍走完才到终点。
LOOP = ((40., 0.), (40., 40.))


def looped(node, count=3, forever=False, **kwargs):
    request = route(node, guard=False, mode=NavigateRoute.Request.GUARD_HOLD, radius=0., speed=0., points=LOOP,
                    **kwargs)
    request.loop_count, request.loop_forever = count, forever
    return request


# 把船依次放到各点上，让航路进度按到达盘推进。位置跳变的那一拍只当新基准、不确认到点，所以每个点放两拍。
def visit(node, *points):
    for x, y in points:
        for _ in range(2):
            time.sleep(.01)
            place(node, x, y)
            node._update_route_progress()


def test_loop_runs_the_route_the_requested_number_of_times(decision):
    place(decision, 0., 0.)
    assert send(decision, looped(decision)).accepted
    summary = status(decision)
    assert (summary['waypoint_count'], summary['waypoint_index'], summary['loop_index'], summary['loop_count']) == (
        2, 0, 1, 3)
    seen = []
    for lap in range(3):
        for point in LOOP:
            if decision.route_progress.terminal:
                break
            visit(decision, point)
            summary = status(decision)
            seen.append((summary['loop_index'], summary['waypoint_index']))
    # 第三遍的最后一个点是终点，不按到达盘推进。
    assert seen == [(1, 1), (2, 0), (2, 1), (3, 0), (3, 1)]
    assert decision.route_progress.terminal and decision.goal[:2] == LOOP[1]
    arrive(decision, *LOOP[1])
    summary = status(decision)
    assert (summary['loop_index'], summary['waypoint_index'], summary['waypoint_count']) == (3, 2, 2)


def test_endless_loop_never_reaches_the_terminal_leg(decision):
    place(decision, 0., 0.)
    assert send(decision, looped(decision, count=0, forever=True)).accepted
    for lap in range(6):
        visit(decision, *LOOP)
        assert not decision.route_progress.terminal
    summary = status(decision)
    assert (summary['loop_index'], summary['waypoint_index'], summary['loop_count']) == (7, 0, 0)


# 循环遍数算进幂等签名；单个点、时间航渡不能循环；0、1 都是只走一遍，不建循环记录。
def test_loop_request_validation(decision):
    single = looped(decision)
    del single.waypoints[1:]
    assert 'looping route' in send(decision, single).reason
    timed = looped(decision)
    timed.waypoints[0].arrival_time_s, timed.waypoints[1].arrival_time_s = 60., 120.
    assert 'timed route' in send(decision, timed).reason
    assert decision.goal is None
    assert send(decision, looped(decision, count=0, request_id='once')).accepted and decision.loop is None
    decision._reset_task('IDLE')
    assert send(decision, looped(decision)).accepted and decision.loop.total == 3
    assert send(decision, looped(decision)).reason == 'IDEMPOTENT'
    assert not send(decision, looped(decision, count=2)).accepted


# 循环加随漂值守：最后一遍走完才转入随漂。
def test_guard_starts_after_the_last_lap(decision):
    place(decision, 0., 0.)
    request = route(decision, points=LOOP)
    request.loop_count = 2
    assert send(decision, request).accepted
    assert decision.guard.center == LOOP[1]
    visit(decision, *LOOP, LOOP[0])
    assert decision.guard.phase == 'ROUTE' and decision.route_progress.terminal
    arrive(decision, *LOOP[1])
    assert decision.guard.phase == 'DRIFTING'
    summary = status(decision)
    assert (summary['loop_index'], summary['waypoint_index']) == (2, 2)
