# 决策节点的目标跟踪：请求校验，目标在走时给不进终段的两个航点并调速，静止时开到阵位后零推力等着，
# 时长用完、目标丢失时结束；被跟踪的目标不交给避碰层，它在走时从规划用的地图里抹掉；对外一直报 TRACKING。
"""Target tracking in the decision node."""
import json
import math
import time

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
from common.models import GridSnapshot, VesselState
from trajectory_planner.trajectory import Trajectory
from usv_decision.decision import DecisionNode
from usv_navigation_interfaces.msg import ControlReport, TrackedTarget, TrackedTargetArray
from usv_navigation_interfaces.srv import TrackTarget


@pytest.fixture
def decision():
    rclpy.init(args=['--ros-args', '-r', '__ns:=/track_decision'])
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


# 测试用的默认船模最高航速 1 米/秒，目标按 0.5 米/秒走。
# 目标快照直接送进回调：feed 为 'avoid' 走避碰那一路话题，'track' 走只供跟踪用的那一路。
def targets(node, x=100., y=0., vx=.5, vy=0., feed='avoid', ident='b7', stamp=None, frame=None, heading=None,
            others=()):
    message = TrackedTargetArray()
    message.header.frame_id = node.frame if frame is None else frame
    stamp = node.now_seconds() if stamp is None else stamp
    message.header.stamp.sec = int(stamp)
    message.header.stamp.nanosec = int((stamp - int(stamp)) * 1e9)
    items = [(ident, x, y, vx, vy)] + list(others)
    for name, tx, ty, tvx, tvy in items:
        target = TrackedTarget(id=name, source='test', x=tx, y=ty, vx=tvx, vy=tvy, radius=4., length=8., width=3.)
        if heading is not None and name == ident:
            target.heading, target.heading_known = heading, True
        message.targets.append(target)
    (node._on_targets if feed == 'avoid' else node._on_track_targets)(message)


def request(forward=-30., left=0., duration=0., speed=0., target_id='b7', request_id='track'):
    return TrackTarget.Request(request_id=request_id, target_id=target_id, offset_forward=forward,
                               offset_left=left, duration_s=duration, max_speed_mps=speed)


def send(node, message):
    return node._track_target(message, TrackTarget.Response())


# 给决策新鲜的船舶状态和一张空的代价地图（x -200~400、y -300~300）。
def place(node, x, y, psi=0., data=None):
    now = node.now_seconds()
    node.state = VesselState(x, y, psi, stamp=now, frame_id=node.frame)
    cells = np.zeros((600, 600), dtype=np.uint8) if data is None else data
    node.grid = GridSnapshot(cells, 1., -200., -300., now, node.frame)


def report(node, **kwargs):
    return ControlReport(control_session='control', planner_session=node.session,
                         task_id=node.task_id, reference_sequence=node.sequence, **kwargs)


def status(node):
    node._publish_status()
    return node.statuses[-1]


@pytest.mark.parametrize('changes, message', [
    (dict(request_id=' '), 'request_id'),
    (dict(target_id=''), 'target_id'),
    (dict(target_id='b9'), 'not in the current target list (known: b7)'),
    (dict(forward=math.nan), 'finite'),
    (dict(duration=-1.), 'duration_s'),
    (dict(speed=-1.), 'max_speed_mps'),
    (dict(speed=1000.), 'max_speed_mps'),
    (dict(speed=.1), 'track_min_speed'),
    (dict(forward=-3.), 'closer than the minimum'),
])
def test_invalid_requests_do_not_replace_any_task(decision, changes, message):
    targets(decision)
    response = send(decision, request(**changes))
    assert not response.accepted and message in response.reason
    assert decision.goal is None and decision.track is None


# 目标不在列表里、或太久没更新：拒绝。
def test_unknown_or_stale_target_is_rejected(decision):
    assert 'known: none' in send(decision, request()).reason
    targets(decision, stamp=decision.now_seconds() - 60.)
    assert not send(decision, request()).accepted and decision.track is None


# 只供跟踪用的那一路目标也能跟，但不进避碰输入。
def test_track_only_feed_is_usable_and_not_offered_to_avoidance(decision):
    targets(decision, feed='track')
    assert decision.targets == () and decision._avoidance_input(decision.now_seconds()) is None
    assert send(decision, request()).accepted
    assert decision.track.target_id == 'b7'


def test_accept_follow_and_idempotency(decision):
    targets(decision, others=[('other', 300., 200., 0., -1.)])
    place(decision, 60., 0.)
    accepted = send(decision, request(duration=120.))
    assert accepted.accepted and accepted.reason == 'ACCEPTED' and accepted.task_id == decision.task_id
    track = decision.track
    assert track.phase == 'FOLLOW' and track.moving and track.speed_limit == decision.model.velocity_max
    # 阵位在目标正后方 30 米：(70, 0)；船在阵位后 10 米，航速比目标快。
    plan = track.last
    assert plan.station == pytest.approx((70., 0.), abs=.5) and plan.error == pytest.approx(10., abs=.5)
    assert .5 < plan.speed <= decision.model.velocity_max
    # 两个航点都在阵位航线上、不进终段；参考是穿越参考，航控不会按它到点结束。
    progress = decision.route_progress
    assert len(progress.points) == 2 and not progress.terminal
    assert all(point[1] == pytest.approx(0.) for point in progress.points)
    assert decision.goal == progress.points[0][:3] and decision.desired_speed_mps == plan.speed
    assert decision.references[-1].active and decision.references[-1].pass_through
    # 被跟踪的目标不交给避碰层，别的目标照常。
    offered = decision._avoidance_input(decision.now_seconds())
    assert [target.id for target in offered.targets] == ['other']
    # 重复请求幂等；同一请求号换参数拒绝；另一个请求号在任务执行中报忙。
    assert send(decision, request(duration=120.)).reason == 'IDEMPOTENT'
    assert not send(decision, request(duration=60.)).accepted
    assert send(decision, request(request_id='second')).reason.startswith('BUSY')
    summary = status(decision)
    assert summary['state'] == 'TRACKING' and summary['reason'].startswith('FOLLOW')
    assert summary['request_id'] == 'track' and summary['task_id'] == accepted.task_id
    assert (summary['waypoint_count'], summary['waypoint_index']) == (1, 0)
    assert summary['track']['target_id'] == 'b7' and summary['track']['moving']


# 航点随目标移动，不按到达盘推进，也不提升规划版本（否则在途的规划结果永远过期）。
def test_waypoints_move_with_the_target_without_bumping_the_version(decision):
    targets(decision)
    place(decision, 70., 0.)
    assert send(decision, request()).accepted
    version, task_id = decision.version, decision.task_id
    first = decision.route_progress.points
    stamp = decision.now_seconds() + 1.
    targets(decision, x=110., stamp=stamp)
    place(decision, first[0][0], first[0][1])
    decision._update_route_progress()
    decision._update_track()
    assert decision.route_progress.points[0][0] > first[0][0]
    assert not decision.route_progress.terminal
    assert (decision.version, decision.task_id) == (version, task_id)


# 目标在走时，规划和复检用的地图里抹掉它此刻的格子；避碰关闭时也一样。
def test_moving_tracked_target_is_masked_from_the_planning_map(decision):
    data = np.zeros((600, 600), dtype=np.uint8)
    data[298:303, 298:303] = 254
    targets(decision, x=100., y=0.)
    place(decision, 60., 0., data=data)
    assert decision._track_masked(decision.grid) is decision.grid
    assert send(decision, request()).accepted
    masked = decision._track_masked(decision.grid)
    assert masked is not decision.grid and masked.data[300, 300] == 0
    assert decision._checking_grid().data[300, 300] == 0


# 静止目标：只给阵位一个点（终段），航控到点后转入在位等待，发非活动参考；漂出在位半径或目标起步，换内部任务号再跟。
def test_stationary_target_holds_on_station_and_resumes(decision):
    targets(decision, vx=0., heading=0.)
    place(decision, 40., 0.)
    accepted = send(decision, request())
    assert accepted.accepted
    track = decision.track
    assert not track.moving and len(decision.route_progress.points) == 1 and decision.route_progress.terminal
    assert decision.goal[:2] == pytest.approx((70., 0.))
    # 航控按终段参考到点停稳。
    place(decision, 70., 0.)
    decision.trajectory = Trajectory([[0., 0., 70., 0., 0., 0., 0., 0.]], decision.now_seconds(), decision.frame,
                                     decision.goal[:2])
    decision._publish_reference()
    assert not decision.references[-1].pass_through
    decision._on_control_report(report(decision, task_finished=True, state='GOAL_REACHED'))
    assert decision.track is track and track.phase == 'HOLDING' and decision.goal is not None
    assert not decision.references[-1].active
    holding_task = decision.task_id
    assert holding_task > accepted.task_id
    summary = status(decision)
    assert summary['state'] == 'TRACKING' and summary['reason'].startswith('HOLDING')
    assert summary['task_id'] == accepted.task_id
    # 在位半径内不动作，也不规划。
    place(decision, 73., 0.)
    decision._update_track()
    assert track.phase == 'HOLDING' and decision.task_id == holding_task
    # 还没满 track_finish_hold_time，任务不结束。
    assert track.holding_since is not None
    # 漂出在位半径：换内部任务号开回阵位。
    place(decision, 78., 0.)
    decision._update_track()
    assert track.phase == 'FOLLOW' and decision.task_id > holding_task
    assert decision.references[-1].active and len(decision.route_progress.points) == 1
    # 目标起步：换成两个航点，不再是终段。
    targets(decision, x=100., vx=.5, stamp=decision.now_seconds() + 1.)
    decision._update_track()
    assert track.moving and len(decision.route_progress.points) == 2
    assert decision._terminal_reference_sequence is None


# 目标刚起步、终段参考还没换掉时航控误报到点：换内部任务号接着跟，不结束任务。
def test_arrival_while_the_target_moves_restarts_the_follow(decision):
    targets(decision)
    place(decision, 70., 0.)
    accepted = send(decision, request())
    before = decision.task_id
    decision._on_control_report(report(decision, task_finished=True, state='GOAL_REACHED'))
    assert decision.track is not None and decision.track.phase == 'FOLLOW'
    assert decision.task_id > before and decision.accepted_task_id == accepted.task_id
    assert decision.references[-1].active and len(decision.route_progress.points) == 2


# 跟踪时长从受理时算起，用完任务以 GOAL_REACHED 结束。
def test_duration_ends_the_task(decision):
    targets(decision)
    place(decision, 60., 0.)
    assert send(decision, request(duration=30.)).accepted
    decision.track.accepted -= 29.
    targets(decision, x=102., stamp=decision.now_seconds() + .01)
    decision._update_track()
    assert decision.track is not None
    decision.track.accepted -= 2.
    decision._update_track()
    assert decision.track is None and decision.goal is None
    assert decision.mode == 'GOAL_REACHED' and 'duration' in decision.reason
    assert not decision.references[-1].active


# 目标超过 track_lost_timeout 没出现：任务以 TARGET_LOST 结束。
def test_lost_target_ends_the_task(decision):
    targets(decision)
    place(decision, 60., 0.)
    assert send(decision, request()).accepted
    # 目标从列表里消失，最后一份快照已是 11 秒前的。
    decision.targets = ()
    decision.track.stamp -= decision.config['navigation.track_lost_timeout'] + 1.
    decision._update_track()
    assert decision.track is None and decision.goal is None
    assert decision.mode == 'TARGET_LOST' and 'b7' in decision.reason
    assert status(decision)['state'] == 'TARGET_LOST'


# 取消、换任务都清掉跟踪任务。
def test_reset_clears_the_track(decision):
    targets(decision)
    place(decision, 60., 0.)
    assert send(decision, request()).accepted
    decision._reset_task('CANCELLED')
    assert decision.track is None and decision.route_progress is None
    assert status(decision)['track'] is None


# 结束条件：目标停着、本船在位，连续满 track_finish_hold_time 秒，任务以 GOAL_REACHED 结束；中途漂出去再回来重新计时。
def test_on_station_beside_a_stopped_target_finishes_the_task(decision):
    targets(decision, vx=0., heading=0.)
    place(decision, 70., 0.)
    assert send(decision, request()).accepted
    decision.trajectory = Trajectory([[0., 0., 70., 0., 0., 0., 0., 0.]], decision.now_seconds(), decision.frame,
                                     decision.goal[:2])
    decision._publish_reference()
    decision._on_control_report(report(decision, task_finished=True, state='GOAL_REACHED'))
    track = decision.track
    assert track.phase == 'HOLDING'
    finish = decision.config['navigation.track_finish_hold_time']
    track.holding_since -= finish - 2.
    place(decision, 70., 0.)
    decision._update_track()
    assert decision.track is track
    track.holding_since -= 3.
    decision._update_track()
    assert decision.track is None and decision.goal is None
    assert decision.mode == 'GOAL_REACHED' and 'on station' in decision.reason
    assert not decision.references[-1].active


# track_finish_hold_time 为 0 时不因在位而结束。
def test_zero_finish_time_keeps_holding(decision):
    decision.config['navigation.track_finish_hold_time'] = 0.
    targets(decision, vx=0., heading=0.)
    place(decision, 70., 0.)
    assert send(decision, request()).accepted
    decision._on_control_report(report(decision, task_finished=True, state='GOAL_REACHED'))
    decision.track.holding_since -= 10000.
    place(decision, 70., 0.)
    decision._update_track()
    assert decision.track is not None and decision.track.phase == 'HOLDING'


# 绝对跟踪（FRAME_NORTH）：阵位按真方位放，目标向东走时“正北 30 米”在目标北边，不在船头方向；
# offset_frame 只认 0、1，不认识的值在动任务之前就拒绝。
def test_absolute_tracking_places_the_station_by_true_bearing(decision):
    targets(decision)
    place(decision, 60., 40.)
    message = request(forward=30., left=0.)
    message.offset_frame = TrackTarget.Request.FRAME_NORTH
    assert send(decision, message).accepted
    assert decision.track.north_up and decision.track.last.station == pytest.approx((100., 30.), abs=.5)
    summary = status(decision)
    assert summary['track']['offset_frame'] == 'north'
    bad = request(request_id='bad')
    bad.offset_frame = 2
    response = send(decision, bad)
    assert not response.accepted and 'offset_frame' in response.reason and decision.track.north_up
    # 同一请求号换成相对跟踪算参数不同。
    relative = request(forward=30., left=0.)
    assert not send(decision, relative).accepted
