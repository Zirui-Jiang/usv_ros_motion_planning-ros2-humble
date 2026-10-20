# 验证决策节点的靠离泊服务：请求校验、靠泊“航渡 → 等细代价地图 → 平移”的任务交接、离泊的起点核验和到点转艏、
# 代价地图档位（航路 / 靠泊）随任务切换，以及平移完成和中止。
"""Berthing service: validation, approach-to-translation handover, costmap profile switching and completion."""
import json
import math

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
from common.models import GridSnapshot, VesselState
from trajectory_planner.trajectory import Trajectory
from usv_decision.decision import DecisionNode, STABLE_MAP_COUNT
from usv_navigation_interfaces.msg import ControlReport
from usv_navigation_interfaces.srv import Berth, StopNavigation

# 两台全回转桨的 WAM-V：能产生横向力，船体占用 5.7 × 2.5 米。
WAMV = tuple(item for assignment in (
    'dynamics.name:=wamv', 'dynamics.type:=Azimuth', 'dynamics.max_force:=250.0',
    'dynamics.max_lateral_force:=200.0', 'dynamics.D:=1.027', 'dynamics.thruster_x:=-2.374',
    'dynamics.velocity_max:=1.5', 'navigation.footprint_length:=5.7',
    'navigation.footprint_width:=2.5') for item in ('-p', assignment))
# ocean 世界的泊位：靠好船位、艏向 0，泊前点在正南 9 米。
BERTH, APPROACH = (65., 8.25, 0.), (65., -.75)


def make_node(arguments=()):
    rclpy.init(args=['--ros-args', '-r', '__ns:=/berth_decision', *arguments])
    node = DecisionNode()
    node.peers['control'].observe('control', 1, 0.)
    node.references, node.statuses, node.profiles = [], [], []
    node.reference_pub.publish = node.references.append
    node.status_pub.publish = lambda message: node.statuses.append(json.loads(message.data))
    node.profile_pub.publish = lambda message: node.profiles.append(message.data)
    return node


@pytest.fixture
def decision():
    node = make_node(WAMV)
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.shutdown()


@pytest.fixture
def otter():
    node = make_node()
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.shutdown()


# 给决策一份新鲜的船舶状态和代价地图；blocked 为要标成致命障碍的 (x, y) 点。地图覆盖 x 50~80、y -10~20。
# maps 是按这个分辨率连续“收到”的地图张数：默认已经够数，细地图算是稳定就位；给 1 表示刚切过来的第一张。
def place(node, x, y, psi=0., blocked=(), resolution=.25, maps=STABLE_MAP_COUNT):
    now = node.now_seconds()
    node.state = VesselState(x, y, psi, stamp=now, frame_id=node.frame)
    cells = round(30. / resolution)
    data = np.zeros((cells, cells), dtype=np.uint8)
    for bx, by in blocked:
        data[math.floor((by + 10.) / resolution), math.floor((bx - 50.) / resolution)] = 254
    node.grid = GridSnapshot(data, resolution, 50., -10., now, node.frame)
    for _ in range(maps):
        node._map_updated()


def request(node, operation=Berth.Request.BERTH, request_id='berth', speed=.8, berth=BERTH, approach=APPROACH):
    value = Berth.Request(request_id=request_id, operation=operation, desired_speed_mps=speed)
    value.header.frame_id = node.frame
    value.berth.x, value.berth.y, value.berth.theta = berth
    value.approach.x, value.approach.y = approach
    return value


def send(node, value):
    return node._berth(value, Berth.Response())


def report(node, **kwargs):
    return ControlReport(control_session='control', planner_session=node.session,
                         task_id=node.task_id, reference_sequence=node.sequence, **kwargs)


# 航渡段已经发出一条到泊前点的终段轨迹：单航点航路只认终段参考之后的到点回报。
def terminal_reference(node):
    node.trajectory = Trajectory([[0., 0., node.state.x, node.state.y, node.state.psi, 0., 0., 0.]],
                                 node.now_seconds(), node.frame, APPROACH)
    node._publish_reference()


# 航渡段到达泊前点：航控回报任务完成。地图参数原样传给 place。
def arrive(node, x=65.3, y=-1., psi=.4, **grid):
    place(node, x, y, psi, **grid)
    terminal_reference(node)
    node._on_control_report(report(node, task_finished=True, state='GOAL_REACHED'))


# PREPARE 阶段已经等过了 berth_map_timeout。
def expire_prepare(node):
    node._prepare_started -= node.config['navigation.berth_map_timeout'] + 1.
    node._advance_prepare()


# 没有横向力的船模（Otter）不接受靠离泊。
def test_vessel_without_lateral_force_rejects_berthing(otter):
    for operation in (Berth.Request.BERTH, Berth.Request.UNBERTH):
        response = send(otter, request(otter, operation))
        assert not response.accepted and 'lateral force' in response.reason
    assert otter.goal is None and otter.berth_task is None and otter.task_id == 0


# 每一项校验失败都不改动当前任务。
@pytest.mark.parametrize('changes, message', [
    (dict(request_id=' '), 'request_id'),
    (dict(operation=0), 'operation'),
    (dict(operation=3), 'operation'),
    (dict(speed=0.), 'desired_speed_mps'),
    (dict(speed=2.), 'desired_speed_mps'),
    (dict(speed=math.nan), 'finite'),
    (dict(berth=(65., math.inf, 0.)), 'finite'),
    (dict(approach=(math.nan, 0.)), 'finite'),
    # 泊前点与泊位重合，或离得比平移折线上限还远。
    (dict(approach=(65., 8.)), 'apart'),
    (dict(approach=(65., -30.)), 'apart'),
])
def test_invalid_request_leaves_the_task_unchanged(decision, changes, message):
    response = send(decision, request(decision, **changes))
    assert not response.accepted and message in response.reason
    assert decision.goal is None and decision.berth_task is None and decision.task_id == 0


def test_request_without_frame_is_rejected(decision):
    value = request(decision)
    value.header.frame_id = ''
    response = send(decision, value)
    assert not response.accepted and 'frame_id' in response.reason
    assert decision.goal is None


# 靠泊受理：先按单航点航路去泊前点；重复请求幂等，同号不同参数拒绝，已有任务时新请求报 BUSY。
def test_berth_starts_as_a_single_waypoint_route_to_the_approach_point(decision):
    accepted = send(decision, request(decision))
    assert accepted.accepted and accepted.reason == 'ACCEPTED' and accepted.task_id == decision.task_id
    assert decision.motion_mode == 'NAVIGATE'
    assert decision.goal == (65., -.75, 0.) and decision.desired_speed_mps == .8
    assert decision.route_progress.points == ((65., -.75, 0., .8),)
    assert (decision.berth_task.operation, decision.berth_task.phase) == ('BERTH', 'APPROACH')
    # 还没有终段轨迹时参考按途经处理，航控不会据此判到点。
    reference = decision.references[-1]
    assert reference.active and reference.motion_mode == 'NAVIGATE' and reference.pass_through
    assert not reference.guard_on_arrival and list(reference.route_x) == []
    snapshot = (decision.task_id, decision.version)
    assert send(decision, request(decision)).reason == 'IDEMPOTENT'
    changed = send(decision, request(decision, speed=.5))
    assert not changed.accepted and changed.task_id == accepted.task_id
    busy = send(decision, request(decision, request_id='second'))
    assert not busy.accepted and busy.reason.startswith('BUSY')
    assert (decision.task_id, decision.version) == snapshot
    decision._publish_status()
    assert decision.statuses[-1]['berth'] == dict(
        operation='BERTH', phase='APPROACH', berth=[65., 8.25, 0.], approach=[65., -.75])
    # 还不知道船位时不切代价地图。
    assert decision.statuses[-1]['costmap_profile'] == 'route'
    assert (decision.statuses[-1]['waypoint_count'], decision.statuses[-1]['passed_waypoints']) == (1, 0)


# 航渡段的规划请求带上泊前点这一个航点和航渡航速，走 0211 航路的规划（plan_route_navigation）。
def test_approach_planning_uses_the_route_planner(decision):
    offered = []
    decision.worker.offer = offered.append
    place(decision, 40., -5.)
    assert send(decision, request(decision)).accepted
    assert offered and offered[-1].waypoints == ((65., -.75, 0., .8),)
    assert offered[-1].goal == (65., -.75, 0.) and offered[-1].desired_speed_mps == .8


# 航渡段只认终段参考之后的到点回报：还没发出终段轨迹时的完成回报不交接平移。
def test_approach_finish_requires_a_terminal_reference(decision):
    send(decision, request(decision))
    place(decision, 65.3, -1., .4)
    decision._on_control_report(report(decision, task_finished=True, state='GOAL_REACHED'))
    assert decision.berth_task.phase == 'APPROACH' and decision.motion_mode == 'NAVIGATE'
    terminal_reference(decision)
    decision._on_control_report(report(decision, task_finished=True, state='GOAL_REACHED'))
    assert decision.berth_task.phase == 'TRANSLATE'


# 到达泊前点且细代价地图已就位：先换一个内部任务号发一条零推力等待的参考（PREPARE），检查通过后再换号进入平移；
# 对外的请求号和任务号不变，折线和保持艏向随参考送出，状态不出现“已完成”。
def test_arrival_at_the_approach_point_hands_over_to_translation(decision):
    accepted = send(decision, request(decision))
    arrive(decision)
    assert decision.motion_mode == 'TRANSLATE' and decision.mode == 'TRANSLATING'
    assert decision.task_id == accepted.task_id + 2
    assert (decision.request_id, decision.accepted_task_id) == ('berth', accepted.task_id)
    assert decision.goal == BERTH and decision.berth_task.phase == 'TRANSLATE'
    # PREPARE 发给航控的是非活动参考：零推力等待，不做当前船体检查。
    waiting = [message for message in decision.references if message.state == 'WAITING_BERTH_MAP']
    assert waiting and all(not message.active and not list(message.points)
                           and message.task_id == accepted.task_id + 1 for message in waiting)
    reference = decision.references[-1]
    assert reference.active and reference.motion_mode == 'TRANSLATE' and reference.task_id == decision.task_id
    assert (list(reference.route_x), list(reference.route_y)) == ([65., 65.], [-.75, 8.25])
    assert (reference.goal.x, reference.goal.y, reference.goal.theta) == BERTH
    assert list(reference.points) == [] and not reference.guard_on_arrival
    assert not any(message.state == 'GOAL_REACHED' for message in decision.references)
    decision._publish_status()
    status = decision.statuses[-1]
    # 测试里没有航控和感知心跳，对外状态是等待模块；任务身份和模式照常给出。
    assert status['state'] != 'GOAL_REACHED' and status['motion_mode'] == 'TRANSLATE'
    assert (status['task_id'], status['current_task_id']) == (accepted.task_id, decision.task_id)
    assert status['berth']['phase'] == 'TRANSLATE' and status['costmap_profile'] == 'berth'
    # 航渡段的单航点航路已走完。
    assert (status['waypoint_count'], status['passed_waypoints']) == (1, 1)
    # 平移靠续租：定时重发也递增序号。
    sequence = decision.sequence
    decision._publish_reference(changed=False)
    assert decision.sequence == sequence + 1
    assert list(decision.references[-1].route_y) == [-.75, 8.25]


# 代价地图档位状态机：靠泊任务中船进到泊前点周围 40 米以内才请求细格，之后保持到任务结束，结束后回到航路配置。
def test_costmap_profile_follows_the_berthing_task(decision):
    # 这里有船舶状态和地图，受理后会投递规划；测试只看档位，不起规划子进程。
    decision.worker.offer = lambda planning_request: None
    # 没有任务时即使船就在泊位旁也用航路配置。
    place(decision, 65., -1.)
    decision._update_costmap_profile()
    assert decision.costmap_profile == 'route' and decision.profiles == []
    place(decision, 20., -10.)
    assert send(decision, request(decision)).accepted
    decision._update_costmap_profile()
    # 离泊前点约 46 米，还在航渡。
    assert decision.costmap_profile == 'route' and decision.profiles == []
    place(decision, 30., -5.)
    decision._update_costmap_profile()
    assert decision.costmap_profile == 'berth' and decision.profiles == ['berth']
    # 切过去以后不因为距离抖动来回切。
    place(decision, 20., -10.)
    decision._update_costmap_profile()
    assert decision.profiles == ['berth']
    # 船舶状态过期时也保持。
    decision.state = None
    decision._update_costmap_profile()
    assert decision.profiles == ['berth']
    decision._reset_task('CANCELLED')
    decision._update_costmap_profile()
    assert decision.costmap_profile == 'route' and decision.profiles == ['berth', 'route']
    # 档位随状态每秒重发，感知中途重启后也能拿到。
    decision._publish_status()
    assert decision.profiles[-1] == 'route' and decision.statuses[-1]['costmap_profile'] == 'route'


# 到泊前点时地图还是航路用的粗格：停在 PREPARE 零推力等，不按普通导航去规划平移终点；
# 细地图连续收到几张之后才做检查并开始平移，刚切过来的第一张不算。
def test_translation_waits_until_the_fine_costmap_is_stable(decision):
    accepted = send(decision, request(decision))
    arrive(decision, resolution=5.)
    assert decision.berth_task.phase == 'PREPARE' and decision.mode == 'WAITING_BERTH_MAP'
    assert decision.motion_mode == 'NAVIGATE' and decision.goal == BERTH and decision.trajectory is None
    assert decision.task_id == accepted.task_id + 1 and decision.accepted_task_id == accepted.task_id
    assert decision.costmap_profile == 'berth' and decision.profiles == ['berth']
    reference = decision.references[-1]
    assert not reference.active and list(reference.points) == [] and reference.state == 'WAITING_BERTH_MAP'
    # 任务本身还在：对外仍是忙，状态里带着靠泊信息。
    assert not send(decision, request(decision, request_id='second')).accepted
    offered = []
    decision.worker.offer = offered.append
    decision._planning()
    assert offered == []
    decision._advance_prepare()
    assert decision.berth_task.phase == 'PREPARE'
    place(decision, 65.3, -1., .4, maps=1)
    decision._advance_prepare()
    assert decision.berth_task.phase == 'PREPARE' and decision.motion_mode == 'NAVIGATE'
    place(decision, 65.3, -1., .4, maps=STABLE_MAP_COUNT - 1)
    decision._advance_prepare()
    assert decision.motion_mode == 'TRANSLATE' and decision.berth_task.phase == 'TRANSLATE'
    assert decision.task_id == accepted.task_id + 2
    assert list(decision.references[-1].route_y) == [-.75, 8.25]


# 细代价地图迟迟不来（例如感知没有靠泊档）：等到超时，任务以 BERTH_FAILED 结束并回到航路配置。
def test_missing_fine_costmap_fails_the_task_after_the_timeout(decision):
    send(decision, request(decision))
    arrive(decision, resolution=5.)
    decision._prepare_started -= decision.config['navigation.berth_map_timeout'] - 5.
    place(decision, 65.3, -1., .4, resolution=5.)
    decision._advance_prepare()
    assert decision.berth_task.phase == 'PREPARE'
    expire_prepare(decision)
    assert decision.mode == 'BERTH_FAILED' and 'Fine costmap' in decision.reason
    assert decision.goal is None and decision.berth_task is None
    assert not decision.references[-1].active and decision.references[-1].state == 'BERTH_FAILED'
    decision._update_costmap_profile()
    assert decision.profiles == ['berth', 'route']


# 航渡任务迟到的完成回报不会再触发一次交接，也不会把平移任务结束掉。
def test_late_approach_reports_do_not_finish_the_translation(decision):
    send(decision, request(decision))
    stale = report(decision, task_finished=True, state='GOAL_REACHED')
    arrive(decision)
    task = decision.task_id
    decision._on_control_report(stale)
    assert decision.task_id == task and decision.motion_mode == 'TRANSLATE'


# 平移完成必须是到位后的零推力回报；带推力或状态不对的回报都不算。
def test_translation_finishes_only_on_a_zero_thrust_goal_report(decision):
    accepted = send(decision, request(decision))
    arrive(decision)
    decision._on_control_report(report(decision, state='TRANSLATING', reason='MOVE', lateral=.3))
    decision._on_control_report(report(decision, task_finished=True, state='GOAL_REACHED', lateral=.1))
    decision._on_control_report(report(decision, task_finished=True, state='TRANSLATING'))
    future = report(decision, task_finished=True, state='GOAL_REACHED')
    future.reference_sequence = decision.sequence + 5
    decision._on_control_report(future)
    assert decision.motion_mode == 'TRANSLATE' and decision.goal == BERTH
    decision._on_control_report(report(decision, task_finished=True, state='GOAL_REACHED'))
    assert decision.mode == 'GOAL_REACHED' and decision.goal is None
    assert decision.motion_mode == 'NAVIGATE' and decision.berth_task is None
    assert decision.translation_path is None
    assert (decision.request_id, decision.accepted_task_id) == ('berth', accepted.task_id)
    assert not decision.references[-1].active and decision.references[-1].state == 'GOAL_REACHED'
    decision._update_costmap_profile()
    decision._publish_status()
    status = decision.statuses[-1]
    assert status['state'] == 'GOAL_REACHED' and status['berth'] is None and status['costmap_profile'] == 'route'
    # 完成后可以接受新的请求。
    place(decision, 65., 8.25)
    assert send(decision, request(decision, Berth.Request.UNBERTH, 'leave')).accepted


# 平移扫掠上有障碍或船体已压到障碍：不开始平移，任务立即以 BERTH_FAILED 结束。
@pytest.mark.parametrize('blocked, message', [((65., 4.), 'sweep'), ((65.3, -1.), 'footprint')])
def test_failed_translation_check_ends_the_task_as_berth_failed(decision, blocked, message):
    send(decision, request(decision))
    arrive(decision, blocked=[blocked])
    assert decision.mode == 'BERTH_FAILED' and message in decision.reason
    assert decision.goal is None and decision.berth_task is None and decision.motion_mode == 'NAVIGATE'
    assert not decision.references[-1].active and decision.references[-1].state == 'BERTH_FAILED'


# 船舶状态过期或地图没了：先在 PREPARE 等着，超时才以 BERTH_FAILED 结束。
@pytest.mark.parametrize('case, message', [('state', 'stale'), ('map', 'Fine costmap')])
def test_stale_inputs_wait_in_prepare_until_the_timeout(decision, case, message):
    send(decision, request(decision))
    place(decision, 65.3, -1., .4)
    if case == 'state':
        decision.state = VesselState(65.3, -1., .4, stamp=decision.now_seconds() - 5., frame_id=decision.frame)
    else:
        decision.grid = None
    terminal_reference(decision)
    decision._on_control_report(report(decision, task_finished=True, state='GOAL_REACHED'))
    assert decision.berth_task.phase == 'PREPARE' and decision.goal == BERTH
    expire_prepare(decision)
    assert decision.mode == 'BERTH_FAILED' and message in decision.reason
    assert decision.goal is None and decision.berth_task is None


# 离泊：船必须就在泊位点附近才受理；受理后立即请求细代价地图，就位并检查通过后直接平移到离泊点。
def test_unberth_requires_the_vessel_at_the_berth_and_translates_directly(decision):
    leaving = request(decision, Berth.Request.UNBERTH, 'leave', speed=0.)
    assert 'state' in send(decision, leaving).reason
    place(decision, 60., 0.)
    far = send(decision, leaving)
    assert not far.accepted and 'from the berth' in far.reason
    assert decision.goal is None and decision.task_id == 0 and decision.profiles == []
    # 泊位里是航路用的粗格：受理后停在 PREPARE，马上请求细格。
    place(decision, 65.2, 8.2, .02, resolution=5.)
    accepted = send(decision, leaving)
    assert accepted.accepted and accepted.task_id == decision.task_id
    assert decision.berth_task.phase == 'PREPARE' and decision.mode == 'WAITING_BERTH_MAP'
    # 平移保持船的实际艏向；请求的艏向 0 与它只差 0.02 弧度，在容差内，到点不再转艏。
    assert decision.goal == (65., -.75, .02) and decision.profiles == ['berth']
    assert send(decision, leaving).reason == 'IDEMPOTENT'
    place(decision, 65.2, 8.2, .02)
    decision._advance_prepare()
    assert decision.motion_mode == 'TRANSLATE' and decision.mode == 'TRANSLATING'
    assert decision.task_id == accepted.task_id + 1 and decision.accepted_task_id == accepted.task_id
    assert (decision.berth_task.operation, decision.berth_task.phase) == ('UNBERTH', 'TRANSLATE')
    reference = decision.references[-1]
    assert reference.motion_mode == 'TRANSLATE' and reference.active
    assert (list(reference.route_x), list(reference.route_y)) == ([65.], [-.75])
    decision._on_control_report(report(decision, task_finished=True, state='GOAL_REACHED'))
    assert decision.mode == 'GOAL_REACHED' and decision.goal is None
    decision._update_costmap_profile()
    assert decision.profiles == ['berth', 'route']


# 离泊请求的艏向与船的艏向不同：先保持船的艏向平移到离泊点，到点后换内部任务号在离泊点原地转艏（TURN），
# 转完停稳才算完成；对外任务号不变，代价地图保持细格，上一段的迟到回报不算完成。
def test_unberth_turns_to_the_requested_heading_after_the_translation(decision):
    place(decision, 65.2, 8.2, .02)
    accepted = send(decision, request(decision, Berth.Request.UNBERTH, 'leave', speed=0.,
                                      berth=(65., 8.25, math.pi / 2)))
    assert accepted.accepted and decision.berth_task.phase == 'TRANSLATE'
    assert decision.goal == (65., -.75, .02)
    first = report(decision, task_finished=True, state='GOAL_REACHED')
    decision.state = VesselState(65., -.75, .01, stamp=decision.now_seconds(), frame_id=decision.frame)
    decision._on_control_report(first)
    assert decision.berth_task.phase == 'TURN' and decision.mode == 'TRANSLATING'
    assert decision.task_id > first.task_id and decision.accepted_task_id == accepted.task_id
    assert decision.goal == pytest.approx((65., -.75, math.pi / 2))
    reference = decision.references[-1]
    assert reference.motion_mode == 'TRANSLATE' and reference.active
    assert (list(reference.route_x), list(reference.route_y)) == ([65.], [-.75])
    assert decision.profiles == ['berth']
    decision._on_control_report(first)
    assert decision.berth_task.phase == 'TURN'
    decision._on_control_report(report(decision, task_finished=True, state='GOAL_REACHED'))
    assert decision.mode == 'GOAL_REACHED' and decision.berth_task is None
    assert (decision.request_id, decision.accepted_task_id) == ('leave', accepted.task_id)


# 离泊的平移扫掠上有障碍：细地图已就位时受理后立即检查，任务以 BERTH_FAILED 结束。
def test_unberth_with_a_blocked_sweep_fails_after_acceptance(decision):
    place(decision, 65.2, 8.2, blocked=[(65., 2.)])
    response = send(decision, request(decision, Berth.Request.UNBERTH, 'leave', speed=0.))
    assert response.accepted
    assert decision.mode == 'BERTH_FAILED' and 'sweep' in decision.reason
    assert decision.goal is None and decision.berth_task is None


# 主动制动（0331）和对端重启都会结束靠离泊任务，不会自行恢复；代价地图回到航路配置。
def test_stop_and_peer_restart_end_the_berthing_task(decision):
    send(decision, request(decision))
    arrive(decision)
    stopped = decision._stop(StopNavigation.Request(request_id='stop', superseded_request_ids=['berth']),
                             StopNavigation.Response())
    assert stopped.accepted and decision.motion_mode == 'BRAKE'
    assert decision.berth_task is None and decision.translation_path is None
    assert list(decision.references[-1].route_x) == []
    decision._update_costmap_profile()
    assert decision.profiles == ['berth', 'route']
    assert not send(decision, request(decision)).accepted
    decision._on_control_report(report(decision, task_finished=True, state='STOPPED'))
    # 没有船舶状态时受理后不投递规划，测试里不必起规划子进程。
    decision.state = None
    assert send(decision, request(decision, request_id='again')).accepted
    arrive(decision)
    decision._on_peer_restart('control')
    assert decision.mode == 'MODULE_RESTART' and decision.goal is None and decision.berth_task is None
