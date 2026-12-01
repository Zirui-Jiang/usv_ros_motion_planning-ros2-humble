# 规划进程避碰环节测试：不带避碰输入时与原来一致；对遇时给出右舷机动轨迹而缓存的全局路线不变；
# 代价地图里运动目标的痕迹被抹掉；航路模式的终点语义与回归点限制；排队请求继承最新避碰记忆。
"""Planning-worker integration of tactical collision avoidance."""
from concurrent.futures import Future

import numpy as np
import pytest

from collision_avoidance import Memory, Target
from common.models import AlgorithmStatus, GridSnapshot, VesselState
from usv_decision.avoidance import AvoidanceInput, AvoidanceOutcome
from usv_decision.runtime import LatestPlanWorker, PlanningRequest, PlanningResponse, plan_navigation
from usv_navigation.configuration import resolve_parameters

GOAL = (180.0, 0.0, 0.0)


def parameters(**changes):
    return resolve_parameters({'dynamics.velocity_max': 3., 'dynamics.cruising_speed': 2.,
                               'dynamics.acceleration_min': -.3, 'dynamics.acceleration_max': .25,
                               'navigation.planning_timeout': 10., **changes})


# 以船为中心、边长 400 米、1 米/格的地图。
def grid(data=None, size=400):
    values = np.zeros((size, size), np.uint8) if data is None else data
    return GridSnapshot(values, 1., -size / 2, -size / 2, stamp=1.)


def head_on(x=150.0, y=0.0):
    return Target('h', x, y, -2.0, 0.0, 4.27, 1.0, 'test')


def request(targets=None, memory=Memory(), data=None, **changes):
    values = dict(version=1, goal=GOAL, state=VesselState(0., 0., 0., 2., stamp=1.), grid=grid(data),
                  route=np.empty((0, 3)), parameters=parameters(), desired_speed_mps=2.0)
    values.update(changes)
    avoidance = None if targets is None else AvoidanceInput(tuple(targets), memory)
    return PlanningRequest(**values, avoidance=avoidance)


# 不带避碰输入：响应里没有避碰结果；带空输入时轨迹与不带时相同。
def test_without_targets_planning_is_unchanged():
    plain = plan_navigation(request())
    empty = plan_navigation(request(targets=[]))
    assert plain.status == empty.status == AlgorithmStatus.SUCCESS
    assert plain.avoidance is None
    assert isinstance(empty.avoidance, AvoidanceOutcome) and empty.avoidance.memory == Memory()
    np.testing.assert_allclose(plain.trajectory.points, empty.trajectory.points)
    np.testing.assert_allclose(plain.route, empty.route)


# 对遇：轨迹向右舷（南）偏出，记忆里有机动和对遇局面；缓存的全局路线仍是原路线；终点仍是请求的目标。
def test_head_on_produces_starboard_maneuver_trajectory():
    plain = plan_navigation(request())
    result = plan_navigation(request(targets=[head_on()]))
    assert result.status == AlgorithmStatus.SUCCESS, result.message
    outcome = result.avoidance
    assert outcome.memory.maneuver is not None and outcome.memory.maneuver.offset_deg > 0
    assert outcome.memory.encounters[0].situation == 'HEAD_ON'
    assert result.message.startswith('collision avoidance:')
    assert result.trajectory.points[-1, 3] < -5.0
    assert result.trajectory.goal == pytest.approx(GOAL[:2])
    np.testing.assert_allclose(result.route, plain.route)
    assert outcome.polyline is not None and outcome.polyline[:, 1].min() < 0 <= outcome.polyline[:, 1].max() + 1.0
    assert outcome.diagnostics['decision'] == 'new'


# 运动目标此刻画在航线上（激光看到的样子）：避碰时抹掉，不绕行它此刻的位置；不避碰时原规划须绕开或失败。
def test_moving_target_cells_are_masked():
    data = np.zeros((400, 400), np.uint8)
    data[195:206, 335:346] = 254          # around (140, 0)
    target = Target('m', 140.0, 0.0, 0.0, 2.0, 4.0, 1.0)
    plain = plan_navigation(request(data=data))
    masked = plan_navigation(request(targets=[target], data=data))
    assert masked.status == AlgorithmStatus.SUCCESS, masked.message
    assert np.abs(masked.route[:, 1]).max() < 1.0
    assert plain.status != AlgorithmStatus.SUCCESS or np.abs(plain.route[:, 1]).max() > 3.0


# 航路模式：非终段轨迹不带终点，回归点不越过下一个航点。
def test_route_mode_maneuver_semantics():
    waypoints = ((120.0, 0.0, 0.0, 2.0), (180.0, 0.0, 0.0, 2.0))
    result = plan_navigation(request(targets=[head_on(170.0)], goal=waypoints[0][:3], waypoints=waypoints,
                                     waypoint_radius=3.0))
    assert result.status == AlgorithmStatus.SUCCESS, result.message
    maneuver = result.avoidance.memory.maneuver
    assert maneuver is not None
    assert result.trajectory.goal is None
    assert maneuver.rejoin[0] <= 120.0 + 1e-6


# 上一拍的机动保持：带着记忆的请求在 commit_time 内继续同一个机动。
def test_memory_carries_the_maneuver_forward():
    first = plan_navigation(request(targets=[head_on()]))
    later_state = VesselState(2.0, -0.6, -0.4, 2.0, stamp=2.0)
    second = plan_navigation(request(targets=[head_on(148.0)], memory=first.avoidance.memory, state=later_state,
                                     route=first.route, grid=GridSnapshot(np.zeros((400, 400), np.uint8), 1.,
                                                                          -198., -200., stamp=2.)))
    assert second.avoidance.diagnostics['decision'] in ('commit', 'keep')
    assert second.avoidance.memory.maneuver.started == first.avoidance.memory.maneuver.started


# 避碰决策出错时不影响导航：返回原航线结果，诊断里记下错误，机动被清掉。
def test_avoidance_failure_falls_back_to_the_route(monkeypatch):
    import usv_decision.avoidance as avoidance

    def broken(*args, **kwargs):
        raise RuntimeError("injected")

    plain = plan_navigation(request())
    monkeypatch.setattr(avoidance, "decide", broken)
    result = plan_navigation(request(targets=[head_on()]))
    assert result.status == AlgorithmStatus.SUCCESS
    assert result.avoidance.diagnostics["decision"] == "error" and "injected" in result.avoidance.diagnostics["error"]
    assert result.avoidance.memory.maneuver is None
    np.testing.assert_allclose(result.trajectory.points, plain.trajectory.points)
    # 目标数据坏到连筛选都失败时同样照常规划。
    monkeypatch.setattr(avoidance, "select_targets", broken)
    assert plan_navigation(request(targets=[head_on()])).status == AlgorithmStatus.SUCCESS


# 排队中的同版本请求换上刚完成结果的避碰记忆（以及路线）。
def test_pending_request_inherits_latest_memory():
    class Executor:
        def __init__(self):
            self.futures = []

        def submit(self, function, request):
            future = Future()
            self.futures.append((future, request))
            return future

        def shutdown(self, **kwargs):
            pass

    executor = Executor()
    worker = LatestPlanWorker(executor)
    first, pending = request(targets=[head_on()]), request(targets=[head_on(148.0)])
    worker.offer(first)
    worker.offer(pending)
    remembered = Memory(None, ())
    result = PlanningResponse(1, AlgorithmStatus.SUCCESS, np.array([[1.0, 2.0, 0.0]]), plan_navigation(request()).trajectory,
                              0.0, avoidance=AvoidanceOutcome(remembered, {}))
    executor.futures[0][0].set_result(result)
    assert worker.poll() is result
    started = executor.futures[1][1]
    assert started.avoidance.memory is remembered
    assert started.avoidance.targets == pending.avoidance.targets
    np.testing.assert_allclose(started.route, [[1.0, 2.0, 0.0]])
    worker.close()


# 独立安全复核：对遇时发布的机动轨迹经过复核（通过、净距不小于碰撞净距），三自由度可达性校核也做了；
# 状态里带风险等级。
def test_published_maneuver_is_reviewed():
    result = plan_navigation(request(targets=[head_on()]))
    diagnostics = result.avoidance.diagnostics
    assert diagnostics['review']['passed'] and diagnostics['review']['clearance'] >= 5.0
    assert diagnostics['review_checks'] >= 1 and diagnostics['reachability_checks'] >= 1
    assert diagnostics['risk_levels']['h'] in ('DANGER', 'EMERGENCY')
    assert not diagnostics.get('emergency')


# 目标贴着船（已在碰撞净距内）：任何轨迹都通不过复核，给出最小风险参考、标记紧急处置并请求人工接管，导航不中断。
def test_unavoidable_contact_is_an_emergency():
    close = Target('c', 6.0, 0.0, -2.0, 0.0, 2.0, 1.0, 'test')
    result = plan_navigation(request(targets=[close]))
    assert result.status == AlgorithmStatus.SUCCESS, result.message
    diagnostics = result.avoidance.diagnostics
    assert diagnostics.get('emergency') and diagnostics.get('takeover_request')
    assert not diagnostics['review']['passed']
    assert 'EMERGENCY' in result.message


# 预测型动态窗口作为局部规划方法：对遇时同样给出右舷机动并通过复核。
def test_dwa_local_planner_through_the_worker():
    result = plan_navigation(request(targets=[head_on()],
                                     parameters=parameters(**{'collision_avoidance.local_planner': 'dwa'})))
    assert result.status == AlgorithmStatus.SUCCESS, result.message
    maneuver = result.avoidance.memory.maneuver
    assert maneuver is not None and (maneuver.offset_deg > 0 or maneuver.speed_factor < 1)
    assert result.avoidance.diagnostics['review']['passed']


# 航路模式回航线：船偏在航段（-50,0）→（180,0）北侧 20 米、附近只有一条驶离的目标。给了航段起点，避碰按原航段算横距，
# 平滑回航线；不给时航线从船位连起，横距为零，船斜着直奔航点（现场日志 4"避让后与航线平行"的原因）。
def test_route_mode_avoidance_returns_to_the_original_leg():
    away = Target('a', -150.0, 150.0, -2.0, 0.0, 4.27, 1.0, 'test')
    cfg = parameters(**{'usv_simulation.trajectory_planner.los.trajectory_time': 60.})
    waypoints = ((180.0, 0.0, 0.0, 2.0),)

    def plan(**changes):
        result = plan_navigation(request(targets=[away], goal=waypoints[0][:3], waypoints=waypoints,
                                         waypoint_radius=3.0, parameters=dict(cfg),
                                         state=VesselState(0., 20., 0., 2., stamp=1.), **changes))
        assert result.status == AlgorithmStatus.SUCCESS, result.message
        rows = result.trajectory.points
        return result, float(np.interp(60.0, rows[:, 2], rows[:, 3]))

    joined, y_joined = plan(leg_start=(-50.0, 0.0))
    direct, y_direct = plan()
    assert joined.avoidance.diagnostics['decision'] == 'return'
    assert abs(y_joined) < 3.0
    assert direct.avoidance.diagnostics['decision'] == 'clear'
    assert y_direct > 10.0
