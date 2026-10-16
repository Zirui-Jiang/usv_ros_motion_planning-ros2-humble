"""Goals and anchors beyond the costmap are planned through the planning window."""
from dataclasses import replace

import numpy as np
import pytest

from common.models import AlgorithmStatus, GridSnapshot, VesselState
from path_planner.path_planner_core import path_is_clear_with_inflation_escape
from usv_decision.planning_window import window_prefix
from usv_decision.runtime import PlanningRequest, plan_navigation
from usv_navigation.configuration import resolve_parameters

GOAL = (1000., 0., 0.)


def parameters(**changes):
    return resolve_parameters({'dynamics.velocity_max': 3., 'dynamics.cruising_speed': 2.,
                               'dynamics.acceleration_min': -.3, 'dynamics.acceleration_max': .25,
                               'navigation.planning_timeout': 10., **changes})


# 以船为中心、边长 200 米、1 米/格的滚动地图；margin 10 米时规划窗口为 [-90, 90]²。
def grid(data=None, size=200):
    values = np.zeros((size, size), np.uint8) if data is None else data
    return GridSnapshot(values, 1., -size/2, -size/2, stamp=1.)


def block(data, x0, x1, y0, y1, size=200):
    data[int(y0+size/2):int(y1+size/2)+1, int(x0+size/2):int(x1+size/2)+1] = 254
    return data


def single(goal=GOAL, **changes):
    values = dict(version=1, goal=goal, state=VesselState(0., 0., stamp=1.), grid=grid(),
                  route=np.empty((0, 3)), parameters=parameters())
    values.update(changes)
    return PlanningRequest(**values)


def route(points, **changes):
    values = dict(version=1, goal=points[0][:3], state=VesselState(0., 0., stamp=1.), grid=grid(),
                  route=np.empty((0, 3)), parameters=parameters())
    values.update(changes)
    return PlanningRequest(**values, waypoints=tuple(points), waypoint_radius=1.5)


def window_clear(request, path):
    prefix = window_prefix(np.vstack((request.state.pose, path)), request.grid,
                           margin=request.parameters['navigation.planning_window_margin'])
    return prefix is not None and path_is_clear_with_inflation_escape(
        request.grid, prefix, 254.*request.parameters['obstacle_factor'])


# 验证：地图外的目标不再报错；路线末点是真实目标，轨迹留在窗口内，速度按真实剩余航程不提前减速。
def test_goal_beyond_costmap_is_planned_through_the_window():
    req = single()
    result = plan_navigation(req)
    assert result.status == AlgorithmStatus.SUCCESS, result.message
    assert result.searched
    np.testing.assert_array_equal(result.route[-1], GOAL)
    assert result.trajectory.goal == GOAL[:2]
    rows = result.trajectory.points
    assert np.all(np.abs(rows[:, 2:4]) < 90.)
    assert rows[:, 6].min() > .9*2.
    assert window_clear(req, result.route)


# 验证：下一拍复用旧路线只复核窗口内前缀，不搜索；窗口内直线段上出现障碍后才重搜并绕开。
def test_window_prefix_is_reused_until_it_is_blocked():
    first = plan_navigation(single())
    moved = single(state=VesselState(5., 0., stamp=2.), route=first.route)
    second = plan_navigation(moved)
    assert second.status == AlgorithmStatus.SUCCESS, second.message
    assert not second.searched
    np.testing.assert_array_equal(second.route[-1], GOAL)
    assert window_clear(moved, second.route)

    blocked = replace(moved, grid=grid(block(np.zeros((200, 200), np.uint8), 50., 55., -4., 4.)))
    third = plan_navigation(blocked)
    assert third.status == AlgorithmStatus.SUCCESS, third.message
    assert third.searched
    np.testing.assert_array_equal(third.route[-1], GOAL)
    assert window_clear(blocked, third.route)


# 验证：出口交点被占时路线经过朝外边上的替代出口点；整条朝外边被占时规划失败且不留候选路线。
def test_blocked_crossing_uses_a_side_gate_or_fails_cleanly():
    req = single(grid=grid(block(np.zeros((200, 200), np.uint8), 88., 92., -10., 10.)))
    result = plan_navigation(req)
    assert result.status == AlgorithmStatus.SUCCESS, result.message
    np.testing.assert_array_equal(result.route[-1], GOAL)
    assert abs(result.route[-2, 1]) > 10.
    assert window_clear(req, result.route)

    wall = single(grid=grid(block(np.zeros((200, 200), np.uint8), 88., 92., -100., 100.)))
    failed = plan_navigation(wall)
    assert failed.status == AlgorithmStatus.NO_PATH
    assert 'gate' in failed.message and not len(failed.route)


# 验证：航路模式只处理到第一个地图外航点，路线末点就是该航点，后面的航点本拍不出现。
def test_route_stops_at_the_first_anchor_beyond_the_costmap():
    points = ((30., 0., 0., 2.), (1000., 0., 0., 2.), (1000., 500., 0., 2.))
    req = route(points)
    result = plan_navigation(req)
    assert result.status == AlgorithmStatus.SUCCESS, result.message
    assert np.any(np.all(np.isclose(result.route[:, :2], points[0][:2]), axis=1))
    np.testing.assert_array_equal(result.route[-1, :2], points[1][:2])
    assert not np.any(np.all(np.isclose(result.route[:, :2], points[2][:2]), axis=1))
    assert result.trajectory.goal is None
    assert 'beyond the planning window' in result.message
    assert np.all(np.abs(result.trajectory.points[:, 2:4]) < 90.)


# 验证：开阔水面上远航点那一段被直连剪成一条直线；终段航点保留完成目标，预测不在窗口边上停船。
def test_open_water_leg_to_a_far_final_anchor_is_one_straight_segment():
    result = plan_navigation(route(((1000., 0., 0., 2.),)))
    assert result.status == AlgorithmStatus.SUCCESS, result.message
    np.testing.assert_allclose(result.route, [[0., 0., 0.], [1000., 0., 0.]])
    assert result.trajectory.goal == (1000., 0.)
    assert result.trajectory.points[-1, 6] > 1.


def test_route_anchor_beyond_a_walled_window_is_rejected():
    req = route(((1000., 0., 0., 2.),), grid=grid(block(np.zeros((200, 200), np.uint8), 88., 92., -100., 100.)))
    result = plan_navigation(req)
    assert result.status == AlgorithmStatus.NO_PATH
    assert 'gate' in result.message


# 验证：Hybrid A* 的单目标和航路远目标也能经出口点规划（远目标每拍重搜，不复用缓存）。
@pytest.mark.parametrize('mode', ['single', 'route'])
def test_hybrid_astar_plans_through_the_window(mode):
    cfg = parameters(planner_name='hybrid_astar')
    scene = grid(size=100)
    if mode == 'single':
        result = plan_navigation(single(grid=scene, parameters=cfg))
        assert result.trajectory.goal == GOAL[:2]
    else:
        result = plan_navigation(route(((*GOAL, 2.),), grid=scene, parameters=cfg))
    assert result.status == AlgorithmStatus.SUCCESS, result.message
    assert result.searched
    np.testing.assert_array_equal(result.route[-1, :2], GOAL[:2])
    assert np.all(np.abs(result.trajectory.points[:, 2:4]) < 40.)
