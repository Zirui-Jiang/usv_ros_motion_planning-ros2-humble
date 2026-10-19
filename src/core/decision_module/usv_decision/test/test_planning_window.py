"""Planning window: gates for goals beyond the costmap and in-window prefixes."""
import math

import numpy as np
import pytest

from common.models import GridSnapshot
from usv_decision.planning_window import (inside_window, is_beyond, planning_gate,
                                          window_bounds, window_prefix)


# 以 (0, 0) 为中心、边长 100 米、1 米/格的地图；margin 10 米时规划窗口为 [-40, 40]²。
def grid(data=None):
    values = np.zeros((100, 100), np.uint8) if data is None else data
    return GridSnapshot(values, 1., -50., -50.)


def cell(x, y):
    return int(math.floor(y+50.)), int(math.floor(x+50.))


# 验证：内缩不小于一格、不大于短边四分之一，负值拒绝。
def test_window_bounds_clamp_the_margin():
    scene = GridSnapshot(np.zeros((80, 100), np.uint8), 1.)
    assert window_bounds(scene, 10.) == (10., 10., 90., 70.)
    assert window_bounds(scene, 0.) == (1., 1., 99., 79.)
    assert window_bounds(scene, 50.) == (20., 20., 80., 60.)
    with pytest.raises(ValueError):
        window_bounds(scene, -1.)


def test_beyond_and_inside_window_predicates():
    scene = grid()
    assert is_beyond(scene, (60., 0.)) and not is_beyond(scene, (45., 0.))
    assert inside_window(scene, (40., -40.), margin=10.)
    assert not inside_window(scene, (45., 0.), margin=10.)


# 验证：交点可通行时出口点就是引导线与窗口边界的交点，艏向指向窗口外的引导点。
@pytest.mark.parametrize('target, expected', [((1000., 0.), (40., 0.)), ((1000., 500.), (40., 20.)),
                                              ((-1000., 0.), (-40., 0.)), ((0., -1000.), (0., -40.))])
def test_free_crossing_is_the_gate(target, expected):
    gate, index = planning_gate(((0., 0.), target), grid(), margin=10.)
    np.testing.assert_allclose(gate[:2], expected, atol=1e-9)
    assert gate[2] == pytest.approx(math.atan2(target[1]-expected[1], target[0]-expected[0]))
    assert index == 1


# 验证：交点被占时沿朝外的那条边找最近的可通行点，不会跑到其他边。
def test_blocked_crossing_slides_along_the_facing_side():
    data = np.zeros((100, 100), np.uint8)
    data[cell(0., -5.)[0]:cell(0., 5.)[0]+1, cell(38., 0.)[1]:cell(42., 0.)[1]+1] = 254
    scene = grid(data)
    gate, _ = planning_gate(((0., 0.), (1000., 0.)), scene, margin=10.)
    assert gate[0] == pytest.approx(40.)
    assert 5. < abs(gate[1]) <= 7.
    assert not scene.is_blocked(gate[0], gate[1])
    assert gate[2] == pytest.approx(math.atan2(-gate[1], 1000.-gate[0]))


def test_fully_blocked_facing_side_has_no_gate():
    data = np.zeros((100, 100), np.uint8)
    data[:, cell(39., 0.)[1]:cell(41., 0.)[1]+1] = 254
    assert planning_gate(((0., 0.), (1000., 0.)), grid(data), margin=10.) is None


# 验证：目标在对角方向时两条朝外边都参与；东边整列被占时出口点落在北边。
def test_diagonal_target_can_use_either_facing_side():
    data = np.zeros((100, 100), np.uint8)
    data[:, cell(40., 0.)[1]] = 254
    gate, _ = planning_gate(((0., 0.), (1000., 1000.)), grid(data), margin=10.)
    assert gate[1] == pytest.approx(40.) and gate[0] < 40.


# 验证：出口点可通行与否与 A* 终点规则一致：软代价按阈值、未知格按策略。
def test_gate_uses_the_planner_threshold_and_unknown_policy():
    for value, threshold, unknown, slides in ((100, 254., True, False), (100, 50., True, True),
                                              (255, 254., True, True), (255, 254., False, False)):
        data = np.zeros((100, 100), np.uint8)
        data[cell(40., 0.)] = value
        gate, _ = planning_gate(((0., 0.), (1000., 0.)), grid(data), margin=10.,
                                threshold=threshold, unknown_is_obstacle=unknown)
        assert (abs(gate[1]) > 0.) == slides


# 验证：交点虽然可通行，但在一块被墙围住、从起点到不了的水域里时，改选朝外边上能到达的点。
def test_unreachable_pocket_is_not_chosen_as_gate():
    data = np.zeros((100, 100), np.uint8)
    data[0:cell(0., 15.)[0] + 1, cell(30., 0.)[1]:cell(32., 0.)[1] + 1] = 254   # 竖墙 x 30..32，y -50..15
    data[cell(0., 13.)[0]:cell(0., 15.)[0] + 1, cell(30., 0.)[1]:] = 254         # 横墙 y 13..15，x 30..50
    gate, _ = planning_gate(((0., 0.), (1000., 0.)), grid(data), margin=10.)
    assert gate[0] == pytest.approx(40.) and gate[1] > 15.
    data[cell(0., 13.)[0]:, cell(30., 0.)[1]:cell(32., 0.)[1] + 1] = 254          # 竖墙封到顶：整条朝外边都到不了
    assert planning_gate(((0., 0.), (1000., 0.)), grid(data), margin=10.) is None


def test_polyline_guide_exits_at_its_first_outside_vertex():
    gate, index = planning_gate(((0., 0.), (20., 0.), (20., 1000.)), grid(), margin=10.)
    np.testing.assert_allclose(gate, (20., 40., math.pi/2), atol=1e-9)
    assert index == 2


# 验证：起点不在窗口内、或引导线始终不出窗口时没有出口点。
def test_start_outside_window_or_guide_inside_has_no_gate():
    assert planning_gate(((45., 0.), (1000., 0.)), grid(), margin=10.) is None
    assert planning_gate(((0., 0.), (10., 0.)), grid(), margin=10.) is None
    with pytest.raises(ValueError):
        planning_gate(((0., 0.),), grid(), margin=10.)


# 验证：整条在地图内原样返回；有图外点时截到第一次离开窗口处，截断点艏向沿该段方向。
def test_window_prefix_cuts_only_paths_that_leave_the_map():
    scene = grid()
    inside = np.array([[0., 0., 0.], [45., 0., 0.], [45., 30., 0.]])
    np.testing.assert_array_equal(window_prefix(inside, scene, margin=10.), inside)
    path = np.array([[0., 0., 0.], [10., 0., 0.], [1000., 1000., 0.]])
    prefix = window_prefix(path, scene, margin=10.)
    np.testing.assert_allclose(prefix[:2], path[:2])
    np.testing.assert_allclose(prefix[-1], (40., 30./990.*1000., math.atan2(1000., 990.)), atol=1e-9)
    straight = window_prefix(np.array([[0., 0., 0.], [1000., 0., 0.]]), scene, margin=10.)
    np.testing.assert_allclose(straight, [[0., 0., 0.], [40., 0., 0.]], atol=1e-9)


def test_window_prefix_cuts_at_the_first_exit_and_rejects_outside_starts():
    scene = grid()
    path = np.array([[0., 0., 0.], [45., 0., 0.], [0., 20., 0.], [1000., 20., 0.]])
    np.testing.assert_allclose(window_prefix(path, scene, margin=10.)[-1, :2], (40., 0.), atol=1e-9)
    assert window_prefix(np.array([[45., 0., 0.], [1000., 0., 0.]]), scene, margin=10.) is None
