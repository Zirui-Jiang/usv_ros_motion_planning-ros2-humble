# 验证航路预测高速经过节点：不会整步跨过切换圆，在到达圆内擦过也不掉头绕回，到达圆外越过的必经点仍回头去找。
import math

import numpy as np
import pytest

from common.math_helper import wrap_angle
from common.models import USVModel, VesselState
from trajectory_planner.route_trajectory import RouteTrajectoryPlanner


# 航速 9 米/秒、加减速 1 米/秒²（WAM-V 20 节方案的量级），预测时域 10 秒，航点到达圆半径取默认 1.5 米。
def rollout(points, state, speed=9.):
    model = USVModel(velocity_max=10.29, acceleration_min=-1., acceleration_max=1.)
    result = RouteTrajectoryPlanner(model, {'trajectory_time': 10.}).plan(
        [np.asarray(points, dtype=float)], [speed], state)
    return result.trajectory.points


def largest_heading_error(rows, heading):
    return max(abs(wrap_angle(yaw-heading)) for yaw in rows[:, 4])


# 一步走 0.9 米，比 0.6 米宽的切换圆还长：顶点落在步长的任意相位都要直接通过，不能回头绕它。
def test_fast_rollout_cannot_step_over_the_switching_disk():
    bend = math.radians(3.6)
    for distance in np.arange(40., 41., .05):
        end = (distance+300.*math.cos(bend), 300.*math.sin(bend))
        rows = rollout([(0., 0., 0.), (distance, 0., bend), (*end, bend)], VesselState(u=9., stamp=1.))
        assert largest_heading_error(rows, bend) < math.radians(5), distance
        assert rows[-1, 2] > distance+30., distance


# 节点间距比一步还短（如 Hybrid A* 的圆弧采样）时，同一步经过的几个节点按先后一起切过去。
def test_nodes_closer_than_one_step_are_all_passed():
    nodes = [(x, 0., 0.) for x in np.arange(0., 60.01, .5)] + [(300., 0., 0.)]
    rows = rollout(nodes, VesselState(u=9., stamp=1.))
    assert largest_heading_error(rows, 0.) < 1e-9
    assert rows[-1, 2] > 85.


# 艇偏在航线一侧且离节点很近，预测从节点旁 0.3 米外、到达圆内擦过：接着去下一个节点，不掉头。
@pytest.mark.parametrize('lateral, ahead', [(.8, 4.), (1., 6.), (1.4, 4.)])
def test_pass_inside_arrival_disk_continues_to_next_node(lateral, ahead):
    rows = rollout([(0., lateral, 0.), (ahead, 0., 0.), (300., 0., 0.)],
                   VesselState(y=lateral, u=9., stamp=1.))
    assert largest_heading_error(rows, 0.) < math.radians(15)
    assert rows[-1, 2] > 80.


# 从到达圆外越过的节点不算经过：必经点不能被预测跳过，仍要掉头回去找它。
def test_node_passed_outside_arrival_disk_is_still_sought():
    rows = rollout([(0., 3., 0.), (3., 0., 0.), (300., 0., 0.)], VesselState(y=3., u=9., stamp=1.))
    assert largest_heading_error(rows, 0.) > math.radians(150)
    assert rows[-1, 2] < 30.


# 视线追踪点：投影往前 max(预瞄距离, 横距/tan(切入角))，不越过航段终点。
def test_line_carrot_limits_the_intercept_angle_and_stops_at_the_node():
    from trajectory_planner.route_trajectory import line_carrot
    intercept = math.radians(25.)
    np.testing.assert_allclose(line_carrot((0., 0.), (100., 0.), (10., 20.), 5., intercept),
                               (10.+20./math.tan(intercept), 0.))
    np.testing.assert_allclose(line_carrot((0., 0.), (100., 0.), (10., .5), 5., intercept), (15., 0.))
    np.testing.assert_allclose(line_carrot((0., 0.), (100., 0.), (90., 20.), 5., intercept), (100., 0.))


# 回航线：船在航段左侧 30 米、艏向与航段平行。给了航段起点就以不超过 25 度切回航段再沿它走；不给仍直奔航点。
def test_line_start_rejoins_the_leg_instead_of_heading_for_the_node():
    model = USVModel(velocity_max=10.29, acceleration_min=-1., acceleration_max=1.)
    planner = RouteTrajectoryPlanner(model, {'trajectory_time': 30., 'lookahead_distance': 5.,
                                             'route_intercept_angle_deg': 25.})
    state = VesselState(y=30., u=9., stamp=1.)
    legs, speeds = [np.array([[0., 30., 0.], [600., 0., 0.]])], [9.]
    joined = planner.plan(legs, speeds, state, line_start=(0., 0.)).trajectory.points
    direct = planner.plan(legs, speeds, state).trajectory.points
    assert abs(joined[-1, 3]) < 1.
    assert min(joined[:, 4]) > -math.radians(27.)
    assert direct[-1, 3] > 10.
