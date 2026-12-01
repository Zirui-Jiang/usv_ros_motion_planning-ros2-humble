# 验证舵令、车钟令和纯追踪，并用简化船模在 1 Hz、一拍延迟下闭环检查转向与定速。
import math

import pytest

from usv_ccs_bridge.helm import (HelmConfig, Telegraph, compass_from_yaw, pursue, rudder_order,
                                 wrap_degrees)
from usv_ccs_bridge.protocol import KNOT
from usv_ccs_bridge.fake_server import SPEED_TABLE
from usv_ccs_bridge.vessel_model import NomotoVessel


def test_angles():
    assert wrap_degrees(350.0 - 10.0) == pytest.approx(-20.0)
    assert wrap_degrees(-190.0) == pytest.approx(170.0)
    assert compass_from_yaw(0.0) == pytest.approx(90.0)
    assert compass_from_yaw(math.pi / 2) == pytest.approx(0.0)


# 期望艏向在右舷时出右舵（正值），舵效随航速变大时舵角变小，并限在 ±35。
def test_rudder_sign_scheduling_and_limit():
    config = HelmConfig()
    assert rudder_order(100.0, 90.0, 8.0, config) > 0
    assert rudder_order(80.0, 90.0, 8.0, config) < 0
    assert abs(rudder_order(100.0, 90.0, 16.0, config)) < abs(rudder_order(100.0, 90.0, 8.0, config))
    assert rudder_order(260.0, 90.0, 0.0, config) == 35
    assert rudder_order(280.0, 90.0, 0.0, config) == -35
    assert rudder_order(10.0, 350.0, 8.0, config) > 0


def test_telegraph_feedforward_and_pi():
    telegraph = Telegraph(SPEED_TABLE)
    assert telegraph.feedforward(16.1) == pytest.approx(57.0)
    assert telegraph.feedforward(5.2) == pytest.approx(21.5)
    assert telegraph.feedforward(50.0) == 100.0
    assert telegraph.update(16.1, 16.1, 1.0) == 57
    # 实际航速偏低时加车，积分逐拍累积。
    assert telegraph.update(16.1, 14.1, 1.0) > 57
    assert telegraph.update(0.0, 10.0, 1.0) == 0 and telegraph.integral == 0.0
    assert Telegraph.linear(38.0).feedforward(19.0) == pytest.approx(50.0)
    with pytest.raises(ValueError):
        Telegraph([(-50.0, -5.0)])


def test_pursuit_aims_ahead_along_the_trajectory():
    # 正东方向直线，参考航速 8 m/s；船在线北侧 20 米。
    points = [(i * 1.0, i * 8.0, i * 8.0, 0.0, 0.0, 0.0, 8.0) for i in range(30)]
    guidance = pursue(points, 40.0, 20.0, 40.0)
    assert guidance.target == (80.0, 0.0)
    assert 90.0 < guidance.heading < 180.0 and guidance.speed_mps == 8.0
    assert pursue([], 0.0, 0.0, 10.0) is None
    # 参考在加速：期望航速取追踪点的值，而不是最近点（即船当前）的航速。
    accelerating = [(i * 1.0, i * 5.0, i * 5.0, 0.0, 0.0, 0.0, 5.0 + 0.5 * i) for i in range(30)]
    assert pursue(accelerating, 0.0, 0.0, 40.0).speed_mps == pytest.approx(9.0)


# 同一条轨迹的稀疏、密集采样应给出相同导引，船位跨过原最近点切换边界时不跳一格。
def test_pursuit_is_independent_of_straight_path_sampling():
    def points(step):
        return [(x / 8.0, x, x, 0.0, 0.0, 0.0, 5.0 + x / 100.0) for x in range(0, 201, step)]
    for x in (3.9, 4.1, 39.5, 40.5, 71.2):
        coarse = pursue(points(20), x, 20.0, 47.0)
        fine = pursue(points(1), x, 20.0, 47.0)
        assert coarse.target == pytest.approx((x + 47.0, 0.0))
        assert coarse.heading == pytest.approx(fine.heading)
        assert coarse.speed_mps == pytest.approx(fine.speed_mps)


# 曲线路径的前视点按折线弧长走过拐点；重复点、单点和越过终点仍给出有限输出。
def test_pursuit_interpolates_around_corner_and_handles_repeated_points():
    points = [(0, 0, 0, 0, 0, 0, 8), (1, 10, 10, 0, 0, 0, 8),
              (2, 10, 10, 0, 0, 0, 8), (3, 20, 10, 10, math.pi / 2, 0, 4)]
    guidance = pursue(points, 5.0, -2.0, 10.0)
    assert guidance.target == pytest.approx((10.0, 5.0))
    assert guidance.speed_mps == pytest.approx(6.0)
    assert pursue(points, 10, 10, 30).target == (10, 10)
    assert pursue([points[-1]], 10, 10, 30).heading == pytest.approx(0.0)


# 从 4 节重新加速到 16 节：大误差段不积分，追上后超调不到 1 节（端到端测试里曾因积分攒满冲到 19 节）。
def test_speed_recovery_does_not_overshoot():
    telegraph = Telegraph(SPEED_TABLE)
    vessel = NomotoVessel(0.0, 0.0, 90.0, 4.0 * KNOT, SPEED_TABLE)
    order, speeds = 0, []
    for _ in range(120):
        vessel.step(1.0, 0, order)
        speeds.append(vessel.speed / KNOT)
        order = telegraph.update(16.0, vessel.speed / KNOT, 1.0)
    assert max(speeds) < 17.0
    assert abs(speeds[-1] - 16.0) < 0.3


# 闭环：舵令和车钟令每秒算一次、下一秒才生效（模拟平台一拍延迟），在 16 节和 31 节下改向 60 度并定速。
@pytest.mark.parametrize("speed_knots", [16.0, 31.0])
def test_closed_loop_turn_and_speed_hold(speed_knots):
    config = HelmConfig()
    telegraph = Telegraph(SPEED_TABLE)
    vessel = NomotoVessel(0.0, 0.0, 90.0, speed_knots * KNOT, SPEED_TABLE)
    desired = 150.0
    rudder, order = 0, int(round(telegraph.feedforward(speed_knots)))
    errors, rudders = [], []
    for _ in range(120):
        vessel.step(1.0, rudder, order)
        errors.append(wrap_degrees(desired - vessel.heading))
        rudder = rudder_order(desired, vessel.heading, vessel.speed, config)
        order = telegraph.update(speed_knots, vessel.speed / KNOT, 1.0)
        rudders.append(rudder)
    assert abs(errors[-1]) < 1.0
    # 无明显超调：改向过程中误差反号不超过 3 度。
    assert min(errors) > -3.0
    assert abs(vessel.speed / KNOT - speed_knots) < 0.5
    assert max(abs(r) for r in rudders) <= 35
