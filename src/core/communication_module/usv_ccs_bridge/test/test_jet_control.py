# 验证救援艇控制器：推力标定与速度表一致、转艏力矩到舵令的方向与限幅、交付 PI/ADRC 原样使用、简化船模上的闭环。
import pytest

from usv_ccs_bridge.ccs_controller.adrc_controller import ADRCController
from usv_ccs_bridge.ccs_controller.pi_controller import PIController
from usv_ccs_bridge.fake_server import SPEED_TABLE
from usv_ccs_bridge.helm import wrap_degrees
from usv_ccs_bridge.jet_control import JetControlConfig, RescueJetController, WaterjetAllocator
from usv_ccs_bridge.protocol import KNOT
from usv_ccs_bridge.vessel_model import NomotoVessel, VesselParams


# 稳态推力按速度表标定：维持某航速所需的推力换回车钟，正好是速度表上该航速的车钟。
def test_thrust_calibration_follows_the_speed_table():
    allocator = WaterjetAllocator(SPEED_TABLE)
    assert allocator.thrust_for_percent(100.0) == pytest.approx(JetControlConfig().total_thrust_max)
    for percent, knots in ((43, 10.4), (57, 16.1), (83, 29.5)):
        assert allocator.percent_for_thrust(allocator.steady_thrust(knots * KNOT)) == pytest.approx(percent)
    assert allocator.percent_for_thrust(-100.0) == 0.0
    with pytest.raises(ValueError):
        WaterjetAllocator([(-50, -5.0)])


# 逆时针（向左）的转艏力矩要左舵（负），顺时针要右舵（正）；超出喷口能力时限在 35 度；车钟只前进。
def test_moment_to_rudder_sign_and_limits():
    allocator = WaterjetAllocator(SPEED_TABLE)
    speed = 16.0 * KNOT
    thrust = allocator.steady_thrust(speed)
    rudder, telegraph, used = allocator.allocate(thrust, 2000.0, speed)
    assert rudder < 0 and telegraph == 57 and used == pytest.approx(allocator.thrust_for_percent(57))
    assert allocator.allocate(thrust, -2000.0, speed)[0] > 0
    assert allocator.allocate(thrust, 0.0, speed)[0] == 0
    assert allocator.allocate(thrust, -1.0e6, speed)[0] == 35
    assert allocator.allocate(-5000.0, 0.0, speed)[1] == 0
    assert allocator.max_moment(thrust) == pytest.approx(5.5 * thrust * 0.5736, rel=1e-3)
    # 加车时（车钟高于稳态）喷水推进舵效更大，同一力矩用更小舵角；speed 取法只看航速。
    assert abs(allocator.allocate(4 * thrust, 2000.0, speed)[0]) < abs(allocator.allocate(thrust, 2000.0, speed)[0])
    by_speed = WaterjetAllocator(SPEED_TABLE, JetControlConfig(steering_basis="speed"))
    assert by_speed.allocate(4 * thrust, 2000.0, speed)[0] == by_speed.allocate(thrust, 2000.0, speed)[0]
    with pytest.raises(ValueError):
        JetControlConfig(steering_basis="rudder")


# 交付的 PI 和 ADRC 原样使用；起步时航速和艏向都对上，车钟就是速度表值、舵令为零（无扰切入）。
def test_uses_the_delivered_controllers_and_starts_bumpless():
    controller = RescueJetController(SPEED_TABLE)
    assert type(controller.pi) is PIController and type(controller.adrc) is ADRCController
    rudder, telegraph = controller.update(90.0, 90.0, 16.1 * KNOT, 16.1 * KNOT, 1.0)
    assert (rudder, telegraph) == (0, 57)
    # 期望艏向在右舷：右舵。
    assert controller.update(120.0, 90.0, 16.1 * KNOT, 16.1 * KNOT, 1.0)[0] > 0
    # 要停船：车钟归零。
    assert controller.update(90.0, 90.0, 0.0, 5.0, 1.0)[1] == 0


def _turn(steering, knots, step=60.0, seconds=150):
    vessel = NomotoVessel(0.0, 0.0, 90.0, knots * KNOT, SPEED_TABLE, VesselParams(steering=steering))
    controller = RescueJetController(SPEED_TABLE)
    desired, rudder, telegraph, errors = 90.0 + step, 0, int(round(vessel.jet)), []
    for _ in range(seconds):
        vessel.step(1.0, rudder, telegraph)
        rudder, telegraph = controller.update(desired, vessel.heading, knots * KNOT, vessel.speed, 1.0)
        errors.append(wrap_degrees(desired - vessel.heading))
    return errors, vessel


# 闭环（1 Hz、舵令下一秒生效）：喷水和普通舵两种船模、10/16/30 节下改向 60 度，超调不到 3 度，60 秒内进 2 度。
@pytest.mark.parametrize("steering", ["jet", "rudder"])
@pytest.mark.parametrize("knots", [10.0, 16.0, 30.0])
def test_closed_loop_heading_change(steering, knots):
    errors, vessel = _turn(steering, knots)
    assert -min(errors) < 3.0
    assert all(abs(e) < 2.0 for e in errors[60:])
    assert abs(vessel.speed / KNOT - knots) < 0.5


# 航速 16 -> 3.5 -> 16 节（转角前减速再加速的情形）：低速段不打摆、回到 16 节时超调小于 1.5 节。
def test_speed_down_and_up():
    vessel = NomotoVessel(0.0, 0.0, 90.0, 16.0 * KNOT, SPEED_TABLE)
    controller = RescueJetController(SPEED_TABLE)
    rudder, telegraph, log = 0, int(round(vessel.jet)), []
    for second in range(1, 241):
        target = 3.5 if 30 <= second < 120 else 16.0
        vessel.step(1.0, rudder, telegraph)
        rudder, telegraph = controller.update(90.0, vessel.heading, target * KNOT, vessel.speed, 1.0)
        log.append((second, target, vessel.speed / KNOT))
    low = [v for s, t, v in log if 90 <= s < 120]
    high = [v for s, t, v in log if s >= 120]
    assert max(abs(v - 3.5) for v in low) < 0.3
    assert max(high) < 17.5 and abs(high[-1] - 16.0) < 0.3
