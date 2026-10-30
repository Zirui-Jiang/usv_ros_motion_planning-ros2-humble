# 验证救援艇控制器：推力标定与速度表一致、两种推力分配（交付差速、喷口偏转）的方向与限幅、交付 PI/ADRC/分配器原样使用、
# 替身船模对推力差的响应、简化船模上的闭环。
import pytest

from usv_ccs_bridge.ccs_controller.adrc_controller import ADRCController
from usv_ccs_bridge.ccs_controller.pi_controller import PIController
from usv_ccs_bridge.ccs_controller.thrust_allocator import ThrustAllocator
from usv_ccs_bridge.fake_server import SPEED_TABLE
from usv_ccs_bridge.helm import wrap_degrees
from usv_ccs_bridge.jet_control import DifferentialAllocator, JetControlConfig, RescueJetController, WaterjetAllocator
from usv_ccs_bridge.protocol import KNOT
from usv_ccs_bridge.vessel_model import NomotoVessel, VesselParams

NOZZLE = JetControlConfig(allocation="nozzle")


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
    # $OSJET 顺序：两台同油门、同舵令，舵令换成平台左正右负的方位角。
    assert allocator.allocate_jets(thrust, 2000.0, speed)[0] == (57, -rudder, 57, -rudder)
    with pytest.raises(ValueError):
        JetControlConfig(steering_basis="rudder")
    with pytest.raises(ValueError):
        JetControlConfig(allocation="vector")


# 差速分配就是交付的 ThrustAllocator 模式 0：推力系数重标定到满油门 = 总推力上限的一半，前馈落在速度表上，
# 逆时针力矩加大右侧油门，方位角恒 0，超出能力时两台各自限幅（内侧停车、不倒车：平台不收负油门），再受车钟上限约束。
def test_differential_allocation_is_the_delivered_mode_0():
    allocator = DifferentialAllocator(SPEED_TABLE)
    total = JetControlConfig().total_thrust_max
    assert type(allocator.delivered) is ThrustAllocator
    assert allocator.delivered.compute(total, 0.0, mode=0) == pytest.approx((0.0, 100.0, 0.0, 100.0))
    assert allocator.thrust_for_percent(100.0) == pytest.approx(total)
    assert allocator.max_moment(0.0) == pytest.approx(0.5 * 1.6 * 0.5 * total)
    for percent, knots in ((43, 10.4), (57, 16.1), (83, 29.5)):
        speed = knots * KNOT
        assert allocator.allocate_jets(allocator.steady_thrust(speed), 0.0, speed)[0] == (percent, 0.0, percent, 0.0)
    speed = 16.1 * KNOT
    thrust = allocator.steady_thrust(speed)
    left, left_azimuth, right, right_azimuth = allocator.allocate_jets(thrust, 2000.0, speed)[0]
    assert right > 57 > left and left_azimuth == right_azimuth == 0.0
    # 与直接调用交付分配器的结果一致（只差取整）。
    reference = ThrustAllocator({"thrust_coefficient": allocator.delivered.config["thrust_coefficient"]})
    expected = reference.compute(thrust, 2000.0, mode=0)
    assert (left, right) == (round(expected[1]), round(expected[3]))
    left, _, right, _ = allocator.allocate_jets(thrust, -2000.0, speed)[0]
    assert left > 57 > right
    assert allocator.allocate_jets(0.0, -1.0e6, speed)[0] == (100, 0.0, 0, 0.0)
    assert allocator.allocate_jets(0.0, 2000.0, speed)[0][0] == 0
    limited = DifferentialAllocator(SPEED_TABLE, JetControlConfig(telegraph_limit=80))
    assert limited.allocate_jets(0.0, 1.0e6, speed)[0] == (0, 0.0, 80, 0.0)


# 交付的 PI、ADRC 和分配器原样使用；起步时航速和艏向都对上，两台油门就是速度表值、方位角为零（无扰切入）。
def test_uses_the_delivered_controllers_and_starts_bumpless():
    controller = RescueJetController(SPEED_TABLE)
    assert type(controller.pi) is PIController and type(controller.adrc) is ADRCController
    assert type(controller.allocator) is DifferentialAllocator
    assert controller.update(90.0, 90.0, 16.1 * KNOT, 16.1 * KNOT, 1.0) == (57, 0.0, 57, 0.0)
    # 期望艏向在右舷：左侧油门大于右侧，方位角仍为 0。
    left, left_azimuth, right, right_azimuth = controller.update(120.0, 90.0, 16.1 * KNOT, 16.1 * KNOT, 1.0)
    assert left > right and left_azimuth == right_azimuth == 0.0
    # 要停船：两台都停（不倒车，单台前进保持艏向会推船前进，所以不保持艏向）。
    assert controller.update(120.0, 90.0, 0.0, 5.0, 1.0) == (0, 0.0, 0, 0.0)
    # 喷口偏转分配：两台同令，右舷期望艏向要右舵（平台方位角左正右负，为负），停船时车钟归零。
    nozzle = RescueJetController(SPEED_TABLE, NOZZLE)
    assert nozzle.update(90.0, 90.0, 16.1 * KNOT, 16.1 * KNOT, 1.0) == (57, 0, 57, 0)
    left, left_azimuth, right, right_azimuth = nozzle.update(120.0, 90.0, 16.1 * KNOT, 16.1 * KNOT, 1.0)
    assert left == right and left_azimuth == right_azimuth < 0
    assert nozzle.update(90.0, 90.0, 0.0, 5.0, 1.0)[::2] == (0, 0)


# 替身船模：方位角为 0 时左侧油门大于右侧向右转、反之向左转，两台相同不转；step 与两台同令的 step_jets 一致。
def test_stand_in_vessel_turns_on_a_power_difference():
    def heading_after(left, right):
        vessel = NomotoVessel(0.0, 0.0, 90.0, 16.1 * KNOT, SPEED_TABLE)
        for _ in range(10):
            vessel.step_jets(1.0, left, 0.0, right, 0.0)
        return vessel.heading

    assert heading_after(67, 45) > 95.0
    assert heading_after(45, 67) < 85.0
    assert heading_after(57, 57) == pytest.approx(90.0)
    # 低速时推力差仍能原地转艏。
    vessel = NomotoVessel(0.0, 0.0, 90.0, 0.0, SPEED_TABLE)
    for _ in range(10):
        vessel.step_jets(1.0, 20, 0.0, -20, 0.0)
    assert vessel.heading > 91.0
    one, two = (NomotoVessel(0.0, 0.0, 90.0, 10.0 * KNOT, SPEED_TABLE) for _ in range(2))
    for _ in range(20):
        one.step(1.0, 10.0, 70)
        two.step_jets(1.0, 70, 10.0, 70, 10.0)
    assert (one.x, one.y, one.heading, one.speed) == pytest.approx((two.x, two.y, two.heading, two.speed))


def _turn(allocation, steering, knots, step=60.0, seconds=150):
    vessel = NomotoVessel(0.0, 0.0, 90.0, knots * KNOT, SPEED_TABLE, VesselParams(steering=steering))
    controller = RescueJetController(SPEED_TABLE, JetControlConfig(allocation=allocation))
    desired, power, errors = 90.0 + step, int(round(vessel.jet)), []
    orders = (power, 0.0, power, 0.0)
    for _ in range(seconds):
        vessel.step_osjet(1.0, *orders)
        orders = controller.update(desired, vessel.heading, knots * KNOT, vessel.speed, 1.0)
        errors.append(wrap_degrees(desired - vessel.heading))
    return errors, vessel


# 闭环（1 Hz、指令下一秒生效）：喷水和普通舵两种船模、10/16/30 节下改向 60 度。喷口偏转：超调不到 3 度，60 秒内进 2 度。
# 差速：超调不到 4.5 度，120 秒内进 2 度——平台不收负油门，内侧一台最多停车，转艏力矩只有一进一退时的一半，
# 改向中外侧加车会让船加速，低航速时最明显（10 节时超调约 3.9 度、约 110 秒进 2 度），收敛也慢些。
@pytest.mark.parametrize("allocation,overshoot,settle", [("nozzle", 3.0, 60), ("differential", 4.5, 120)])
@pytest.mark.parametrize("steering", ["jet", "rudder"])
@pytest.mark.parametrize("knots", [10.0, 16.0, 30.0])
def test_closed_loop_heading_change(allocation, overshoot, settle, steering, knots):
    errors, vessel = _turn(allocation, steering, knots)
    assert -min(errors) < overshoot
    assert all(abs(e) < 2.0 for e in errors[settle:])
    assert abs(vessel.speed / KNOT - knots) < 0.5


# 航速 16 -> 3.5 -> 16 节（转角前减速再加速的情形）：低速段不打摆、回到 16 节时超调小于 1.5 节，艏向不受影响。
@pytest.mark.parametrize("allocation", ["nozzle", "differential"])
def test_speed_down_and_up(allocation):
    vessel = NomotoVessel(0.0, 0.0, 90.0, 16.0 * KNOT, SPEED_TABLE)
    controller = RescueJetController(SPEED_TABLE, JetControlConfig(allocation=allocation))
    power = int(round(vessel.jet))
    orders, log = (power, 0.0, power, 0.0), []
    for second in range(1, 241):
        target = 3.5 if 30 <= second < 120 else 16.0
        vessel.step_osjet(1.0, *orders)
        orders = controller.update(90.0, vessel.heading, target * KNOT, vessel.speed, 1.0)
        log.append((second, target, vessel.speed / KNOT, vessel.heading))
    low = [v for s, t, v, _ in log if 90 <= s < 120]
    high = [v for s, t, v, _ in log if s >= 120]
    assert max(abs(v - 3.5) for v in low) < 0.3
    assert max(high) < 17.5 and abs(high[-1] - 16.0) < 0.3
    assert max(abs(h - 90.0) for *_, h in log) < 0.5
