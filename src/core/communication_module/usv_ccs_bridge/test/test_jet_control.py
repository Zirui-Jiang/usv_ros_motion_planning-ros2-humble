# 验证救援艇控制器：推力标定与速度表一致、两种推力分配（交付差速、喷口偏转）的方向与限幅、交付 PI/ADRC/分配器原样使用、
# 1024/1104 两版交付控制器的切换、替身船模对推力差的响应、简化船模上的闭环。
import math

import pytest

from usv_ccs_bridge.ccs_controller.adrc_controller import ADRCController
from usv_ccs_bridge.ccs_controller.pi_controller import PIController
from usv_ccs_bridge.ccs_controller.thrust_allocator import ThrustAllocator
from usv_ccs_bridge.ccs_controller_1104.adrc_controller import ADRCController as ADRCController1104
from usv_ccs_bridge.ccs_controller_1104.thrust_allocator import ThrustAllocator as ThrustAllocator1104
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
# 逆时针力矩加大右侧油门，方位角恒 0，超出能力时两台各自限幅（含倒车），再受车钟上限约束。
def test_differential_allocation_is_the_delivered_mode_0():
    allocator = DifferentialAllocator(SPEED_TABLE)
    total = JetControlConfig().total_thrust_max
    assert type(allocator.delivered) is ThrustAllocator
    assert allocator.delivered.compute(total, 0.0, mode=0) == pytest.approx((0.0, 100.0, 0.0, 100.0))
    assert allocator.thrust_for_percent(100.0) == pytest.approx(total)
    assert allocator.max_moment(0.0) == pytest.approx(1.6 * 0.5 * total)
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
    assert allocator.allocate_jets(0.0, -1.0e6, speed)[0] == (100, 0.0, -100, 0.0)
    limited = DifferentialAllocator(SPEED_TABLE, JetControlConfig(telegraph_limit=80))
    assert limited.allocate_jets(0.0, 1.0e6, speed)[0] == (-80, 0.0, 80, 0.0)


# 交付的 PI、ADRC 和分配器原样使用；起步时航速和艏向都对上，两台油门就是速度表值、方位角为零（无扰切入）。
def test_uses_the_delivered_controllers_and_starts_bumpless():
    controller = RescueJetController(SPEED_TABLE)
    assert type(controller.pi) is PIController and type(controller.adrc) is ADRCController
    assert type(controller.allocator) is DifferentialAllocator
    assert controller.update(90.0, 90.0, 16.1 * KNOT, 16.1 * KNOT, 1.0) == (57, 0.0, 57, 0.0)
    # 期望艏向在右舷：左侧油门大于右侧，方位角仍为 0。
    left, left_azimuth, right, right_azimuth = controller.update(120.0, 90.0, 16.1 * KNOT, 16.1 * KNOT, 1.0)
    assert left > right and left_azimuth == right_azimuth == 0.0
    # 要停船：纵向推力归零，两台只剩保持艏向的推力差（一进一退、大小相同）。
    left, _, right, _ = controller.update(90.0, 90.0, 0.0, 5.0, 1.0)
    assert left == -right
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
# 差速：超调不到 3.5 度，100 秒内进 2 度——一台满车前进、一台倒车时替身船模的倒车推力比正车小（按速度表），改向中会加速，
# 低航速时最明显（10 节改向中冲到约 15.6 节），收敛也慢些。
@pytest.mark.parametrize("allocation,overshoot,settle", [("nozzle", 3.0, 60), ("differential", 3.5, 100)])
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


# 交付控制器版本：默认 1024；1104 时 ADRC 和差速分配器换成 ccs_controller_1104 的类，ADRC 参数按它的参数表取
# （没有的 acceleration_gain 丢掉，设成非零报错；1024 版同样不收 k_i_heading_add），未知版本报错。
def test_controller_version_switch():
    assert JetControlConfig().controller_version == "1024"
    old = RescueJetController(SPEED_TABLE)
    assert type(old.adrc) is ADRCController and type(old.allocator.delivered) is ThrustAllocator
    new = RescueJetController(SPEED_TABLE, JetControlConfig(controller_version="1104"))
    assert type(new.adrc) is ADRCController1104 and type(new.allocator.delivered) is ThrustAllocator1104
    assert new.adrc.config["k_p_heading"] == 15000.0 and new.adrc.config["filter_window_length"] == 3
    adrc = {**JetControlConfig().adrc, "acceleration_gain": 1.0}
    with pytest.raises(ValueError):
        RescueJetController(SPEED_TABLE, JetControlConfig(controller_version="1104", adrc=adrc))
    adrc = {**JetControlConfig().adrc, "k_i_heading_add": 1.0}
    with pytest.raises(ValueError):
        RescueJetController(SPEED_TABLE, JetControlConfig(adrc=adrc))
    assert RescueJetController(SPEED_TABLE, JetControlConfig(controller_version="1104", adrc=adrc)) \
        .adrc.config["k_i_heading_add"] == 1.0
    with pytest.raises(ValueError):
        JetControlConfig(controller_version="1105")


# 1104 差速分配：推力系数同样标定到满转速 = 总推力上限的一半，rpm 换成油门百分比；直航两台同令、方位角 0；
# 转艏力矩先由喷口偏转给出（偏角限在舵令上限），偏角到限后补油门差；纵向力为零时只靠油门差。两个喷口同步偏转：
# 交付分配器算出的左右偏角相反，两侧都发左侧偏角（逆时针力矩为正，即平台的左）；油门仍是交付分配器的输出。
def test_1104_differential_allocation():
    allocator = DifferentialAllocator(SPEED_TABLE, JetControlConfig(controller_version="1104"))
    assert allocator.delivered.config["angle_max"] == pytest.approx(math.radians(35.0))
    for percent, knots in ((43, 10.4), (57, 16.1), (83, 29.5)):
        speed = knots * KNOT
        assert allocator.allocate_jets(allocator.steady_thrust(speed), 0.0, speed)[0] == (percent, 0.0, percent, 0.0)
    speed = 16.1 * KNOT
    thrust = allocator.steady_thrust(speed)
    left, left_azimuth, right, right_azimuth = allocator.allocate_jets(thrust, 2000.0, speed)[0]
    assert left == right and left_azimuth == right_azimuth > 0.0
    assert left_azimuth == round(math.degrees(allocator.delivered.left_angle), 1)
    assert allocator.delivered.right_angle == pytest.approx(-allocator.delivered.left_angle)
    reference = ThrustAllocator1104({"thrust_coefficient": allocator.delivered.config["thrust_coefficient"],
                                     "angle_min": -math.radians(35.0), "angle_max": math.radians(35.0)})
    expected = reference.compute(thrust, 2000.0, mode=0)
    assert (left, right) == (round(expected[1] / 23.0), round(expected[3] / 23.0))
    assert allocator.allocate_jets(thrust, -2000.0, speed)[0][1::2] == (-left_azimuth, -left_azimuth)
    left, left_azimuth, right, right_azimuth = allocator.allocate_jets(thrust, 20000.0, speed)[0]
    assert right > left and (left_azimuth, right_azimuth) == (35.0, 35.0)
    assert allocator.allocate_jets(0.0, -1.0e6, speed)[0] == (100, 0.0, -100, 0.0)


# 1104 闭环（喷口同步偏转，艏向增益 × 0.3）：喷水和普通舵两种替身船模、10/16/30 节下改向 60 度，超调不到 2.5 度、
# 40 秒内进 2 度并保持，改向中航速基本不变（喷口转向，不像 1024 差速那样一车满进一车倒车而加速）。增益不降时它的分配器
# 低估喷口偏转的力矩，高速时来回打舵：30 节最后 50 秒方位角换向多次。
@pytest.mark.parametrize("steering", ["jet", "rudder"])
@pytest.mark.parametrize("knots", [10.0, 16.0, 30.0])
def test_1104_closed_loop_heading_change(steering, knots):
    def turn(scale, seconds=150):
        vessel = NomotoVessel(0.0, 0.0, 90.0, knots * KNOT, SPEED_TABLE, VesselParams(steering=steering))
        controller = RescueJetController(SPEED_TABLE, JetControlConfig(controller_version="1104",
                                                                       heading_gain_scale=scale))
        power = int(round(vessel.jet))
        orders, errors, azimuths, speeds = (power, 0.0, power, 0.0), [], [], []
        for _ in range(seconds):
            vessel.step_osjet(1.0, *orders)
            orders = controller.update(150.0, vessel.heading, knots * KNOT, vessel.speed, 1.0)
            errors.append(wrap_degrees(150.0 - vessel.heading))
            azimuths.append(orders[3])
            speeds.append(vessel.speed / KNOT)
        return errors, azimuths, speeds

    errors, azimuths, speeds = turn(0.3)
    assert -min(errors) < 2.5
    assert all(abs(e) < 2.0 for e in errors[40:])
    assert max(abs(v - knots) for v in speeds) < 1.0
    if knots == 30.0:
        _, azimuths, _ = turn(1.0)
        assert sum(1 for a, b in zip(azimuths[-50:], azimuths[-49:]) if a * b < 0) >= 6


# 1104 停船保持艏向：艏向增益的倍数只在航行中乘，要停船时喷口不偏、只靠油门差（分配器算得对），增益不打折。
# 16 节航行 20 秒后航速指令 0、艏向改 30 度：与 1024 版一样 120 秒内回到 2 度以内、船速同样降下来；停船时也打折
# （三个增益预先乘 0.3）则 120 秒时仍偏 5 度以上。
def test_1104_stop_holds_heading_with_unscaled_gains():
    def stop_and_turn(config):
        vessel = NomotoVessel(0.0, 0.0, 90.0, 16.0 * KNOT, SPEED_TABLE, VesselParams())
        controller = RescueJetController(SPEED_TABLE, config)
        power = int(round(vessel.jet))
        orders, errors = (power, 0.0, power, 0.0), []
        for t in range(200):
            vessel.step_osjet(1.0, *orders)
            heading, knots = (90.0, 16.0) if t < 20 else (120.0, 0.0)
            orders = controller.update(heading, vessel.heading, knots * KNOT, vessel.speed, 1.0)
            errors.append(wrap_degrees(heading - vessel.heading))
            if t == 10:
                cruise_gain = controller.adrc.config["k_p_heading"] / controller.schedule(vessel.speed)
        stop_gain = controller.adrc.config["k_p_heading"] / controller.schedule(vessel.speed)
        return errors, vessel.speed, cruise_gain, stop_gain

    errors, speed, cruise_gain, stop_gain = stop_and_turn(JetControlConfig(controller_version="1104",
                                                                           heading_gain_scale=0.3))
    assert (cruise_gain, stop_gain) == (pytest.approx(4500.0), pytest.approx(15000.0))
    reference, reference_speed, _, _ = stop_and_turn(JetControlConfig())
    assert abs(errors[140]) < 2.0 and abs(reference[140]) < 2.0
    assert all(abs(e) < 2.0 for e in errors[160:]) and speed < reference_speed + 0.1 * KNOT
    gains = {key: value * 0.3 if key in ("k_p_heading", "k_d_heading", "k_i_heading") else value
             for key, value in JetControlConfig().adrc.items()}
    always_scaled = stop_and_turn(JetControlConfig(controller_version="1104", adrc=gains))[0]
    assert abs(always_scaled[140]) > 5.0
