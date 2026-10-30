# 验证带 ESO 的线性 ADRC：观测器增益与极点，简化船模上的改向、舵效偏弱时的改向、跟转向参考与抗恒定扰动（与交付 ADRC 对比），
# 以及换成差速分配后的改向与抗扰。
import math

import pytest

from usv_ccs_bridge.fake_server import SPEED_TABLE
from usv_ccs_bridge.helm import wrap_degrees
from usv_ccs_bridge.jet_control import JetControlConfig, RescueJetController
from usv_ccs_bridge.ladrc import discrete_model, eso_gains
from usv_ccs_bridge.protocol import KNOT
from usv_ccs_bridge.vessel_model import NomotoVessel, VesselParams


def _char_poly(m):
    trace = m[0][0] + m[1][1] + m[2][2]
    minors = sum(m[i][i] * m[j][j] - m[i][j] * m[j][i] for i, j in ((0, 1), (0, 2), (1, 2)))
    det = (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
           + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))
    return trace, minors, det


# 无阻尼时等于 Miklosovic 等的闭式增益；带阻尼时观测误差阵 (I - L C) Phi 的三个特征值都在 beta。
@pytest.mark.parametrize("damping", [0.0, 0.67, 1.5])
def test_eso_gains_place_the_observer_poles(damping):
    h, wo = 1.0, 0.75
    beta = math.exp(-wo * h)
    gains = eso_gains(wo, h, damping)
    if damping == 0.0:
        assert gains == pytest.approx((1 - beta ** 3, 1.5 * (1 - beta) ** 2 * (1 + beta), (1 - beta) ** 3))
    phi, _ = discrete_model(damping, h)
    error = [[sum(((1.0 if i == k else 0.0) - (gains[i] if k == 0 else 0.0)) * phi[k][j] for k in range(3))
              for j in range(3)] for i in range(3)]
    assert _char_poly(error) == pytest.approx((3 * beta, 3 * beta ** 2, beta ** 3), abs=1e-9)


# 下面的指标是在喷口偏转分配（nozzle）下调出来的，除最后一项外都按 nozzle 跑；差速分配另见最后一项。
def _hold(controller_name, bias=0.0, desired=90.0, knots=16.0, seconds=150, step=0.0, steering=1.0,
          allocation="nozzle"):
    params = VesselParams(rudder_bias=bias, rudder_gain_per_speed=VesselParams().rudder_gain_per_speed * steering)
    vessel = NomotoVessel(0.0, 0.0, 90.0, knots * KNOT, SPEED_TABLE, params)
    controller = RescueJetController(SPEED_TABLE, JetControlConfig(heading_controller=controller_name,
                                                                   allocation=allocation))
    power, errors = int(round(vessel.jet)), []
    orders = (power, 0.0, power, 0.0)
    for _ in range(seconds):
        vessel.step_osjet(1.0, *orders)
        orders = controller.update(desired + step, round(vessel.heading, 1), knots * KNOT,
                                   round(vessel.speed / KNOT, 1) * KNOT, 1.0)
        errors.append(wrap_degrees(desired + step - vessel.heading))
    return errors, controller


# 名义船模上改向 60 度：超调不到 2 度、60 秒后在 2 度以内。
def test_ladrc_heading_change():
    errors, controller = _hold("ladrc", step=60.0)
    assert -min(errors) < 2.0
    assert all(abs(e) < 2.0 for e in errors[60:])
    assert "disturbance" in controller.last


# 舵效只有船模一半时 16 节、35 节改向 90 度：超调仍不到 5 度（抵消船体阻尼的写法在这里超调 8–22 度）。
@pytest.mark.parametrize("knots", [16.0, 35.0])
def test_ladrc_weak_steering(knots):
    errors, _ = _hold("ladrc", step=90.0, knots=knots, steering=0.5)
    assert -min(errors) < 5.0
    assert all(abs(e) < 2.0 for e in errors[90:])


# 期望艏向以 2 度/秒匀速转 60 度（航线拐弯时纯追踪给出的就是这种参考）：滞后不到 11 度、转完 30 秒后在 1 度以内
# （控制器带宽 0.1 时滞后约 22 度，端到端转角会偏出航线 80 米）。
def test_ladrc_follows_a_turning_reference():
    vessel = NomotoVessel(0.0, 0.0, 90.0, 16.0 * KNOT, SPEED_TABLE, VesselParams())
    controller = RescueJetController(SPEED_TABLE, JetControlConfig(heading_controller="ladrc", allocation="nozzle"))
    power, errors = int(round(vessel.jet)), []
    orders = (power, 0.0, power, 0.0)
    for t in range(90):
        vessel.step_osjet(1.0, *orders)
        desired = 90.0 + min(2.0 * t, 60.0)
        orders = controller.update(desired, round(vessel.heading, 1), 16.0 * KNOT,
                                   round(vessel.speed / KNOT, 1) * KNOT, 1.0)
        errors.append(wrap_degrees(desired - vessel.heading))
    assert max(abs(e) for e in errors[:30]) < 11.0
    assert all(abs(e) < 1.0 for e in errors[60:])


# 恒定转艏扰动（等效 3 度舵角，模拟偏流偏风）：ESO 把它估出来抵消，60 秒后误差小于 0.3 度，比交付 ADRC 的积分快得多。
def test_ladrc_rejects_a_steady_disturbance():
    ladrc, _ = _hold("ladrc", bias=3.0, seconds=120)
    delivered, _ = _hold("delivered", bias=3.0, seconds=120)
    assert max(abs(e) for e in ladrc[60:]) < 0.3
    assert max(abs(e) for e in ladrc[60:]) < max(abs(e) for e in delivered[60:])


# 差速分配（交付分配器）下：改向 60 度超调不到 4 度、60 秒后在 0.5 度以内；恒定扰动仍被 ESO 抵消，比交付 ADRC 好。
# 比 nozzle 差一些：平台不收负油门，内侧一台最多停车，急转时力矩只有一半、外侧加车还会让船加速。
def test_ladrc_with_the_differential_allocation():
    errors, _ = _hold("ladrc", step=60.0, allocation="differential")
    assert -min(errors) < 4.0
    assert all(abs(e) < 0.5 for e in errors[60:])
    ladrc, _ = _hold("ladrc", bias=3.0, seconds=120, allocation="differential")
    delivered, _ = _hold("delivered", bias=3.0, seconds=120, allocation="differential")
    assert max(abs(e) for e in ladrc[60:]) < 0.3
    assert max(abs(e) for e in ladrc[60:]) < max(abs(e) for e in delivered[60:])
