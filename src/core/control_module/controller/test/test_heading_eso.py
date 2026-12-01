"""艏向 ESO：观测器极点、默认关闭时与原控制器一致、名义船模下不改变响应、抵消恒定转艏扰动（Otter 与 WAM-V）。"""
import dataclasses
import math

import pytest

from common.dynamics import step_dynamics
from common.models import AlgorithmStatus, USVModel, VesselState
from controller import ADRCController
from controller.heading_eso import HeadingESO, discrete_model, eso_gains
from trajectory_planner import Trajectory

OTTER = USVModel(name="otter", max_force=180.0, mass=29.84, i_z=10.03, D=0.395, x_dot_u=5.0, y_dot_v=5.0,
                 n_dot_r=1.0, x_u=-20.0, y_v=-20.0, n_r=-20.0)
WAMV = USVModel(ns="wamv", name="wamv", type="Azimuth", max_force=2000.0, max_lateral_force=1600.0, mass=251.28,
                i_z=500.5, D=1.027, x_u=-250.0, y_v=-100.0, n_r=-800.0, y_v_v=-100.0, n_r_r=-800.0)
OTTER_GAINS = dict(k_p_speed=8.0, k_i_speed=4.0, force_min=-361.0, force_max=361.0, speed_integral_min=-361.0,
                   speed_integral_max=361.0, k_p_heading=8.0, k_d_heading=4.0, k_i_heading=0.03,
                   moment_min=-10.0, moment_max=10.0, heading_integral_min=-10.0, heading_integral_max=10.0)
WAMV_GAINS = dict(k_p_speed=200.0, k_i_speed=150.0, force_min=-4000.0, force_max=4000.0,
                  speed_integral_min=-4000.0, speed_integral_max=4000.0, k_p_heading=600.0, k_d_heading=200.0,
                  k_i_heading=1.0, moment_min=-500.0, moment_max=500.0, heading_integral_min=-100.0,
                  heading_integral_max=100.0)


def _char_poly(m):
    trace = m[0][0] + m[1][1] + m[2][2]
    minors = sum(m[i][i] * m[j][j] - m[i][j] * m[j][i] for i, j in ((0, 1), (0, 2), (1, 2)))
    det = (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
           + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))
    return trace, minors, det


# 无阻尼时等于 Miklosovic 等的闭式增益；带阻尼时观测误差阵 (I - L C) Phi 的三个特征值都在 beta。
@pytest.mark.parametrize("damping", [0.0, 1.6, 1.8])
def test_eso_gains_place_the_observer_poles(damping):
    h, wo = 0.1, 6.0
    beta = math.exp(-wo * h)
    gains = eso_gains(wo, h, damping)
    if damping == 0.0:
        assert gains == pytest.approx((1 - beta ** 3, 1.5 * (1 - beta) ** 2 * (1 + beta) / h, (1 - beta) ** 3 / h ** 2))
    phi, _ = discrete_model(damping, h)
    error = [[sum(((1.0 if i == k else 0.0) - (gains[i] if k == 0 else 0.0)) * phi[k][j] for k in range(3))
              for j in range(3)] for i in range(3)]
    assert _char_poly(error) == pytest.approx((3 * beta, 3 * beta ** 2, beta ** 3), abs=1e-9)


def test_eso_rejects_invalid_model_and_bandwidth():
    with pytest.raises(ValueError):
        HeadingESO(OTTER, 0.0)
    with pytest.raises(ValueError):
        HeadingESO(dataclasses.replace(OTTER, n_r=5.0), 6.0)
    with pytest.raises(ValueError):
        ADRCController(OTTER, dict(OTTER_GAINS, eso_bandwidth=-1.0))


def _closed_loop(model, gains, eso, step_deg=0.0, moment=0.0, speed=1.0, seconds=40.0):
    controller = ADRCController(model, dict(gains, eso_bandwidth=eso))
    heading = math.radians(step_deg)
    trajectory = Trajectory([[0, 0, 0, 0, heading, 0, speed, 0],
                             [400, 400 * speed, 400 * speed * math.cos(heading), 400 * speed * math.sin(heading),
                              heading, 0, speed, 0]], frame_id="map")
    state, errors, commands = VesselState(u=speed, frame_id="map"), [], []
    for k in range(round(seconds / 0.1)):
        state = dataclasses.replace(state, stamp=k * 0.1)
        command = controller.compute(state, trajectory, 0.1)
        assert command.status == AlgorithmStatus.SUCCESS
        commands.append(command)
        # 恒定转艏扰动折成左右桨差动加到下发命令上（step_dynamics 本身没有风流输入）。
        d = moment / (2 * model.max_force * model.D)
        state = step_dynamics(state, dataclasses.replace(command, left=command.left - d, right=command.right + d),
                              model, 0.1)
        errors.append(math.degrees(math.atan2(math.sin(heading - state.psi), math.cos(heading - state.psi))))
    return errors, commands, controller


# eso_bandwidth 为 0 时不建观测器，命令逐拍与不给该键时相同。
def test_zero_bandwidth_is_the_original_controller():
    _, commands, controller = _closed_loop(OTTER, OTTER_GAINS, 0.0, step_deg=30.0, seconds=10.0)
    assert controller.eso is None
    plain = ADRCController(OTTER, OTTER_GAINS)
    heading = math.radians(30.0)
    trajectory = Trajectory([[0, 0, 0, 0, heading, 0, 1.0, 0], [400, 400, 400 * math.cos(heading),
                             400 * math.sin(heading), heading, 0, 1.0, 0]], frame_id="map")
    state = VesselState(u=1.0, frame_id="map")
    for k, command in enumerate(commands):
        state = dataclasses.replace(state, stamp=k * 0.1)
        assert plain.compute(state, trajectory, 0.1) == command
        state = step_dynamics(state, command, OTTER, 0.1)


# 船模准确、没有扰动时总扰动估计接近零，改向过程与不加 ESO 几乎一样。
@pytest.mark.parametrize("model, gains", [(OTTER, OTTER_GAINS), (WAMV, WAMV_GAINS)])
def test_nominal_heading_change_is_unchanged(model, gains):
    plain, _, _ = _closed_loop(model, gains, 0.0, step_deg=60.0)
    with_eso, _, controller = _closed_loop(model, gains, 6.0, step_deg=60.0)
    assert max(abs(a - b) for a, b in zip(plain, with_eso)) < 0.5
    assert abs(controller.eso.disturbance()) < 1e-3


# 恒定转艏扰动（Otter 2 N·m、WAM-V 100 N·m，各为力矩限幅的五分之一）：原控制器积分太小，稳态偏 9–12 度；
# 加 ESO 后 20 秒内收到 0.1 度以内。
@pytest.mark.parametrize("model, gains, moment", [(OTTER, OTTER_GAINS, 2.0), (WAMV, WAMV_GAINS, 100.0)])
def test_eso_cancels_a_steady_yaw_disturbance(model, gains, moment):
    plain, _, _ = _closed_loop(model, gains, 0.0, moment=moment)
    with_eso, _, controller = _closed_loop(model, gains, 6.0, moment=moment)
    assert abs(plain[-1]) > 5.0
    assert max(abs(e) for e in with_eso[200:]) < 0.1
    effective_inertia = model.i_z + model.n_dot_r
    assert controller.eso.disturbance() * effective_inertia == pytest.approx(moment, rel=0.05)


# 停止跟踪或重置后观测器从首拍重新开始。
def test_reset_clears_the_observer():
    _, _, controller = _closed_loop(WAMV, WAMV_GAINS, 6.0, moment=100.0, seconds=5.0)
    assert controller.eso.disturbance() != 0.0
    controller.on_control_hold()
    assert controller.eso.z is None
