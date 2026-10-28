# 验证带符号三自由度动力学：船体系速度旋转、自由衰减解析解和横向力。
"""Signed 3-DOF prediction tests."""
import math

import numpy as np
import pytest

from common.models import ControlCommand, USVModel, VesselState


def dynamics():
    import importlib.util
    assert importlib.util.find_spec("common.dynamics") is not None
    from common import dynamics as module
    return module


# 船体系倒驶速度正确旋转到世界系，差动推力产生正确转向。
def test_dynamics_rotates_body_velocity_and_preserves_reverse_motion():
    module = dynamics()
    state = module.step_dynamics(VesselState(psi=math.pi / 2, u=-.3), ControlCommand(), USVModel(), .1)
    assert state.y < 0 and abs(state.x) < 1e-8
    assert -.3 < state.u < 0
    assert state.stamp == pytest.approx(.1)
    spin = module.step_dynamics(VesselState(), ControlCommand(-.2, .2), USVModel(), .1)
    assert spin.r > 0 and spin.psi > 0


# 零推力自由衰减匹配解析解，不能当作瞬时停车。
def test_prediction_matches_analytic_free_decay_not_instantaneous_stop():
    module = dynamics()
    model = USVModel()
    state = module.step_dynamics(VesselState(u=.3), ControlCommand(), model, 1.)
    decay_rate = 20. / (model.mass + model.x_dot_u)
    assert state.u == pytest.approx(.3 * math.exp(-decay_rate), abs=1e-9)
    assert state.x == pytest.approx(.3 / decay_rate * (1 - math.exp(-decay_rate)), abs=1e-9)
    assert state.x > .2


# 能产生横向力的船模（两台全回转桨的 WAM-V）：侧推命令乘横向力基准进入横向动力学，阶跃响应匹配一阶解析解。
LATERAL_VESSEL = USVModel(name="wamv", type="Azimuth", max_force=250., max_lateral_force=200., mass=250.,
                          i_z=500., D=1.027, thruster_x=-2.374, x_dot_u=0., y_dot_v=0., n_dot_r=0.,
                          x_u=-100., y_v=-100., n_r=-800.)


def test_lateral_thrust_drives_sway_of_a_lateral_capable_vessel():
    module = dynamics()
    # 0.25 × 200 N = 50 N 向左舷；阻尼 100 N·s/m、质量 250 kg。
    state = module.step_dynamics(VesselState(), ControlCommand(lateral=.25), LATERAL_VESSEL, 1.)
    assert state.v == pytest.approx(.5 * (1 - math.exp(-.4)), abs=1e-6)
    assert state.y > 0 and abs(state.x) < 1e-9 and abs(state.psi) < 1e-9 and abs(state.u) < 1e-9
    # 艏向朝北时左舷是 -x 方向。
    north = module.step_dynamics(VesselState(psi=math.pi / 2), ControlCommand(lateral=.25), LATERAL_VESSEL, 1.)
    assert north.x == pytest.approx(-state.y, abs=1e-9) and abs(north.y) < 1e-9


# 没有横向力的船模（Otter）仍然拒绝侧推输入。
def test_vessel_without_lateral_force_still_rejects_lateral_commands():
    module = dynamics()
    with pytest.raises(ValueError):
        module.step_dynamics(VesselState(), ControlCommand(lateral=.1), USVModel(), .1)
