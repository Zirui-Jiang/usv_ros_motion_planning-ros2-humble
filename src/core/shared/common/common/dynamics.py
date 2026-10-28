# 低速平面三自由度数值预测，供避碰的可达性校核使用；保留当前模型阻尼与刚体速度耦合。
"""Low-speed planar vessel prediction for the avoidance reachability check.

The effective inertia is rigid-body plus configured added mass. Rigid-body
surge/sway coupling is retained; configured drag coefficients already carry
their force sign. This follows the current Gazebo plugin, where added-mass
Coriolis is constructed but not applied. It is a deterministic approximation,
not a wave/current model or a guarantee against moving, unobserved obstacles.
"""
from functools import lru_cache
import math

import numpy as np

from .math_helper import wrap_angle
from .models import VesselState


# 组装有效惯性、线性阻尼和二次阻尼，要求惯性对称正定；相同不可变模型复用缓存。
@lru_cache(maxsize=16)
def _model_matrices(model):
    inertia = np.array([
        [model.mass + model.x_dot_u, model.x_dot_v, model.x_dot_r],
        [model.y_dot_u, model.mass + model.y_dot_v, model.y_dot_r],
        [model.n_dot_u, model.n_dot_v, model.i_z + model.n_dot_r]], dtype=float)
    drag = np.array([[model.x_u, model.x_v, model.x_r],
                     [model.y_u, model.y_v, model.y_r],
                     [model.n_u, model.n_v, model.n_r]], dtype=float)
    quadratic = np.array([model.x_u_u, model.y_v_v, model.n_r_r], dtype=float)
    if (not np.isfinite(inertia).all() or not np.isfinite(drag).all()
            or not np.isfinite(quadratic).all() or model.D <= 0 or model.max_force <= 0
            or not math.isfinite(model.D) or not math.isfinite(model.max_force)
            or not np.allclose(inertia, inertia.T)
            or np.min(np.linalg.eigvalsh(inertia)) <= 0):
        raise ValueError("Prediction requires finite drag and positive symmetric effective inertia")
    return np.linalg.inv(inertia), drag, quadratic


# 与 step_dynamics 相同的一组矩阵（有效惯性的逆、线性阻尼、二次阻尼），供向量化的批量推演使用。
def model_matrices(model):
    """Return ``(inverse inertia, linear drag, quadratic drag)`` used by :func:`step_dynamics`."""
    return _model_matrices(model)


# 船模不能产生横向力时，带侧推的命令无法执行，预测一律拒绝。
def _lateral_rejected(command, model):
    return command.lateral != 0 and not model.max_lateral_force > 0


# 使用最大 50 毫秒的 RK4 子步推进带符号船体系 u/v/r 与世界系 x/y/yaw；船模不能产生横向力时拒绝侧推输入。
def step_dynamics(state, command, model, dt):
    """Advance signed BODY u/v/r and world pose using RK4, at <= 50 ms steps.

    Lateral actuation is accepted only for a vessel that can produce lateral
    force (``max_lateral_force > 0``); the Otter has two longitudinal propellers
    and rejects it. The lateral force is taken to act at the centre of
    rotation. Frame and simulation timestamp are preserved/advanced.
    """
    if (not state.is_finite() or not command.is_valid() or _lateral_rejected(command, model)
            or not math.isfinite(dt) or not 0 < dt <= 8):
        raise ValueError("Invalid planar dynamics input")
    inverse, drag, quadratic = _model_matrices(model)
    # 左右桨和产生纵向力，右减左乘力臂产生正偏航力矩；侧推命令乘横向力基准得横向力，向左舷为正。
    tau = np.array([(command.left + command.right) * model.max_force,
                    command.lateral * model.max_lateral_force,
                    (command.right - command.left) * model.max_force * model.D])
    vector = np.array([state.x, state.y, state.psi, state.u, state.v, state.r], dtype=float)

    # 船体系动力学计算加速度，世界系运动学旋转 u/v 为位置导数；阻尼系数本身携带力的符号。
    def derivative(value):
        _, _, psi, u, v, r = value
        velocity = value[3:]
        forces = tau + drag @ velocity + quadratic * np.abs(velocity) * velocity
        forces += np.array([model.mass * v * r, -model.mass * u * r, 0.])
        acceleration = inverse @ forces
        c, s = math.cos(psi), math.sin(psi)
        return np.array([c * u - s * v, s * u + c * v, r, *acceleration])

    steps = max(1, math.ceil(dt / .05))
    h = dt / steps
    for _ in range(steps):
        k1 = derivative(vector)
        k2 = derivative(vector + .5 * h * k1)
        k3 = derivative(vector + .5 * h * k2)
        k4 = derivative(vector + h * k3)
        vector += h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    if not np.isfinite(vector).all():
        raise ValueError("Planar prediction produced nonfinite state")
    vector[2] = wrap_angle(vector[2])
    return VesselState(*vector, stamp=state.stamp + dt, frame_id=state.frame_id)
