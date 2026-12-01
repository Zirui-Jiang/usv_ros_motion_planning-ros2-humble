# 第二层可达性校核用的水平面三自由度运动：与仿真和航控预测同一组船模矩阵（惯性、阻尼、刚体耦合），由一个按船模求力的
# 跟踪律给出纵向力和转艏力矩，再按左右推进器统一缩放到推力上限。推演时与运动学模型共用同一套导引（报告 4.5 双层校核）。
"""Planar three-DOF motion for the second-layer reachability check.

The plant is the project's own planar model (``common.dynamics``: effective
inertia with added mass, signed linear and quadratic damping, rigid-body
surge/sway coupling). A computed-torque tracking law turns the guidance's
yaw-rate and speed commands into a surge force and a yaw moment, which are
scaled uniformly so that neither of the two longitudinal thrusters exceeds
``thrust_limit`` of its maximum force (side thrust is not used, which is
conservative for Azimuth and Omni hulls). Sway is unactuated. A manoeuvre
that the kinematic model can fly but the thrust-limited hull cannot shows up
as a different path, which is then checked against the targets again.
"""
from dataclasses import dataclass
import math

import numpy as np

from common.dynamics import model_matrices

# 跟踪律的带宽，1/秒：纵向速度和转艏角速度误差按这两个增益求所需加速度。
_SPEED_GAIN = 1.0
_YAW_RATE_GAIN = 2.0
# 积分子步上限，秒（Otter 转艏时间常数约 0.5 秒，闭环增益 2/秒，Heun 法在 0.5 秒子步下稳定）。
_SUBSTEP = 0.5


# 三自由度模型：有效惯性及其逆、线性阻尼、二次阻尼、刚体质量、单台推进器最大力（牛）、推进器横向力臂（米）与命令上限。
@dataclass(frozen=True)
class PlanarModel:
    inertia: np.ndarray
    inverse: np.ndarray
    drag: np.ndarray
    quadratic: np.ndarray
    mass: float
    max_force: float
    arm: float
    thrust_limit: float = 1.0

    # 由 common.models.USVModel 构造（矩阵与 step_dynamics 相同）。
    @classmethod
    def from_model(cls, model, thrust_limit=1.0):
        inverse, drag, quadratic = model_matrices(model)
        return cls(np.linalg.inv(inverse), inverse, drag, quadratic, float(model.mass), float(model.max_force),
                   float(model.D), float(thrust_limit))


# 一批候选的三自由度运动状态与积分；step 的接口与运动学推演相同：输入期望转艏角速度和期望航速，返回新的 x、y、艏向、纵向速度。
# 推演对每个候选每步要算几十次，所以按分量写成标量系数乘数组，不用小矩阵乘法。
class PlanarMotion:
    def __init__(self, model, count, velocity, acceleration, deceleration):
        u, v, r = (float(value) for value in velocity)
        self.u, self.v, self.r = np.full(count, u), np.full(count, v), np.full(count, r)
        self.acceleration, self.deceleration = acceleration, deceleration
        self.inverse = model.inverse.tolist()
        self.drag = model.drag.tolist()
        self.quadratic = model.quadratic.tolist()
        self.mass, self.arm, self.force = model.mass, model.arm, model.max_force
        self.surge_inertia, self.yaw_inertia = float(model.inertia[0, 0]), float(model.inertia[2, 2])
        self.limit = model.thrust_limit

    # 阻尼与刚体耦合力：阻尼系数本身带符号，与 step_dynamics 一致。
    def _passive(self, u, v, r):
        d, q, m = self.drag, self.quadratic, self.mass
        fu = d[0][0] * u + d[0][1] * v + d[0][2] * r + q[0] * np.abs(u) * u + m * v * r
        fv = d[1][0] * u + d[1][1] * v + d[1][2] * r + q[1] * np.abs(v) * v - m * u * r
        fr = d[2][0] * u + d[2][1] * v + d[2][2] * r + q[2] * np.abs(r) * r
        return fu, fv, fr

    # 加速度：有效惯性的逆乘合力。
    def _acceleration(self, xu, xv, xr):
        i = self.inverse
        return (i[0][0] * xu + i[0][1] * xv + i[0][2] * xr, i[1][0] * xu + i[1][1] * xv + i[1][2] * xr,
                i[2][0] * xu + i[2][1] * xv + i[2][2] * xr)

    # 推进 dt 秒（Heun 法，子步不超过 _SUBSTEP 秒，子步内推力保持）。
    # 跟踪律：所需加速度 → 纵向力、转艏力矩（略去惯性的交叉项），再按两台推进器统一缩放到命令上限。
    def step(self, x, y, psi, rate, speed, dt):
        steps = max(1, math.ceil(dt / _SUBSTEP - 1e-9))
        h = dt / steps
        u, v, r = self.u, self.v, self.r
        half = 1.0 / (2.0 * self.force)
        for _ in range(steps):
            fu, fv, fr = self._passive(u, v, r)
            a_u = np.minimum(np.maximum(_SPEED_GAIN * (speed - u), -self.deceleration), self.acceleration)
            surge = self.surge_inertia * a_u - fu
            yaw = self.yaw_inertia * _YAW_RATE_GAIN * (rate - r) - fr
            left = (surge - yaw / self.arm) * half
            right = (surge + yaw / self.arm) * half
            scale = np.maximum(1.0, np.maximum(np.abs(left), np.abs(right)) / self.limit)
            tu = (left + right) * self.force / scale
            tr = (right - left) * self.force * self.arm / scale
            du1, dv1, dr1 = self._acceleration(tu + fu, fv, tr + fr)
            c1, s1 = np.cos(psi), np.sin(psi)
            u2, v2, r2, psi2 = u + h * du1, v + h * dv1, r + h * dr1, psi + h * r
            fu2, fv2, fr2 = self._passive(u2, v2, r2)
            du2, dv2, dr2 = self._acceleration(tu + fu2, fv2, tr + fr2)
            c2, s2 = np.cos(psi2), np.sin(psi2)
            x = x + 0.5 * h * ((c1 * u - s1 * v) + (c2 * u2 - s2 * v2))
            y = y + 0.5 * h * ((s1 * u + c1 * v) + (s2 * u2 + c2 * v2))
            psi = psi + 0.5 * h * (r + r2)
            u, v, r = u + 0.5 * h * (du1 + du2), v + 0.5 * h * (dv1 + dv2), r + 0.5 * h * (dr1 + dr2)
        self.u, self.v, self.r = u, v, r
        psi = (psi + math.pi) % (2.0 * math.pi) - math.pi
        return x, y, psi, u.copy()
