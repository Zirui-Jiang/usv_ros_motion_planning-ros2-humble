# 艏向扩张状态观测器（ESO）：按船模的转动惯量和转艏阻尼预测，用艏向量测校正，估出艏向、转艏角速度和"总扰动"；
# ADRC 适配层把扰动估计折成力矩抵消掉。与 ROS 无关。
"""Model-assisted current discrete ESO for the heading channel.

Model: yaw acceleration = (N_r * r + N_rr * |r| * r + tau) / I + f, with the
effective yaw inertia I = i_z + n_dot_r and the damping coefficients of the
vessel model (they already carry their sign). The observer estimates heading
z1, yaw rate z2 and the total disturbance z3 = f: wind, current, thruster
asymmetry and every mismatch between the model and the hull. With an exact
model and no disturbance f stays near zero, so cancelling it leaves the tuned
heading loop unchanged and only adds disturbance rejection.

The ESO is the current discrete form (Miklosovic, Radke and Gao, 2006): predict
with the exact zero-order-hold solution of the linear damping, the quadratic
damping evaluated at the estimated rate and held over the step, then correct
with the newest heading; all three observer poles sit at z = exp(-wo * h), the
gains coming from Ackermann's formula. It predicts with the yaw moment the
thrusters were actually commanded after allocation. While that moment is
short of the requested one (saturation), the part of f that would grow against
the moment is frozen: a boat that cannot follow a saturated command is short of
thrust, not disturbed.

The measured yaw rate is not used, as in the heading core. Angles in radians,
counter-clockwise positive; moments in N m.
"""
import math


def _wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def _matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def _inverse(m):
    (a, b, c), (d, e, f), (g, h, i) = m
    det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)
    if abs(det) < 1e-15:
        raise ValueError("observability matrix is singular")
    return [[(e * i - f * h) / det, (c * h - b * i) / det, (b * f - c * e) / det],
            [(f * g - d * i) / det, (a * i - c * g) / det, (c * d - a * f) / det],
            [(d * h - e * g) / det, (b * g - a * h) / det, (a * e - b * d) / det]]


# 线性阻尼率 damping（1/秒）下的零阶保持离散化：返回 (Phi, (g2, g1))，g 乘一拍内不变的角加速度输入即状态增量。
def discrete_model(damping, h):
    if damping * h < 1e-6:
        g1, g2, alpha = h, 0.5 * h * h, 1.0
    else:
        alpha = math.exp(-damping * h)
        g1 = (1.0 - alpha) / damping
        g2 = (h - g1) / damping
    return [[1.0, g1, g2], [0.0, alpha, g1], [0.0, 0.0, 1.0]], (g2, g1)


# 当前型 ESO 增益：误差阵 (I - L C) Phi 的三个特征值都放在 beta = exp(-wo h)（Ackermann 公式）。
def eso_gains(bandwidth, h, damping=0.0):
    beta = math.exp(-bandwidth * h)
    phi, _ = discrete_model(damping, h)
    rows = [phi[0]]                                  # C Phi, C = [1, 0, 0]
    for _ in range(2):
        rows.append([sum(rows[-1][k] * phi[k][j] for k in range(3)) for j in range(3)])
    shifted = [[phi[i][j] - (beta if i == j else 0.0) for j in range(3)] for i in range(3)]
    p_phi = _matmul(_matmul(shifted, shifted), shifted)
    last_column = [r[2] for r in _inverse(rows)]
    return tuple(sum(p_phi[i][k] * last_column[k] for k in range(3)) for i in range(3))


# 艏向 ESO：update 用新的艏向量测推进一拍；applied 记下这一拍分配后实际下发的转艏力矩；compensation 为抵消扰动的力矩。
class HeadingESO:
    """Heading-channel ESO built from the vessel model; see the module docstring."""

    def __init__(self, model, bandwidth):
        inertia = float(model.i_z + model.n_dot_r)
        if not (math.isfinite(inertia) and inertia > 0):
            raise ValueError("the ESO needs a positive effective yaw inertia")
        if not (math.isfinite(bandwidth) and bandwidth > 0):
            raise ValueError("the ESO bandwidth must be positive")
        if model.n_r > 0 or model.n_r_r > 0:
            raise ValueError("yaw damping coefficients must not be positive")
        self.inertia = inertia
        self.damping = -float(model.n_r) / inertia          # 1/s
        self.quadratic = float(model.n_r_r) / inertia       # 1/rad, multiplies |r| r
        self.bandwidth = float(bandwidth)
        self._gains_cache = {}
        self.reset()

    def reset(self):
        self.z = None
        self.moment = 0.0
        self.saturated = False

    def disturbance(self):
        return 0.0 if self.z is None else self.z[2]

    # 抵消扰动所需的转艏力矩（牛·米）。
    def compensation(self):
        return -self.inertia * self.disturbance()

    def applied(self, moment, saturated=False):
        self.moment, self.saturated = float(moment), bool(saturated)

    def _gains(self, h):
        key = round(h, 4)
        if key not in self._gains_cache:
            if len(self._gains_cache) > 256:
                self._gains_cache.clear()
            self._gains_cache[key] = eso_gains(self.bandwidth, h, self.damping)
        return self._gains_cache[key]

    def update(self, measured_yaw, h):
        if not (math.isfinite(measured_yaw) and math.isfinite(h) and h > 0):
            raise ValueError("ESO inputs must be finite and the step positive")
        if self.z is None:
            self.z = [float(measured_yaw), 0.0, 0.0]
            return self.z
        phi, (g2, g1) = discrete_model(self.damping, h)
        z1, z2, z3 = self.z
        drive = self.moment / self.inertia + self.quadratic * abs(z2) * z2 + z3
        p1 = z1 + phi[0][1] * z2 + g2 * drive
        p2 = phi[1][1] * z2 + g1 * drive
        innovation = _wrap(measured_yaw - p1)
        l1, l2, l3 = self._gains(h)
        correction = l3 * innovation
        if self.saturated and correction * self.moment < 0.0:
            correction = 0.0
        self.z = [p1 + l1 * innovation, p2 + l2 * innovation, z3 + correction]
        if not all(math.isfinite(v) for v in self.z):
            raise ValueError("ESO state became nonfinite")
        return self.z
