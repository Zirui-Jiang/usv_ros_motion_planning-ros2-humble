# 艏向线性 ADRC：扩张状态观测器（ESO）估计艏向、转艏角速度和"总扰动"并在控制量里抵消，状态反馈按控制器带宽整定。
# 观测器模型里带上随航速变化的转艏阻尼（模型辅助 ADRC），闭环保留船体自身的阻尼、不靠估计值去抵消它；
# 离散实现用"当前型"ESO，适合平台每秒一包的数据。与 ROS 无关。
"""Linear ADRC heading loop with a model-assisted current discrete ESO.

Model: yaw acceleration = -a * yaw_rate + b0 * u + f, where u is the yaw moment
[N m] the allocator turns into a nozzle angle, b0 = 1 / inertia, a is the yaw
damping rate and f is the total disturbance: current, wind, and every mismatch
between the model and the real hull. A third-order ESO estimates heading z1, yaw
rate z2 and f as z3; the control

    b0 * u = wc * (a + wc) * (ref - z1) - 2 * wc * z2 - z3

cancels f and leaves the closed-loop poles at -wc and -(a + wc). Below the
reference speed wc shrinks in proportion to speed, down to bandwidth_min_scale
times controller_bandwidth: the nozzles' moment falls with the square of speed,
and a full-bandwidth loop at 6 kn hunted on the whole-degree rudder steps.

Why the damping is in the model: the hull's yaw damping rate is about 1 / (yaw
time constant), 0.25 to 1.5 1/s over the speed range, as fast as the 1 Hz
sample rate. A plain integrator-chain ESO (a = 0) has to estimate that damping
as part of f and lags it, which overshoots every turn (tried: 20-30 degrees on
90 degree changes). The damping grows with speed (Nomoto scaling: constant yaw
inertia, damping proportional to speed), so a = damping_ref * U / U_ref; f then
only carries the slowly varying remainder, which the ESO tracks well.

Why the damping stays in the loop: the textbook law
b0 * u = wc**2 * e - 2 * wc * z2 + a * z2 - z3 places a double pole at -wc, but
with wc below a it uses the estimated rate to cancel most of the hull's
damping. At 1 Hz the ESO can only be a few times faster than the loop; when the
steering is weaker than modelled the estimated rate runs ahead of the real one
during a turn and the cancellation pushes the boat through the target (tried:
8 to 22 degrees of overshoot on 90 degree changes with half the steering).

The ESO is the current discrete form (Miklosovic, Radke and Gao, 2006): predict
with the exact zero-order-hold model, correct with the newest heading, all
observer poles at z = exp(-wo * h); the gains come from Ackermann's formula for
the damped model and reduce to the published closed form when a = 0. The ESO
predicts with the commanded moment after the moment limit but before the rudder
is rounded to whole degrees: when rounding swallows a small correction, the ESO
sees the boat not following, adds the shortfall to f and the command grows, so
rounding leaves no steady heading error.

While the moment is at its limit, the part of f that would grow against the
command is frozen (anti-windup): a boat that cannot follow a saturated rudder
is short of steering, not disturbed.

Tracking a turning reference comes from wc alone: at rate w the heading lags by
(a + 2 wc) / (wc (a + wc)) * w, 22 degrees at 2 deg/s at 16 kn with wc = 0.1.
In the end-to-end runs that put the boat 80 m off the route after a 45 degree
corner; a constant wc of 0.2 gave 31 m, 0.3 gave 12 m, the default (0.3,
scheduled down to 0.15) 20 m and the delivered ADRC 19 to 24 m. Feeding the
desired heading's rate forward did not help: the decision replans from the
boat's pose and around targets, so the desired heading jumps; the full
feedforward kicked the rudder from side to side, and the kd * ref_rate term
alone made no difference at wc = 0.3. A rate- and acceleration-limited
reference profile (tracking differentiator) made every mismatch case worse.

Angles are radians, counter-clockwise positive (ROS yaw); moments N m.
"""
from dataclasses import dataclass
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


# 带阻尼模型的零阶保持离散化：返回 (Phi, 控制输入列 g)，g 乘以 (b0 * u + f) 即一拍的状态增量。
def discrete_model(damping, h):
    if damping * h < 1e-6:
        g1, g2, alpha = h, 0.5 * h * h, 1.0
    else:
        alpha = math.exp(-damping * h)
        g1 = (1.0 - alpha) / damping
        g2 = (h - g1) / damping
    phi = [[1.0, g1, g2], [0.0, alpha, g1], [0.0, 0.0, 1.0]]
    return phi, (g2, g1)


# 当前型离散 ESO 的增益：误差阵 (I - L C) Phi 的三个特征值都放在 beta = exp(-wo h)（Ackermann 公式）。
def eso_gains(observer_bandwidth, h, damping=0.0):
    beta = math.exp(-observer_bandwidth * h)
    phi, _ = discrete_model(damping, h)
    row = phi[0]                                     # C Phi, C = [1, 0, 0]
    rows = [row]
    for _ in range(2):
        rows.append([sum(rows[-1][k] * phi[k][j] for k in range(3)) for j in range(3)])
    shifted = [[phi[i][j] - (beta if i == j else 0.0) for j in range(3)] for i in range(3)]
    p_phi = _matmul(_matmul(shifted, shifted), shifted)
    last_column = [r[2] for r in _inverse(rows)]
    return tuple(sum(p_phi[i][k] * last_column[k] for k in range(3)) for i in range(3))


# 线性 ADRC 参数：采样时间（秒）、控制器带宽和观测器带宽（弧度/秒）、转动惯量估计（千克·米²，b0 = 1/惯量）、
# 参考航速下的转艏阻尼率（1/秒，约为转艏时间常数的倒数；0 为不带阻尼模型的纯积分链 ESO）、
# 控制器带宽随航速调度的下限（低于参考航速时带宽按航速比例减小，不低于这个比例；1 为不调度）。
# 默认值按仿冒平台端到端的转角偏离和简化船模（舵效 0.5–1.3 倍、转艏时间常数 0.5–3 s）上的改向试验挑选，见 docs/ccs-platform.md；
# 惯量 130000 与船模在 16 节、时间常数 1.5 s 时的等效惯量一致，阻尼率 0.9 比该船模的 0.67 略大，是扫描里最稳的取值。
@dataclass(frozen=True)
class LadrcConfig:
    sample_time: float = 1.0
    controller_bandwidth: float = 0.3
    observer_bandwidth: float = 0.5
    inertia: float = 130000.0
    damping_ref: float = 0.9
    bandwidth_min_scale: float = 0.5

    def __post_init__(self):
        if min(self.sample_time, self.controller_bandwidth, self.observer_bandwidth, self.inertia) <= 0:
            raise ValueError("sample time, bandwidths and inertia must be positive")
        if self.damping_ref < 0:
            raise ValueError("damping_ref must be nonnegative")
        if not 0 < self.bandwidth_min_scale <= 1.0:
            raise ValueError("bandwidth_min_scale must be in (0, 1]")


# 艏向线性 ADRC：update 给出转艏力矩指令；speed_scale 为当前航速与参考航速之比（阻尼与航速成正比，带宽按它调度）。
class HeadingLADRC:
    """Model-assisted linear ADRC heading controller; see the module docstring."""

    def __init__(self, config=LadrcConfig()):
        self.config = config
        self.b0 = 1.0 / config.inertia
        self._gains_cache = {}
        self.reset()

    def reset(self):
        self.z = None
        self.applied_moment = 0.0
        self.saturated = False
        self.damping = 0.0

    def disturbance(self):
        return 0.0 if self.z is None else self.z[2]

    def _gains(self, damping, h):
        key = (round(damping, 4), round(h, 3))
        if key not in self._gains_cache:
            if len(self._gains_cache) > 512:
                self._gains_cache.clear()
            self._gains_cache[key] = eso_gains(self.config.observer_bandwidth, h, damping)
        return self._gains_cache[key]

    def update(self, desired_yaw, measured_yaw, moment_limit, dt=None, speed_scale=1.0):
        """Return the yaw moment [N m], limited to +-moment_limit."""
        cfg = self.config
        h = cfg.sample_time if dt is None or not math.isfinite(dt) or dt <= 0.0 else float(dt)
        if self.z is None:
            self.z = [float(measured_yaw), 0.0, 0.0]
        else:
            # 预测用上一拍的阻尼（与上一拍的控制量对应），再按新量测校正。
            phi, (g2, g1) = discrete_model(self.damping, h)
            z1, z2, z3 = self.z
            drive = self.b0 * self.applied_moment + z3
            p1 = z1 + phi[0][1] * z2 + g2 * drive
            p2 = phi[1][1] * z2 + g1 * drive
            innovation = _wrap(measured_yaw - p1)
            l1, l2, l3 = self._gains(self.damping, h)
            correction = l3 * innovation
            if self.saturated and correction * self.applied_moment < 0.0:
                # 抗饱和：力矩已到限幅时，船跟不上的那部分多半是舵效不够，不该记成要抵消的扰动。
                # 跟不上时扰动估计会朝与力矩相反的方向长（再由控制量去"抵消"），只冻结这一方向，
                # 船转得比预期快时照常修正。
                correction = 0.0
            self.z = [p1 + l1 * innovation, p2 + l2 * innovation, z3 + correction]
        speed_scale = max(float(speed_scale), 0.0)
        self.damping = cfg.damping_ref * speed_scale
        z1, z2, z3 = self.z
        wc = cfg.controller_bandwidth * min(max(speed_scale, cfg.bandwidth_min_scale), 1.0)
        a = self.damping
        # 闭环极点在 -wc 和 -(a + wc)：船体自身的阻尼留在环里，不靠估计的角速度去抵消（见模块说明）。
        command = (wc * (a + wc) * _wrap(desired_yaw - z1) - 2.0 * wc * z2 - z3) / self.b0
        self.saturated = abs(command) >= moment_limit
        command = max(-moment_limit, min(moment_limit, command))
        self.applied_moment = command
        return command
