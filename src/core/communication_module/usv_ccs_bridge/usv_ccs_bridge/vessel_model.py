# 假 CCS 服务器和闭环测试用的简化本船：一阶 Nomoto 转艏加一阶航速响应。参数按 Transas 救助艇操纵手册粗估，不是 CCS 平台的船模。
"""Simplified own ship for the stand-in CCS server and closed-loop tests.

Yaw follows a first-order Nomoto model whose steady turn rate saturates at
``max_rot``; speed follows the telegraph through the speed table with a
first-order lag. Defaults are rough fits of the Transas rescue-vessel booklet
(12 t, twin water jets): 10 degrees of rudder at 37.5 kn turn at 318.5 deg/min,
35 degrees at about 33 kn at 774 deg/min. Positions are map metres (x east,
y north), headings degrees from north clockwise, speeds m/s.

The yaw time constant is ``yaw_time_constant`` at 16 kn and, with
``yaw_scaling="speed"`` (default), inversely proportional to speed: the yaw
inertia stays the same while the yaw damping grows with speed, as the Nomoto
scaling of a real hull has it. ``"constant"`` keeps one time constant.

Steering ``rudder`` scales the rudder effect with speed only, as for a
conventional rudder. Steering ``jet`` (default; the booklet lists the rudders as
water jets) scales it with jet thrust instead: the jet follows the telegraph
with a short lag, its thrust is taken as the drag it sustains at its table speed
(proportional to that speed squared), and the effect is that thrust over the
thrust needed at the current speed. At a steady speed both modes agree; with the
telegraph at zero a jet keeps only ``jet_residual`` of its steering, and with a
high telegraph at low speed it steers harder.

``step_jets`` takes the two jets' orders separately (``step`` gives both the
same; ``step_osjet`` takes them as the platform's ``$OSJET`` does, port-positive
azimuth with the right one overriding the left). The nozzles act as one rudder
at the mean azimuth, and the speed follows
the mean jet thrust (astern from the table's astern entries). A power
difference turns the boat as well: half of ``jet_spacing`` times the thrust
difference is a yaw moment, entered as the deflection that would make the same
moment at ``nozzle_lever`` with the thrust needed for the current speed; below
``min_steer_speed`` it acts as at that speed, so the boat still pivots.
"""
from dataclasses import dataclass
import math

from .protocol import AZIMUTH_SIGN, KNOT

STEERING_MODES = ("jet", "rudder")
YAW_SCALINGS = ("speed", "constant")


# 线性插值速度表：entries 为 (车钟百分比, 航速节)，超出表的两端取端点。
def table_speed_knots(entries, percent):
    table = sorted((float(p), float(k)) for p, k in entries)
    if (0.0, 0.0) not in table:
        table = sorted(table + [(0.0, 0.0)])
    if percent <= table[0][0]:
        return table[0][1]
    for (p0, k0), (p1, k1) in zip(table, table[1:]):
        if percent <= p1:
            return k0 + (k1 - k0) * (percent - p0) / (p1 - p0)
    return table[-1][1]


# 船模参数：单位航速舵效（度/秒每度每米/秒）、最大转艏角速度（度/秒）、转艏与航速时间常数（秒）、舵机转速（度/秒）；
# 转向方式、喷泵停车时剩下的舵效比例、喷泵推力跟随车钟的时间常数（秒）、算舵效比例时的最低航速（米/秒）；
# 恒定转艏扰动，折算成等效舵角（度，右正，模拟偏流、偏风等：直航要压这么多反舵）；
# 转艏时间常数随航速的变化：speed 为转动惯量不变、转艏阻尼与航速成正比（时间常数与航速成反比，在 time_constant_speed
# 下等于 yaw_time_constant），constant 为各航速同一个时间常数；两台喷泵的横向间距和喷口到重心的距离（米，推力差折算舵角用）。
@dataclass(frozen=True)
class VesselParams:
    rudder_gain_per_speed: float = 0.0275
    max_rot: float = 13.0
    yaw_time_constant: float = 1.5
    speed_time_constant: float = 8.0
    rudder_rate: float = 20.0
    steering: str = "jet"
    jet_residual: float = 0.15
    jet_time_constant: float = 1.0
    min_steer_speed: float = 1.0
    rudder_bias: float = 0.0
    yaw_scaling: str = "speed"
    time_constant_speed: float = 16.0 * KNOT
    jet_spacing: float = 1.6
    nozzle_lever: float = 5.5

    def __post_init__(self):
        if self.steering not in STEERING_MODES:
            raise ValueError(f"steering must be one of {STEERING_MODES}")
        if self.yaw_scaling not in YAW_SCALINGS:
            raise ValueError(f"yaw_scaling must be one of {YAW_SCALINGS}")


# 本船状态与积分；step 按舵令和车钟令、step_jets 按两台喷泵各自的动力和方位角推进 dt 秒（内部 0.1 秒子步）。
class NomotoVessel:
    """First-order Nomoto yaw plus first-order speed response."""

    def __init__(self, x, y, heading, speed_mps, speed_table, params=VesselParams()):
        self.x, self.y, self.heading, self.speed = float(x), float(y), float(heading) % 360.0, float(speed_mps)
        self.rot = 0.0
        self.rudder = 0.0
        self.speed_table = tuple(speed_table)
        self.params = params
        # 两台喷泵当前的车钟（滞后于车钟令）及其平均；从与初始航速匹配的稳态开始。
        self.jet = self._percent_for_speed(self.speed / KNOT)
        self.jets = (self.jet, self.jet)

    def _percent_for_speed(self, knots):
        ahead = sorted((float(p), float(k)) for p, k in self.speed_table if p > 0 and k > 0)
        previous = (0.0, 0.0)
        for p, k in ahead:
            if knots <= k:
                return previous[0] + (p - previous[0]) * (knots - previous[1]) / (k - previous[1])
            previous = (p, k)
        return ahead[-1][0] if ahead else 0.0

    # 一台喷泵在该车钟下的稳态推力，以阻力系数为单位：表上航速平方的一半（两台合计即航速平方），倒车为负。
    def _jet_thrust(self, percent):
        speed = table_speed_knots(self.speed_table, percent) * KNOT
        return 0.5 * math.copysign(speed * speed, speed)

    # 舵效比例：rudder 恒为 1；jet 为两台喷泵合计推力与当前航速所需推力之比，不低于 jet_residual。
    def steering_factor(self):
        p = self.params
        if p.steering == "rudder":
            return 1.0
        thrust = sum(self._jet_thrust(jet) for jet in self.jets)
        return max(thrust / max(abs(self.speed), p.min_steer_speed) ** 2, p.jet_residual)

    # 推力差折成的等效舵角（度，右正）：左侧推力大于右侧时向右转。
    def differential_rudder(self):
        p = self.params
        left, right = (self._jet_thrust(jet) for jet in self.jets)
        needed = max(abs(self.speed), p.min_steer_speed) ** 2
        return math.degrees(0.5 * p.jet_spacing * (left - right) / (p.nozzle_lever * needed))

    # 当前航速下的转艏时间常数（秒）。
    def yaw_time_constant(self):
        p = self.params
        if p.yaw_scaling == "constant":
            return p.yaw_time_constant
        return p.yaw_time_constant * p.time_constant_speed / max(abs(self.speed), p.min_steer_speed)

    def step(self, dt, rudder_order, telegraph_percent, substep=0.1):
        self.step_jets(dt, telegraph_percent, rudder_order, telegraph_percent, rudder_order, substep)

    # 按控制器给出的 $OSJET 指令推进（顺序同 $OSJET：左油门、左方位角、右油门、右方位角）：同平台，方位角左正右负、
    # 后面的右方位角覆盖左方位角，换成船模的右正舵令。
    def step_osjet(self, dt, left_throttle, left_azimuth, right_throttle, right_azimuth, substep=0.1):
        nozzle = AZIMUTH_SIGN * right_azimuth
        self.step_jets(dt, left_throttle, nozzle, right_throttle, nozzle, substep)

    # 两台喷泵各自的动力（%）和方位角（度，右正）：喷口按两侧方位角平均转向，航速跟两台合计推力，推力差另产生转艏。
    def step_jets(self, dt, left_power, left_azimuth, right_power, right_azimuth, substep=0.1):
        p = self.params
        rudder_order = 0.5 * (left_azimuth + right_azimuth)
        powers = (float(left_power), float(right_power))
        thrust = sum(self._jet_thrust(power) for power in powers)
        target_speed = math.copysign(math.sqrt(abs(thrust)), thrust)
        remaining = float(dt)
        while remaining > 1e-9:
            h = min(substep, remaining)
            remaining -= h
            change = max(-p.rudder_rate * h, min(p.rudder_rate * h, rudder_order - self.rudder))
            self.rudder += change
            self.jets = tuple(jet + (power - jet) * h / p.jet_time_constant for jet, power in zip(self.jets, powers))
            self.jet = 0.5 * sum(self.jets)
            nozzle = abs(self.speed) * self.steering_factor() * (self.rudder + p.rudder_bias)
            differential = max(abs(self.speed), p.min_steer_speed) * self.differential_rudder()
            steady = p.max_rot * math.tanh(p.rudder_gain_per_speed * (nozzle + differential) / p.max_rot)
            self.rot += (steady - self.rot) * min(h / self.yaw_time_constant(), 1.0)
            self.heading = (self.heading + self.rot * h) % 360.0
            self.speed += (target_speed - self.speed) * h / p.speed_time_constant
            course = math.radians(self.heading)
            self.x += self.speed * math.sin(course) * h
            self.y += self.speed * math.cos(course) * h
