# 救援艇（双喷泵 + 双舵）用的 CCS 交付控制器：纵向 PI 和改进 ADRC 原样取自 ccs_controller，本模块补上救援艇需要的部分——
# 按平台速度表标定的推力和前馈、喷口偏转的转艏力矩分配、按航速调度的艏向增益、1 Hz 参数；与 ROS 无关。
"""The delivered CCS controller adapted to the twin-waterjet rescue vessel.

The structure is the delivered one: the longitudinal PI turns the speed error
into a surge force [N], the improved ADRC turns the heading error into a yaw
moment [N m], and an allocator turns both into actuator orders. This module
adds what the 12 t rescue vessel needs and the delivered allocator lacks:

thrust calibration  Steady thrust equals drag, modelled as ``drag * U**2`` with
                    ``drag`` chosen so that ``total_thrust_max`` sustains the
                    top speed of the platform's speed table. Thrust and
                    telegraph are then related through that table, and the PI
                    rides on the feedforward ``drag * U_desired**2``.
allocation          Both jets get the same telegraph. The yaw moment comes from
                    deflecting both nozzles, ``lever * thrust * sin(angle)``,
                    where thrust is the larger of the commanded thrust and the
                    drag at the current speed (a coasting boat still answers
                    the rudder through its speed); ``steering_basis="speed"``
                    uses the drag alone, for a platform whose rudder effect
                    does not grow with the telegraph. A positive (counter-
                    clockwise) moment needs a port, i.e. negative, rudder order.
gain scheduling     With that allocation the heading loop's time constant is
                    yaw damping over k_p, and yaw damping grows with speed;
                    likewise a force error moves the speed by 1 / (2 drag U).
                    Both controllers' gains are therefore scaled with speed
                    around ``reference_speed``.
operating limits    Each step the PI's force and integral limits are set to what
                    the jets can still add or take off the feedforward (between
                    zero and full thrust), and the ADRC's moment limits to what
                    the nozzles can make at the current thrust, so the delivered
                    anti-windup sees the real saturation. When the reference
                    speed changes, the PI integral is rescaled with the square
                    of the speed ratio, as a drag mismatch is.
1 Hz                The platform reports once per second: sample time 1 s and a
                    3-sample heading filter instead of 0.1 s and 10 samples.

Headings are degrees from north, clockwise (the platform's convention) and are
converted to ROS yaw for the ADRC, whose moment is counter-clockwise positive.
Speeds are m/s. Orders follow the CCS ``$OSJET`` message: rudder (nozzle
azimuth) degrees with one decimal, starboard positive, and telegraph (power)
percent, ahead only (0..limit).
"""
from dataclasses import dataclass, field
import math

from common.geodesy import heading_to_yaw

from .ccs_controller.adrc_controller import ADRCController
from .ccs_controller.pi_controller import PIController
from .ladrc import HeadingLADRC, LadrcConfig
from .protocol import AZIMUTH_LIMIT, KNOT, POWER_LIMIT


# 纵向 PI 的救援艇参数（参考航速下的增益，运行时按航速缩放）：输出是叠在速度表前馈上的修正力（牛）。
# 力和积分的限幅每拍按"推力在零到满推力之间"重设，这里的值只在第一拍之前用。
def _pi_defaults():
    return {"sample_time": 1.0, "k_p_speed": 2000.0, "k_i_speed": 150.0, "force_min": -20000.0,
            "force_max": 20000.0, "integral_min": -20000.0, "integral_max": 20000.0}


# 改进 ADRC 的救援艇参数（参考航速下的增益，运行时按航速缩放三个增益）：力矩单位牛·米，误差单位弧度。
# 力矩限幅每拍按当前推力下喷口能产生的最大力矩重设；这组增益是在船模参数大范围偏差下挑的（见 docs/ccs-platform.md）。
def _adrc_defaults():
    return {"sample_time": 1.0, "k_p_heading": 15000.0, "k_d_heading": 30000.0, "k_i_heading": 300.0,
            "moment_min": -63000.0, "moment_max": 63000.0, "integral_min": -3000.0, "integral_max": 3000.0,
            "error_reset_deg": 20.0, "acceleration_gain": 0.0, "filter_window_length": 3,
            "filter_history_length": 10}


# 舵效推力的取法：thrust 为指令推力与当前航速阻力取大者（喷水推进：推力大舵效就大）；speed 只按当前航速的阻力（普通舵）。
STEERING_BASES = ("thrust", "speed")
# 艏向环：delivered 为交付的改进 ADRC（PID + 回归滤波，增益按航速调度）；ladrc 为带 ESO 的模型辅助线性 ADRC（ladrc.py）。
HEADING_CONTROLLERS = ("delivered", "ladrc")


# 救援艇参数：两台喷泵满车钟的总推力（牛，按 2 × 331 kW、38 节、推进效率约 0.6 估）、喷口到重心的纵向距离（米）、
# 舵令（方位角）和车钟（动力）上限、算推力和增益时的最低航速（米/秒）、增益调度的参考航速（米/秒，16 节）与缩放上下限、
# 舵效推力的取法。舵令上限默认仍为 35 度（增益按它调过，力矩限幅随它变）；$OSJET 允许到 45 度。
@dataclass(frozen=True)
class JetControlConfig:
    total_thrust_max: float = 20000.0
    nozzle_lever: float = 5.5
    rudder_limit: int = 35
    telegraph_limit: int = POWER_LIMIT
    min_effective_speed: float = 2.0
    reference_speed: float = 16.0 * KNOT
    schedule_min: float = 0.25
    schedule_max: float = 2.5
    steering_basis: str = "thrust"
    pi: dict = field(default_factory=_pi_defaults)
    adrc: dict = field(default_factory=_adrc_defaults)
    # 艏向环选择，以及 ladrc 时的参数。
    heading_controller: str = "delivered"
    ladrc: LadrcConfig = field(default_factory=LadrcConfig)

    def __post_init__(self):
        if min(self.total_thrust_max, self.nozzle_lever, self.min_effective_speed, self.reference_speed) <= 0:
            raise ValueError("thrust, lever, minimum speed and reference speed must be positive")
        if self.steering_basis not in STEERING_BASES:
            raise ValueError(f"steering_basis must be one of {STEERING_BASES}")
        if self.heading_controller not in HEADING_CONTROLLERS:
            raise ValueError(f"heading_controller must be one of {HEADING_CONTROLLERS}")
        if not 0 < self.rudder_limit <= AZIMUTH_LIMIT or not 0 < self.telegraph_limit <= POWER_LIMIT:
            raise ValueError(f"rudder_limit must be in (0, {AZIMUTH_LIMIT}], telegraph_limit in (0, {POWER_LIMIT}]")
        if not 0 < self.schedule_min <= 1.0 <= self.schedule_max:
            raise ValueError("schedule limits must satisfy 0 < min <= 1 <= max")


# 喷水推进分配：同一车钟给两台喷泵，两个喷口同角度偏转产生转艏力矩。推力与车钟按速度表互换。
class WaterjetAllocator:
    """Allocate a surge force and a yaw moment to one telegraph and one rudder order."""

    def __init__(self, speed_table_entries, config=JetControlConfig()):
        ahead = sorted((float(p), float(k)) for p, k in speed_table_entries if p > 0 and k > 0)
        if not ahead:
            raise ValueError("the speed table needs at least one ahead entry with positive speed")
        if any(b[1] <= a[1] for a, b in zip(ahead, ahead[1:])):
            raise ValueError("ahead speeds must increase with the telegraph order")
        self.config = config
        self.table = [(0.0, 0.0)] + [(p, k * KNOT) for p, k in ahead]
        self.top_speed = self.table[-1][1]
        self.drag = config.total_thrust_max / self.top_speed ** 2

    def speed_for_percent(self, percent):
        if percent <= 0.0:
            return 0.0
        for (p0, u0), (p1, u1) in zip(self.table, self.table[1:]):
            if percent <= p1:
                return u0 + (u1 - u0) * (percent - p0) / (p1 - p0)
        return self.top_speed

    def percent_for_speed(self, speed):
        if speed <= 0.0:
            return 0.0
        for (p0, u0), (p1, u1) in zip(self.table, self.table[1:]):
            if speed <= u1:
                return p0 + (p1 - p0) * (speed - u0) / (u1 - u0)
        return self.table[-1][0]

    # 两台合计的稳态推力（牛）与车钟（%）互换：推力等于该车钟稳态航速下的阻力。
    def thrust_for_percent(self, percent):
        return self.drag * self.speed_for_percent(percent) ** 2

    def percent_for_thrust(self, thrust):
        return self.percent_for_speed(math.sqrt(max(thrust, 0.0) / self.drag))

    def steady_thrust(self, speed):
        return self.drag * speed ** 2

    # 舵效推力：thrust 时为指令推力与当前航速下的阻力取大者（滑行中的船仍靠航速保有舵效），speed 时只取后者；
    # 都不低于最低有效航速下的阻力。
    def steering_thrust(self, telegraph, speed):
        floor = self.steady_thrust(max(abs(speed), self.config.min_effective_speed))
        if self.config.steering_basis == "speed":
            return floor
        return max(self.thrust_for_percent(telegraph), floor)

    # 喷口在该推力下能产生的最大转艏力矩（牛·米）。
    def max_moment(self, thrust):
        return self.config.nozzle_lever * thrust * math.sin(math.radians(self.config.rudder_limit))

    # 返回 (舵令度，1 位小数，右正；车钟整数 %；舵效推力 N)。转艏力矩逆时针为正，需要左舵（负）。
    def allocate(self, surge_force, yaw_moment, speed):
        cfg = self.config
        percent = min(max(self.percent_for_thrust(surge_force), 0.0), float(cfg.telegraph_limit))
        telegraph = int(round(percent))
        thrust = self.steering_thrust(telegraph, speed)
        ratio = yaw_moment / (cfg.nozzle_lever * thrust)
        angle = -math.degrees(math.asin(min(max(ratio, -1.0), 1.0)))
        rudder = round(min(max(angle, -cfg.rudder_limit), cfg.rudder_limit), 1)
        return rudder, telegraph, thrust


# 救援艇控制器：交付的 PI（纵向力修正）和 ADRC（转艏力矩）加速度表前馈、航速增益调度和喷水推进分配。
class RescueJetController:
    """Delivered PI + ADRC with the rescue-vessel allocation, feedforward and scheduling."""

    def __init__(self, speed_table_entries, config=JetControlConfig()):
        self.config = config
        self.allocator = WaterjetAllocator(speed_table_entries, config)
        self.pi = PIController(dict(config.pi))
        self.adrc = ADRCController(dict(config.adrc))
        self.heading_gains = {key: float(config.adrc[key]) for key in ("k_p_heading", "k_d_heading", "k_i_heading")}
        self.speed_gains = {key: float(config.pi[key]) for key in ("k_p_speed", "k_i_speed")}
        self.ladrc = HeadingLADRC(config.ladrc)
        self.last_desired_speed = None
        self.steering_thrust = None
        self.last = {}

    # 没有速度表时的线性兜底：100% 对应 max_knots。
    @classmethod
    def linear(cls, max_knots, config=JetControlConfig()):
        return cls([(100.0, max_knots)], config)

    def reset(self):
        self.pi.reset()
        self.adrc.reset()
        self.ladrc.reset()
        self.last_desired_speed = None
        self.steering_thrust = None
        self.last = {}

    # 艏向环：交付的改进 ADRC（增益按航速缩放）或带 ESO 的线性 ADRC；力矩限在当前推力下喷口能给的最大值。
    def _heading_moment(self, desired_heading, heading, desired_speed, speed, dt, moment_limit):
        yaw_desired, yaw = heading_to_yaw(desired_heading), heading_to_yaw(heading)
        if self.config.heading_controller == "ladrc":
            # 转艏阻尼与航速成正比（转动惯量不变）：按航速相对参考航速的比例给 ESO 的阻尼模型和带宽调度。
            speed_scale = max(abs(speed), self.config.min_effective_speed) / self.config.reference_speed
            return self.ladrc.update(yaw_desired, yaw, moment_limit, dt, speed_scale=speed_scale), 1.0
        heading_scale = self.schedule(speed)
        self.adrc.update_config({**{key: value * heading_scale for key, value in self.heading_gains.items()},
                                 "moment_min": -moment_limit, "moment_max": moment_limit})
        return self.adrc.compute(yaw_desired, yaw, desired_speed, speed, dt), heading_scale

    # 增益缩放系数：航速（不低于最低有效航速）与参考航速之比，限在上下限之间。
    def schedule(self, speed):
        cfg = self.config
        scale = max(abs(speed), cfg.min_effective_speed) / cfg.reference_speed
        return min(max(scale, cfg.schedule_min), cfg.schedule_max)

    # heading 为真北顺时针度，speed 为米/秒，dt 为距上次的秒数；返回 (舵令, 车钟)。
    def update(self, desired_heading, heading, desired_speed, speed, dt):
        cfg = self.config
        dt = dt if math.isfinite(dt) and dt > 0.0 else cfg.adrc["sample_time"]
        if self.steering_thrust is None:
            self.steering_thrust = self.allocator.steering_thrust(0, speed)
        moment_limit = self.allocator.max_moment(self.steering_thrust)
        moment, heading_scale = self._heading_moment(desired_heading, heading, desired_speed, speed, dt, moment_limit)
        if desired_speed <= 0.05:
            # 要停船：车钟归零，PI 清零，下次起步重新累积。
            self.pi.reset()
            self.last_desired_speed = None
            feedforward = correction = 0.0
        else:
            feedforward = self.allocator.steady_thrust(desired_speed)
            if self.last_desired_speed:
                # 阻力偏差与航速平方成比例：参考航速变化时同比例换算积分，避免高速时攒下的修正带到低速。
                ratio = min(max(desired_speed / self.last_desired_speed, 0.25), 4.0)
                self.pi.integral_speed *= ratio * ratio
            self.last_desired_speed = desired_speed
            # 按当前航速缩放：低速起步时修正力小一些，大误差段主要靠前馈，追上时不冲过头。
            speed_scale = self.schedule(speed)
            room = cfg.total_thrust_max - feedforward
            self.pi.update_config({**{key: value * speed_scale for key, value in self.speed_gains.items()},
                                   "force_min": -feedforward, "force_max": room,
                                   "integral_min": -feedforward, "integral_max": room})
            correction = self.pi.compute(0.0, 0.0, desired_speed, speed, dt)
        rudder, telegraph, self.steering_thrust = self.allocator.allocate(feedforward + correction, moment, speed)
        self.last = dict(moment=round(moment, 1), feedforward=round(feedforward, 1), correction=round(correction, 1),
                         heading_scale=round(heading_scale, 3))
        if cfg.heading_controller == "ladrc":
            # ESO 按限幅后的指令力矩预测（不按取整后的舵角）：高速时小修正会被取整掉，按指令预测时 ESO 能看出
            # 船没跟上，把差额记进总扰动、下一拍加大指令，相当于积分作用，舵角取整就不会留下稳态误差。
            self.last.update(disturbance=round(self.ladrc.disturbance(), 5))
        return rudder, telegraph
