# 矢量平移控制器：保持艏向，把船沿一条折线平移到终点并停稳，用于靠离泊。
# 三个内环都是交付代码：艏向用 0914 艏向控制器，纵向用 0914 航速 PI，横向用 0924 横向控制器；本层只推进参考点、切换阶段、判定到位。
"""Translate a vessel along a polyline while holding a fixed heading.

The delivered controllers contain no translation mode, only its parts, so this
adapter composes them and adds the reference and the phase logic:

- heading: ``adrc_core.ADRCController`` turns the target heading into a yaw moment;
- sway: the 0924 ``LateralController`` (through ``LateralThrust``) turns the
  body-lateral offset of the moving reference point into a lateral force;
- surge: ``adrc_core.PIController`` tracks ``u_ref + position_speed_gain * e_x``,
  the same cascade the station-keeping controller uses.

``ThrusterOutput`` later shares the three requests between the thrusters; the
force limits here are checked at startup so that neither it nor
``allocate_force`` has to scale them.

Phases: ALIGN holds the entry position and turns to the target heading; MOVE
moves a reference point along the polyline with a trapezoidal speed profile;
SETTLE waits at the end until position, heading and speeds are inside their
tolerances for ``settle_time`` and then reports GOAL_REACHED. A vessel that
cannot produce lateral force gets INVALID_INPUT.
"""
from dataclasses import dataclass
import math

import numpy as np

from common.dynamics import allocate_force
from common.math_helper import translation_polyline, wrap_angle
from common.models import AlgorithmStatus, ControlCommand
from .adrc_core import PIController, ADRCController as HeadingController, LateralController
from .lateral_thrust import LateralThrust, RoutePoint


def _clip(value, limit):
    return max(-limit, min(limit, value))


# 平移目标：path 为 ((x, y), ...)，末点是终点；heading 为全程保持的 ROS yaw（弧度）。坐标系与船舶状态相同。
@dataclass(frozen=True)
class TranslationTarget:
    path: tuple
    heading: float


class TranslationController:
    # 内环键沿用交付核心的默认值；两个积分限幅和横向力限幅加前缀，区分三条通道。
    # 距离米、速度米/秒、力牛顿、力矩牛·米、时间秒。横向环死区默认取零：侧推恰为零时全回转桨会回正，到位附近桨角来回摆。
    DEFAULTS = {
        "translate_speed": .3, "approach_speed": .1, "slow_distance": 2., "acceleration": .03,
        "max_tracking_error": 1., "position_speed_gain": .24, "max_correction_speed": .3,
        "command_limit": .6, "command_slew_rate": .6,
        "align_tolerance_deg": 3., "align_yaw_rate": .02, "align_time": 1.,
        "position_tolerance": .1, "heading_tolerance_deg": 2.,
        "settle_speed": .03, "settle_yaw_rate": .01, "settle_time": 2.,
        "sample_time": .1, "max_sample_gap": .5, "max_path_length": 30.,
        "k_p_speed": 8., "k_i_speed": .8, "force_min": -8., "force_max": 8.,
        "speed_integral_min": -8., "speed_integral_max": 8.,
        "k_p_heading": 1.5, "k_d_heading": .5, "k_i_heading": .03,
        "moment_min": -2., "moment_max": 2.,
        "heading_integral_min": -.25, "heading_integral_max": .25,
        "error_reset_deg": 20., "acceleration_gain": 0.,
        "filter_window_length": 10, "filter_history_length": 50,
        "k_p_lateral": 4., "k_d_lateral": 1.2, "k_i_lateral": .1,
        "lateral_force_min": -6., "lateral_force_max": 6.,
        "lateral_integral_min": -2., "lateral_integral_max": 2.,
        "distance_deadband": 0., "velocity_deadband": 0., "error_reset_distance": 1.,
    }
    # 参考点末段的最低速度，米/秒：按 √(2·a·剩余距离) 减速时保证有限拍内走到终点。
    MIN_REFERENCE_SPEED = .02

    # 启动即核验：外层参数的范围、三个内环的配置（由交付类自己校验）以及推力包络。没有横向力的船模也能构造，只是不能计算。
    def __init__(self, model, config=None):
        self.model = model
        supplied = dict(config or {})
        unknown = set(supplied) - set(self.DEFAULTS)
        if unknown:
            raise ValueError(f"Unknown translation controller config: {sorted(unknown)}")
        cfg = {**self.DEFAULTS, **supplied}
        for key, value in cfg.items():
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError(f"translation controller {key} must be finite and numeric")
            if key in ("filter_window_length", "filter_history_length"):
                if type(value) is not int:
                    raise ValueError(f"translation controller {key} must be an integer")
            else:
                cfg[key] = float(value)
        for key in ("translate_speed", "approach_speed", "slow_distance", "acceleration",
                    "max_tracking_error", "max_correction_speed", "command_slew_rate",
                    "align_tolerance_deg", "align_yaw_rate", "align_time",
                    "position_tolerance", "heading_tolerance_deg", "settle_speed",
                    "settle_yaw_rate", "settle_time", "sample_time", "max_sample_gap",
                    "max_path_length"):
            if cfg[key] <= 0:
                raise ValueError(f"translation controller {key} must be positive")
        if cfg["position_speed_gain"] < 0:
            raise ValueError("translation controller position_speed_gain must be nonnegative")
        if not 0 < cfg["command_limit"] <= 1:
            raise ValueError("translation controller command_limit must be in (0, 1]")
        if max(cfg["align_tolerance_deg"], cfg["heading_tolerance_deg"]) > 180:
            raise ValueError("translation controller heading tolerances must not exceed 180 degrees")
        if not cfg["approach_speed"] <= cfg["translate_speed"] <= model.velocity_max:
            raise ValueError("translation controller needs approach_speed <= translate_speed <= velocity_max")
        if cfg["slow_distance"] > cfg["max_path_length"]:
            raise ValueError("translation controller slow_distance must not exceed max_path_length")
        self.config = cfg
        speed_cfg = {key: cfg[key] for key in PIController.DEFAULTS
                     if key not in ("integral_min", "integral_max")}
        heading_cfg = {key: cfg[key] for key in HeadingController.DEFAULTS
                       if key not in ("integral_min", "integral_max")}
        lateral_cfg = {key: cfg[key] for key in LateralController.DEFAULTS
                       if key not in ("force_min", "force_max", "integral_min", "integral_max")}
        for suffix in ("min", "max"):
            speed_cfg["integral_" + suffix] = cfg["speed_integral_" + suffix]
            heading_cfg["integral_" + suffix] = cfg["heading_integral_" + suffix]
            lateral_cfg["integral_" + suffix] = cfg["lateral_integral_" + suffix]
            lateral_cfg["force_" + suffix] = cfg["lateral_force_" + suffix]
        # The delivered constructors validate gains, ordering and filter lengths.
        self.speed_loop = PIController(speed_cfg)
        self.heading_loop = HeadingController(heading_cfg)
        LateralController(lateral_cfg)
        surge = max(-cfg["force_min"], cfg["force_max"])
        moment = max(-cfg["moment_min"], cfg["moment_max"])
        sway = max(-cfg["lateral_force_min"], cfg["lateral_force_max"])
        # 左右桨命令不得被 allocate_force 缩放，否则实际纵向力和力矩小于内环以为的值。
        allocate_force(0., 0., model, cfg["command_limit"])
        if (surge + moment / model.D) / (2. * model.max_force) > cfg["command_limit"] + 1e-9:
            raise ValueError("translation controller surge force and yaw moment limits exceed command_limit")
        self.max_lateral = float(model.max_lateral_force)
        self.lateral = None
        if self.max_lateral > 0:
            # LateralThrust also checks that the force limits contain zero and
            # stay within max_lateral_force.
            self.lateral = LateralThrust(model, {"enabled": True, "max_sample_gap": cfg["max_sample_gap"],
                                                 **lateral_cfg})
            # 两台艉部全回转桨还要用纵向差动抵消横向力带出的转艏力矩，单桨合力不得超过 max_force。
            if model.type == "Azimuth" and (
                    .5 * surge + .5 * (moment + abs(model.thruster_x) * sway) / model.D
                    > model.max_force * (1. + 1e-9)):
                raise ValueError("translation controller force limits exceed the thrust of one azimuth thruster")
        self.reset()

    # 新任务、停止跟踪或观测中断后调用：下一有效观测重新以当时船位为入口，从离它最近的折线点继续。
    def reset(self):
        self.phase = None
        self._polyline = None
        self._lengths = None
        self._distance = 0.
        self._speed = 0.
        self._acceleration = 0.
        self._dwell = 0.
        self._last = ControlCommand()
        self._result = None
        self._replaced = False
        self.last_stamp = None
        self._reset_loops()

    def _reset_loops(self):
        self.speed_loop.reset()
        self.heading_loop.reset()
        if self.lateral is not None:
            self.lateral.reset()

    # 节点每拍把实际发布的命令告诉本控制器，作为下一拍变化率限幅的起点；安全层换掉了输出时，下一拍清掉内环积分。
    def observe_command(self, command):
        """Record the published command; never raises."""
        try:
            if not command.is_valid():
                return
            if any(abs(a - b) > 1e-12 for a, b in (
                    (command.left, self._last.left), (command.right, self._last.right),
                    (command.lateral, self._last.lateral))):
                self._replaced = True
            self._last = ControlCommand(command.left, command.right, command.lateral)
        except (AttributeError, TypeError):
            return

    # 参考点位置和前进方向：distance 为从入口起沿折线走过的弧长。
    def _reference(self, distance):
        points, lengths = self._polyline, self._lengths
        if len(points) == 1:
            return points[0], np.zeros(2)
        index = min(int(np.searchsorted(lengths, distance, side="right")) - 1, len(points) - 2)
        index = max(index, 0)
        delta = points[index + 1] - points[index]
        span = lengths[index + 1] - lengths[index]
        direction = delta / span
        return points[index] + direction * min(max(distance - lengths[index], 0.), span), direction

    # 首个有效拍锁存折线；艏向已经对准时直接平移，并按当前沿线速度接上参考速度，避免中断恢复时先刹再走。
    def _latch(self, state, target, heading_error):
        cfg = self.config
        self._polyline = translation_polyline((state.x, state.y), target.path)
        steps = np.linalg.norm(np.diff(self._polyline, axis=0), axis=1)
        self._lengths = np.concatenate(([0.], np.cumsum(steps)))
        if self._lengths[-1] > cfg["max_path_length"]:
            raise ValueError("translation path is longer than max_path_length")
        self._distance = self._speed = self._acceleration = self._dwell = 0.
        aligned = (abs(heading_error) <= math.radians(cfg["align_tolerance_deg"])
                   and abs(state.r) <= cfg["align_yaw_rate"])
        self.phase = "MOVE" if aligned else "ALIGN"
        if aligned and len(self._polyline) > 1:
            _, direction = self._reference(0.)
            along = float(np.dot(state.world_velocity, direction))
            self._speed = min(max(along, 0.), cfg["translate_speed"])

    # 梯形速度规划：巡航 translate_speed，最后 slow_distance 降到 approach_speed，并始终满足 v ≤ √(2·a·剩余距离)。
    def _advance(self, error, step):
        cfg = self.config
        total = float(self._lengths[-1])
        remaining = total - self._distance
        previous = self._speed
        if remaining <= 1e-6:
            self._distance, self._speed, self.phase, self._dwell = total, 0., "SETTLE", 0.
            self._acceleration = 0.
            return
        acceleration = cfg["acceleration"]
        cap = min(cfg["translate_speed"],
                  math.sqrt(cfg["approach_speed"] ** 2
                            + 2. * acceleration * max(0., remaining - cfg["slow_distance"])),
                  max(math.sqrt(2. * acceleration * remaining),
                      min(self.MIN_REFERENCE_SPEED, cfg["approach_speed"])))
        if error > cfg["max_tracking_error"]:
            # 船落后太多时参考点原地等，不把误差越拉越大。
            self._speed = 0.
        else:
            self._speed = min(self._speed + acceleration * step, cap)
        travel = self._speed * step
        if travel >= remaining:
            self._distance, self._speed, self.phase, self._dwell = total, 0., "SETTLE", 0.
        else:
            self._distance += travel
        # 参考点的加速度供横向惯性前馈使用；参考点原地等船或到终点时的速度突变不算，按规划加速度限幅。
        self._acceleration = _clip((self._speed - previous) / step, acceleration)

    # state 为最新实测状态，target 为 TranslationTarget，dt 为节点控制周期（秒），只用于变化率限幅。
    def compute(self, state, target, dt):
        """Return the normalized command; GOAL_REACHED once settled at the end."""
        try:
            heading = float(target.heading)
            valid = (self.lateral is not None and state.is_finite() and math.isfinite(heading)
                     and math.isfinite(float(dt)) and float(dt) > 0)
        except (TypeError, ValueError, AttributeError):
            valid = False
        if not valid:
            self.reset()
            return ControlCommand(status=AlgorithmStatus.INVALID_INPUT,
                                  message="Invalid translation control input")
        try:
            cfg = self.config
            stamp = float(state.stamp)
            step = cfg["sample_time"]
            if self.last_stamp is not None:
                elapsed = stamp - self.last_stamp
                if elapsed < 0:
                    raise ValueError("measurement timestamp moved backwards")
                if elapsed == 0 and self._result is not None:
                    return self._result
                if elapsed > cfg["max_sample_gap"] + 1e-9:
                    self._reset_loops()
                    self._dwell = 0.
                elif elapsed > 0:
                    step = elapsed
            if self._replaced:
                # 上一拍的输出被安全层换掉了，内环积分对应的不是实际推力。
                self.speed_loop.integral_speed = 0.
                self.heading_loop.integral_heading = 0.
                self.lateral.core.integral_lateral = 0.
                self._replaced = False
            heading_error = wrap_angle(heading - state.psi)
            if self._polyline is None:
                self._latch(state, target, heading_error)
            point, direction = self._reference(self._distance)
            error = math.hypot(point[0] - state.x, point[1] - state.y)
            speed = math.hypot(state.u, state.v)
            if self.phase == "ALIGN":
                aligned = (abs(heading_error) <= math.radians(cfg["align_tolerance_deg"])
                           and abs(state.r) <= cfg["align_yaw_rate"])
                self._dwell = self._dwell + step if aligned else 0.
                if self._dwell >= cfg["align_time"]:
                    self.phase, self._dwell = "MOVE", 0.
            if self.phase == "MOVE":
                self._advance(error, step)
                point, direction = self._reference(self._distance)
                error = math.hypot(point[0] - state.x, point[1] - state.y)
            if self.phase == "SETTLE":
                settled = (error <= cfg["position_tolerance"]
                           and abs(heading_error) <= math.radians(cfg["heading_tolerance_deg"])
                           and speed <= cfg["settle_speed"] and abs(state.r) <= cfg["settle_yaw_rate"])
                # 参考点已停在终点，不再有惯性前馈。
                self._acceleration = 0.
                self._dwell = self._dwell + step if settled else 0.
                if self._dwell >= cfg["settle_time"]:
                    self.last_stamp = stamp
                    self._result = ControlCommand(status=AlgorithmStatus.GOAL_REACHED, message="DONE")
                    return self._result
            # 参考点速度和位置偏差都换到船体系：x 指向船艏，y 指向左舷。
            c, s = math.cos(state.psi), math.sin(state.psi)
            velocity = direction * self._speed
            surge_reference = c * velocity[0] + s * velocity[1]
            sway_reference = -s * velocity[0] + c * velocity[1]
            dx, dy = point[0] - state.x, point[1] - state.y
            surge_error = c * dx + s * dy
            desired_surge = surge_reference + _clip(cfg["position_speed_gain"] * surge_error,
                                                    cfg["max_correction_speed"])
            surge = self.speed_loop.compute(heading, state.psi, desired_surge, state.u, step)
            # 纵向同横向：船体阻尼和参考点加减速所需的力由前馈补上，速度环只管剩下的偏差。没有前馈时积分要攒出
            # 几十牛去顶阻尼，参考点停在终点后这股积分把船推过头，再靠退积分慢慢挪回来（斜向离泊实测要停稳约 70 秒）。
            surge -= self.model.x_u * surge_reference + self.model.x_u_u * abs(surge_reference) * surge_reference
            surge += ((self.model.mass + self.model.x_dot_u) * self._acceleration
                      * (c * direction[0] + s * direction[1]))
            surge = min(max(surge, cfg["force_min"]), cfg["force_max"])
            yaw = self.heading_loop.compute(heading, state.psi, desired_surge, state.u, step,
                                            measurement_stamp=stamp)
            # 横向环对移动参考点做比例加微分；船体阻尼和参考点加减速所需的力由前馈补上，不靠位置偏差去顶，
            # 否则减速贴岸时船要先冲到参考点前面才得到反向力。
            sway = self.lateral.compute(state, RoutePoint(float(point[0]), float(point[1]))) * self.max_lateral
            sway -= self.model.y_v * sway_reference + self.model.y_v_v * abs(sway_reference) * sway_reference
            sway += ((self.model.mass + self.model.y_dot_v) * self._acceleration
                     * (-s * direction[0] + c * direction[1]))
            sway = min(max(sway, cfg["lateral_force_min"]), cfg["lateral_force_max"])
            requested = allocate_force(surge, yaw, self.model, cfg["command_limit"])
            delta = cfg["command_slew_rate"] * float(dt)
            result = ControlCommand(
                self._last.left + _clip(requested.left - self._last.left, delta),
                self._last.right + _clip(requested.right - self._last.right, delta),
                self._last.lateral + _clip(_clip(sway / self.max_lateral, 1.) - self._last.lateral, delta),
                message=self.phase)
            if not result.is_valid():
                raise ValueError("translation controller produced an invalid command")
            self._last, self._result, self.last_stamp = result, result, stamp
            return result
        # 内环已被部分更新后出错时整体复位并回零，下一有效观测从首拍重新开始。
        except Exception as error:
            self.reset()
            return ControlCommand(status=AlgorithmStatus.INVALID_INPUT, message=str(error))
