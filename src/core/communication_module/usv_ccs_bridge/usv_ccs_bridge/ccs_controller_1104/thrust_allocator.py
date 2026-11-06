"""Twin full-rotatable thruster allocator for the CN control interface.

Inputs:
    desired_surge_force: surge force in N, positive forward.
    desired_yaw_moment: yaw moment in N*m, positive counter-clockwise.
    mode: 0 = lateral disabled, 1 = lateral enabled.
    desired_lateral_force: lateral force in N, positive to the right.
    dt: optional time step.

Outputs:
    left_angle_percent, left_rpm, right_angle_percent, right_rpm

When mode == 0, thruster angles are used to generate yaw moment via vectored
thrust, mixed with differential rpm if the required moment exceeds the capacity
of the rudder angles.
When mode == 1, thruster angles are solved to produce pure lateral force.
"""

import math


def _saturate(value, lower, upper):
    return min(max(float(value), float(lower)), float(upper))


def _wrap_angle(angle):
    return math.atan2(math.sin(float(angle)), math.cos(float(angle)))


class ThrustAllocator:
    """Allocate surge force, lateral force and yaw moment to two full-rotatable
    thrusters.

    Force inputs are in newtons, yaw moment in N*m. Angle outputs are
    percentages in [-100, 100]. Positive rpm means the propeller produces
    positive thrust along its own angle direction.
    """

    DEFAULTS = {
        "water_density": 1000.0,
        "propeller_diameter": 1.0,      # Updated to 1.0m
        "propeller_spacing": 1.6,       # Updated to 1.6m based on blueprint
        "thrust_coefficient": 0.5,
        "left_rpm_min": -2300.0,
        "left_rpm_max": 2300.0,
        "right_rpm_min": -2300.0,
        "right_rpm_max": 2300.0,
        "force_deadband": 1.0e-9,
        "angle_min": -math.pi / 4.0,    # -45 deg
        "angle_max": math.pi / 4.0,     # +45 deg
        "angle_rate_limit": 0.0,        # rad/s
    }

    def __init__(self, config=None):
        self.config = dict(self.DEFAULTS)
        self.update_config(config or {})
        self.reset()

    def update_config(self, config):
        candidate = {**self.config, **dict(config or {})}
        unknown = set(candidate) - set(self.DEFAULTS)
        if unknown:
            raise ValueError(f"Unknown thrust allocator config: {sorted(unknown)}")
        for key, value in candidate.items():
            value = float(value)
            if not math.isfinite(value):
                raise ValueError(f"{key} must be finite")
            candidate[key] = value
        if candidate["water_density"] <= 0.0:
            raise ValueError("water_density must be positive")
        if candidate["propeller_diameter"] <= 0.0:
            raise ValueError("propeller_diameter must be positive")
        if candidate["propeller_spacing"] <= 0.0:
            raise ValueError("propeller_spacing must be positive")
        if candidate["thrust_coefficient"] <= 0.0:
            raise ValueError("thrust_coefficient must be positive")
        if candidate["left_rpm_min"] >= candidate["left_rpm_max"]:
            raise ValueError("left_rpm_min must be smaller than left_rpm_max")
        if candidate["right_rpm_min"] >= candidate["right_rpm_max"]:
            raise ValueError("right_rpm_min must be smaller than right_rpm_max")
        if candidate["force_deadband"] < 0.0:
            raise ValueError("force_deadband must be nonnegative")
        if candidate["angle_min"] >= candidate["angle_max"]:
            raise ValueError("angle_min must be smaller than angle_max")
        if candidate["angle_rate_limit"] < 0.0:
            raise ValueError("angle_rate_limit must be nonnegative")
        self.config = candidate
        self._update_angle_mapping()

    def _update_angle_mapping(self):
        angle_min = self.config["angle_min"]
        angle_max = self.config["angle_max"]
        self.angle_center = 0.5 * (angle_min + angle_max)
        self.angle_half_range = 0.5 * (angle_max - angle_min)
        if self.angle_half_range <= 0.0:
            raise ValueError("angle range must be positive")

    def _angle_to_percent(self, angle):
        percent = 100.0 * (float(angle) - self.angle_center) / self.angle_half_range
        return _saturate(percent, -100.0, 100.0)

    def reset(self):
        self.left_force = 0.0
        self.right_force = 0.0
        self.left_angle = 0.0
        self.right_angle = 0.0
        self.left_angle_percent = 0.0
        self.right_angle_percent = 0.0
        self.leftrpm = 0.0
        self.rightrpm = 0.0

    def _force_to_rpm(self, force):
        cfg = self.config
        force = float(force)
        if abs(force) <= cfg["force_deadband"]:
            return 0.0
        denominator = (
            cfg["thrust_coefficient"]
            * cfg["water_density"]
            * cfg["propeller_diameter"] ** 4
        )
        revolutions_per_second = math.copysign(
            math.sqrt(abs(force) / denominator),
            force,
        )
        return 60.0 * revolutions_per_second

    def _rpm_to_force(self, rpm):
        cfg = self.config
        rpm = float(rpm)
        if abs(rpm) <= 1.0e-12:
            return 0.0
        revolutions_per_second = rpm / 60.0
        return (
            cfg["thrust_coefficient"]
            * cfg["water_density"]
            * cfg["propeller_diameter"] ** 4
            * math.copysign(revolutions_per_second ** 2, revolutions_per_second)
        )

    def _limit_angle(self, angle):
        cfg = self.config
        angle = _wrap_angle(angle)
        return _saturate(angle, cfg["angle_min"], cfg["angle_max"])

    def _rate_limit_angle(self, previous_angle, target_angle, dt):
        cfg = self.config
        if cfg["angle_rate_limit"] <= 0.0 or dt is None:
            return target_angle
        step = float(dt)
        if not math.isfinite(step) or step <= 0.0:
            return target_angle
        delta = _wrap_angle(target_angle - previous_angle)
        max_delta = cfg["angle_rate_limit"] * step
        return _wrap_angle(previous_angle + _saturate(delta, -max_delta, max_delta))

    def _allocate_fixed(self, surge_force, yaw_moment):
        """Mode == 0: Use vectored thrust for yaw, with differential fallback.

        To generate a yaw moment, both thrusters can steer in opposite directions
        (or the same direction, generating a lateral side-force). Here we use
        the standard "toe-in / toe-out" vectored thrust.
        """
        cfg = self.config
        spacing = cfg["propeller_spacing"]

        # 1. 基础纵向推力均分
        fx_left = 0.5 * surge_force
        fx_right = 0.5 * surge_force

        # 2. 计算纯靠舵角产生偏航所需的侧向力
        # Yaw Moment = (spacing / 2) * fy_left + (spacing / 2) * fy_right
        # 为了最小化侧向总力（不产生侧向平动），设定 fy_left = -fy_right
        # 此时 Yaw Moment = spacing * fy_left  =>  fy_left = yaw_moment / spacing
        fy_left = yaw_moment / spacing
        fy_right = -yaw_moment / spacing

        # 3. 估算所需舵角
        # 如果基础推力为 0，舵角无法产生作用，需退化为差动转向
        if abs(fx_left) > 1e-3:
            target_angle_left = math.atan2(fy_left, abs(fx_left))
            target_angle_right = math.atan2(fy_right, abs(fx_right))
        else:
            target_angle_left = 0.0
            target_angle_right = 0.0

        # 限幅（最大45度）
        target_angle_left = self._limit_angle(target_angle_left)
        target_angle_right = self._limit_angle(target_angle_right)

        # 4. 检查舵角是否达到极限，如果力矩不够，利用转速差补充
        # 舵角产生的实际力矩
        actual_fy_left = abs(fx_left) * math.tan(target_angle_left)
        actual_fy_right = abs(fx_right) * math.tan(target_angle_right)
        achieved_yaw = (spacing / 2) * (actual_fy_left - actual_fy_right)

        # 缺少的力矩通过转速差来补偿（差动转向）
        residual_yaw = yaw_moment - achieved_yaw
        fx_left -= residual_yaw / spacing
        fx_right += residual_yaw / spacing

        # 5. 计算实际推力大小与方向角
        left_force = math.hypot(fx_left, actual_fy_left)
        right_force = math.hypot(fx_right, actual_fy_right)

        # 如果是倒车（fx < 0），推力方向相反，角度需翻转 180 度（但受限于 ±45° 舵角，这里按正转处理，倒车靠反转水泵）
        # 为了简化，这里假设如果 fx < 0，实际旋转输出负的 rpm，角度取反。
        left_angle = target_angle_left if fx_left >= 0 else -target_angle_left
        right_angle = target_angle_right if fx_right >= 0 else -target_angle_right

        left_rpm = self._force_to_rpm(left_force)
        right_rpm = self._force_to_rpm(right_force)

        # 处理倒车物理方向：如果原本的 fx 是负的，rpm 取反，舵角取反
        if fx_left < 0:
            left_rpm = -left_rpm
            left_angle = -left_angle
        if fx_right < 0:
            right_rpm = -right_rpm
            right_angle = -right_angle

        left_rpm = _saturate(left_rpm, cfg["left_rpm_min"], cfg["left_rpm_max"])
        right_rpm = _saturate(right_rpm, cfg["right_rpm_min"], cfg["right_rpm_max"])

        return left_angle, left_rpm, right_angle, right_rpm

    def _allocate_rotatable(self, surge_force, lateral_force, yaw_moment):
        """Mode == 1: Full rotatable lateral movement (Not changed)."""
        spacing = self.config["propeller_spacing"]

        fx_left = 0.5 * surge_force + yaw_moment / spacing
        fx_right = 0.5 * surge_force - yaw_moment / spacing
        fy_left = 0.5 * lateral_force
        fy_right = 0.5 * lateral_force

        left_force = math.hypot(fx_left, fy_left)
        right_force = math.hypot(fx_right, fy_right)

        left_angle = self._limit_angle(math.atan2(fy_left, fx_left))
        right_angle = self._limit_angle(math.atan2(fy_right, fx_right))

        left_rpm = self._force_to_rpm(left_force)
        right_rpm = self._force_to_rpm(right_force)

        left_rpm = _saturate(
            left_rpm, self.config["left_rpm_min"], self.config["left_rpm_max"]
        )
        right_rpm = _saturate(
            right_rpm, self.config["right_rpm_min"], self.config["right_rpm_max"]
        )

        return left_angle, left_rpm, right_angle, right_rpm

    def compute(
        self,
        desired_surge_force,
        desired_yaw_moment,
        mode=0,
        desired_lateral_force=0.0,
        dt=None,
    ):
        surge_force = float(desired_surge_force)
        yaw_moment = float(desired_yaw_moment)
        lateral_force = float(desired_lateral_force)
        mode = int(mode)

        if mode not in (0, 1):
            raise ValueError("mode must be 0 or 1")
        if not math.isfinite(surge_force) or not math.isfinite(yaw_moment):
            raise ValueError("allocator inputs must be finite")
        if not math.isfinite(lateral_force):
            raise ValueError("lateral force must be finite")

        if mode == 0:
            left_angle, left_rpm, right_angle, right_rpm = self._allocate_fixed(
                surge_force, yaw_moment
            )
        else:
            left_angle, left_rpm, right_angle, right_rpm = self._allocate_rotatable(
                surge_force, lateral_force, yaw_moment
            )

        left_angle = self._rate_limit_angle(self.left_angle, left_angle, dt)
        right_angle = self._rate_limit_angle(self.right_angle, right_angle, dt)

        self.left_angle = float(left_angle)
        self.right_angle = float(right_angle)
        self.left_angle_percent = self._angle_to_percent(left_angle)
        self.right_angle_percent = self._angle_to_percent(right_angle)
        self.leftrpm = float(left_rpm)
        self.rightrpm = float(right_rpm)
        self.left_force = self._rpm_to_force(left_rpm)
        self.right_force = self._rpm_to_force(right_rpm)

        return (
            self.left_angle_percent,
            self.leftrpm,
            self.right_angle_percent,
            self.rightrpm,
        )


ThrustAllocatorUSV = ThrustAllocator