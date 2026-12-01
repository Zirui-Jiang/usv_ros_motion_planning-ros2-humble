# 统一项目 YAML 与 ROS 参数快照：展开层级、处理兼容别名、验证物理约束并限制在线可改项。
"""Project YAML compatibility and validated ROS parameter snapshots."""
from copy import deepcopy
from dataclasses import asdict
import math
from pathlib import Path
import yaml
from collision_avoidance.config import DEFAULTS as AVOIDANCE_DEFAULTS, AvoidanceConfig
from common.models import USVModel
from controller.controller import validate_goal_distance_tolerance
from controller.lateral_thrust import LateralThrust
from controller.thruster_output import ThrusterOutput
from controller.translation_controller import TranslationController

C = "usv_simulation.controller."
T = "usv_simulation.trajectory_planner."

DEFAULTS = {
    "planner_name": "astar", "obstacle_factor": 0.25,
    "path_planner.outline_map": True, "path_planner.enable_resample": True,
    "path_planner.enable_shortcut": True,
    "path_planner.resample_ratio": 0.5, "path_planner.convert_offset": 0.0,
    "path_planner.default_tolerance": 0.0, "path_planner.expand_zone": True,
    "path_planner.show_safety_corridor": False,
    "path_planner.minimum_turning_radius": 4.0,
    "path_planner.turning_radius_multipliers": [1.0],
    "path_planner.angle_bins": 72,
    "path_planner.heuristic_weight": 1.2,
    "path_planner.reuse_max_deviation": 2.0,
    "path_planner.reuse_max_heading_error": math.pi / 3.,
    "path_planner.reuse_search_distance": 10.0,
    "path_planner.motion_step": 1.0, "path_planner.collision_step": 0.2,
    "path_planner.analytic_expansion_max_length": 20.0,
    "path_planner.non_straight_penalty": 1.05, "path_planner.change_penalty": 0.2,
    "path_planner.cost_penalty": 0.0, "path_planner.footprint_padding": 0.0,
    "navigation.planning_frequency": 5.0,
    "navigation.state_timeout": 0.5,
    "navigation.map_timeout": 1.5, "navigation.trajectory_timeout": 1.0,
    "navigation.planning_timeout": 1.0, "navigation.max_expansions": 500000,
    # 地图外目标的出口点距代价地图边缘的内缩距离，米；实际取值不小于一格、不大于地图短边的四分之一。
    "navigation.planning_window_margin": 10.0,
    # 已知地图话题（远距离规划第二阶段，nav_msgs/OccupancyGrid）；留空不订阅，窗口外按第一阶段走直线。
    "navigation.chart_topic": "",
    # 由已知地图降采样出的粗格大小，米；粗格图上离不可通行区保持船体半对角线加本项的距离，米。
    "navigation.guide_resolution": 5.0, "navigation.guide_clearance": 5.0,
    "navigation.costmap_topic": "costmap_raw",
    "navigation.footprint_length": 2.2, "navigation.footprint_width": 1.2,
    # 离泊下发时允许船位偏离泊位点的最大距离，米；超过则拒绝，避免从别处按泊位的平移路线走。
    "navigation.translation_start_tolerance": 1.0,
    # 靠泊任务中，船进入泊前点周围这个距离（米）以内时请求感知把代价地图切到靠泊用的细格；须小于细格窗口边长的一半。
    "navigation.berth_costmap_switch_distance": 40.0,
    # 允许开始平移的最粗代价地图分辨率，米/格；地图比它粗时在 PREPARE 阶段等待。
    "navigation.translation_max_resolution": 0.25,
    # PREPARE 阶段等细代价地图和船舶状态的最长时间，秒；超时任务以 BERTH_FAILED 结束。
    "navigation.berth_map_timeout": 15.0,
    # 绕圆值守、随漂值守（NavigateRoute 的 guard_mode 1、2）：请求不给半径时用的绕圆半径或随漂允许半径，米；
    # 绕圆航点的弧长间距，米；绕圆航点的到达半径，米（比普通航点宽，船贴着圆走时不必逐点压进 1.5 米）；绕圆方向。
    "navigation.guard_radius": 20.0,
    "navigation.guard_orbit_spacing": 10.0,
    "navigation.guard_orbit_waypoint_radius": 3.0,
    "navigation.guard_orbit_clockwise": True,
    # 目标跟踪（TrackTarget 服务，0221）：航速调节的时间常数，秒（阵位在前方每远 1 米，航速比目标多 1/时间常数 米每秒）；
    # 跟踪时的最低航速、航速上限，米/秒（上限为 0 表示用船模的最高航速）。
    "navigation.track_time_constant": 8.0,
    "navigation.track_min_speed": 0.5,
    "navigation.track_max_speed": 0.0,
    # 实船航速上限，米/秒：任务给的航速（单目标、航路各点、值守回位、跟踪、时间航渡）超过它时一律压到它，0 表示不限。
    "navigation.speed_cap": 0.0,
    # 引导点在船前方的距离：不小于 track_lead_min 米，也不小于 track_lead_time 秒的航程。
    "navigation.track_lead_time": 6.0,
    "navigation.track_lead_min": 15.0,
    # 目标静止时船离阵位不超过这么多米算在位（零推力等着），漂出去再开回来；须大于航控的到点距离容差。
    "navigation.track_hold_radius": 5.0,
    # 被跟踪的目标这么多秒没出现在目标列表里，任务以 TARGET_LOST 结束。
    "navigation.track_lost_timeout": 10.0,
    # 跟踪距离至少为两船外接圆半径之和再加这么多米，更近的请求拒绝。
    "navigation.track_clearance": 5.0,
    # 目标船头方向（对地航向）的平滑时间常数，秒。
    "navigation.track_direction_time": 3.0,
    # 目标跟踪的结束条件：目标停着、本船在阵位上，连续满这么多秒，任务正常结束；0 表示不因此结束。
    "navigation.track_finish_hold_time": 30.0,
    C + "control_frequency": 10.0, C + "controller_name": "pid",
    C + "pid_controller.goal_distance_tolerance": 1.5,
    # 0332 主动刹停的“已停船”判定：航速、转艏角速度（弧度/秒）都不超过这两个值并持续 1 秒。
    C + "active_braking.speed_tolerance": .05,
    C + "active_braking.yaw_rate_tolerance": .02,
    C + "pid_controller.goal_speed_tolerance": 0.25,
    C + "pid_controller.lookahead_time": 2.6,
    C + "pid_controller.k_p_speed": 2.0, C + "pid_controller.k_i_speed": 0.5,
    C + "pid_controller.k_d_speed": 0.0, C + "pid_controller.k_p_course": 2.0,
    C + "pid_controller.k_i_course": 0.0, C + "pid_controller.k_d_course": 0.0,
    C + "lqr_controller.goal_distance_tolerance": 1.0,
    C + "lqr_controller.goal_speed_tolerance": 0.25,
    C + "lqr_controller.lookahead_time": 2.0,
    C + "lqr_controller.discrete_dt": 0.1,
    C + "lqr_controller.solve_eps": 0.1,
    C + "lqr_controller.max_iterations": 5000,
    C + "lqr_controller.solve_timeout": 0.08,
    C + "lqr_controller.Q_matrix_diag": [1., 1., 100., 10., 10., 10.],
    C + "lqr_controller.R_matrix_diag": [20., 20.],
    C + "adrc_controller.goal_distance_tolerance": 1.5,
    C + "adrc_controller.goal_speed_tolerance": 0.25,
    C + "adrc_controller.lookahead_time": 2.6,
    C + "adrc_controller.command_limit": 1.0,
    C + "adrc_controller.sample_time": 0.1,
    C + "adrc_controller.max_sample_gap": 0.5,
    C + "adrc_controller.k_p_speed": 8.0,
    C + "adrc_controller.k_i_speed": 0.8,
    C + "adrc_controller.force_min": -8.0,
    C + "adrc_controller.force_max": 8.0,
    C + "adrc_controller.speed_integral_min": -8.0,
    C + "adrc_controller.speed_integral_max": 8.0,
    C + "adrc_controller.k_p_heading": 1.5,
    C + "adrc_controller.k_d_heading": 0.5,
    C + "adrc_controller.k_i_heading": 0.03,
    C + "adrc_controller.moment_min": -10.0,
    C + "adrc_controller.moment_max": 10.0,
    C + "adrc_controller.heading_integral_min": -0.25,
    C + "adrc_controller.heading_integral_max": 0.25,
    C + "adrc_controller.error_reset_deg": 20.0,
    C + "adrc_controller.acceleration_gain": 0.0,
    C + "adrc_controller.filter_window_length": 10,
    C + "adrc_controller.filter_history_length": 50,
    C + "station_adrc_controller.position_tolerance": .5,
    C + "station_adrc_controller.heading_tolerance_deg": 5.,
    C + "station_adrc_controller.position_speed_gain": .5,
    C + "station_adrc_controller.recover_speed": .3,
    C + "station_adrc_controller.recover_speed_tolerance": .04,
    C + "station_adrc_controller.alignment_time": 1.,
    C + "station_adrc_controller.alignment_yaw_rate": .02,
    C + "station_adrc_controller.free_heading_yaw_damping": 10.,
    C + "station_adrc_controller.k_p_speed": 30.,
    C + "station_adrc_controller.k_i_speed": .8,
    C + "station_adrc_controller.force_min": -20.,
    C + "station_adrc_controller.force_max": 20.,
    C + "station_adrc_controller.speed_integral_min": -8.,
    C + "station_adrc_controller.speed_integral_max": 8.,
    C + "station_adrc_controller.k_p_heading": 12.,
    C + "station_adrc_controller.k_d_heading": 10.,
    C + "station_adrc_controller.k_i_heading": .03,
    C + "station_adrc_controller.moment_min": -8.,
    C + "station_adrc_controller.moment_max": 8.,
    C + "station_adrc_controller.heading_integral_min": -.25,
    C + "station_adrc_controller.heading_integral_max": .25,
    C + "station_adrc_controller.sample_time": .1,
    C + "station_adrc_controller.max_sample_gap": .5,
    C + "station_adrc_controller.error_reset_deg": 20.,
    C + "station_adrc_controller.acceleration_gain": 0.,
    C + "station_adrc_controller.filter_window_length": 10,
    C + "station_adrc_controller.filter_history_length": 50,
    C + "station_adrc_controller.command_limit": .4,
    C + "station_adrc_controller.command_slew_rate": .6,
    # 0924 推力分配器：水密度 kg/m³、桨径 m、推力系数，左右桨转速上下限 rpm。
    C + "thrust_allocator.water_density": 1000.0,
    C + "thrust_allocator.propeller_diameter": 0.259,
    C + "thrust_allocator.thrust_coefficient": 0.5,
    C + "thrust_allocator.left_rpm_min": -5000.0,
    C + "thrust_allocator.left_rpm_max": 5000.0,
    C + "thrust_allocator.right_rpm_min": -5000.0,
    C + "thrust_allocator.right_rpm_max": 5000.0,
    # 全回转桨偏离船艏方向的最大桨角，弧度；只有 Azimuth 船型使用。
    C + "thrust_allocator.max_deflection": 0.7853981633974483,
    # 0924 横向控制器：默认关闭；数值默认沿用交付代码，距离米、力牛顿、时间秒。
    C + "lateral_controller.enabled": False,
    C + "lateral_controller.sample_time": 0.1,
    C + "lateral_controller.max_sample_gap": 0.5,
    C + "lateral_controller.k_p_lateral": 4.0,
    C + "lateral_controller.k_d_lateral": 1.2,
    C + "lateral_controller.k_i_lateral": 0.1,
    C + "lateral_controller.force_min": -6.0,
    C + "lateral_controller.force_max": 6.0,
    C + "lateral_controller.integral_min": -2.0,
    C + "lateral_controller.integral_max": 2.0,
    C + "lateral_controller.distance_deadband": 0.02,
    C + "lateral_controller.velocity_deadband": 0.02,
    C + "lateral_controller.error_reset_distance": 1.0,
    T + "planner_name": "los",
    T + "los.trajectory_time_interval": 0.5, T + "los.trajectory_time": 20.0,
    T + "los.switch_dist": 5.0, T + "los.goal_tolerance": 1.0,
    T + "los.lookahead_distance": 1.0, T + "los.yaw_rate_max": 0.3,
    T + "los.kp_yaw": 1.0,
    # 航路模式回航线的最大切入角，度；0 为不回航线（每拍从船位直连下一个航点）。
    T + "los.route_intercept_angle_deg": 25.0,
}
DEFAULTS.update({"dynamics." + k: v for k, v in asdict(USVModel()).items()})
# 矢量平移控制器（靠离泊）：键和默认值取自控制器自身，内环默认沿用交付代码，船型专用值写在船模的控制 YAML 里。
DEFAULTS.update({C + "translation_controller." + k: v for k, v in TranslationController.DEFAULTS.items()})
# 动态目标避碰（决策规划进程使用）：键和默认值取自避碰算法包，YAML 写在 common_planner_params.yaml 的 collision_avoidance 段。
AVOIDANCE_PREFIX = "collision_avoidance."
DEFAULTS.update({AVOIDANCE_PREFIX + k: v for k, v in AVOIDANCE_DEFAULTS.items()})
# 允许在线改动的是 PID 六个增益与 LOS 四个导引参数；模型、频率、容差等保持启动时值。
HOT_PARAMETERS = frozenset(
    C + "pid_controller." + k for k in
    ("k_p_speed", "k_i_speed", "k_d_speed", "k_p_course", "k_i_course", "k_d_course")
) | frozenset(T + "los." + k for k in
              ("lookahead_distance", "switch_dist", "kp_yaw", "yaw_rate_max"))
# 可以留空的字符串参数：空串表示关闭该功能。其余字符串参数（话题名、算法名等）都不能为空。
OPTIONAL_STRINGS = frozenset({"navigation.chart_topic"})


# 合并显式参数时若同名值不一致立即报错，避免后载入配置悄悄覆盖前者。
def merge_explicit(target, source):
    for key, value in source.items():
        if key in target and target[key] != value:
            raise ValueError(f"Conflicting configuration sources for {key}")
        target[key] = value
    return target


# 把嵌套映射转成点分隔参数键，同时校验键类型与重复参数。
def flatten(mapping, prefix=""):
    if not isinstance(mapping, dict):
        raise ValueError("YAML root must be a mapping")
    result = {}
    for key, value in mapping.items():
        if not isinstance(key, str):
            raise ValueError("Configuration keys must be strings")
        name = f"{prefix}.{key}" if prefix else key
        if isinstance(value, dict):
            merge_explicit(result, flatten(value, name))
        else:
            if name in result:
                raise ValueError(f"Duplicate parameter {name}")
            result[name] = value
    return result


# 统一历史拼写别名，LQR 整数列表转双精度数组，满足 ROS 参数声明类型。
def normalize_parameters(values):
    result = deepcopy(values)
    for canonical, aliases in (
        (C + "control_frequency", (C + "control_frequncy", C + "controller_frequncy")),
        ("obstacle_factor", ("path_planner.obstacle_factor",)),
    ):
        present = [(key, result[key]) for key in (canonical, *aliases) if key in result]
        if present:
            if any(value != present[0][1] for _, value in present):
                raise ValueError(f"Conflicting aliases for {canonical}: {present}")
            for key, _ in present:
                result.pop(key)
            result[canonical] = present[0][1]
    # Original LQR YAML uses integer lists, whereas ROS declares double arrays.
    for key in (C + "lqr_controller.Q_matrix_diag", C + "lqr_controller.R_matrix_diag",
                "path_planner.turning_radius_multipliers",
                *(AVOIDANCE_PREFIX + k for k, v in AVOIDANCE_DEFAULTS.items() if isinstance(v, list))):
        if key in result:
            value = result[key]
            if not isinstance(value, list) or any(type(v) not in (int, float) for v in value):
                raise ValueError(f"{key} must be a numeric array")
            result[key] = [float(v) for v in value]
    return result


# 检查类型、有限性、枚举、正负范围、轨迹时间关系和 Q/R 维度，再验证船舶模型。
def validate_parameters(values):
    for key, default in DEFAULTS.items():
        value = values[key]
        if isinstance(default, bool):
            valid = type(value) is bool
        elif isinstance(default, str):
            valid = isinstance(value, str) and (bool(value) or key in OPTIONAL_STRINGS)
        elif isinstance(default, int):
            valid = type(value) is int and value > 0
        elif isinstance(default, float):
            valid = type(value) in (int, float) and math.isfinite(value)
        else:
            valid = isinstance(value, list) and all(type(v) in (int, float) and math.isfinite(v) for v in value)
        if not valid:
            raise ValueError(f"Invalid type or nonfinite parameter: {key}={value!r}")
    for name in ("pid", "lqr", "adrc"):
        key = C + name + "_controller.goal_distance_tolerance"
        validate_goal_distance_tolerance(values[key], key)
    if values["planner_name"] not in ("astar", "dijkstra", "gbfs", "hybrid_astar"):
        raise ValueError("Only astar, dijkstra, gbfs and hybrid_astar are implemented")
    if values[C + "controller_name"] not in ("pid", "lqr", "adrc") or values[T + "planner_name"] != "los":
        raise ValueError("Only PID/LQR/ADRC controllers and LOS trajectory planner are implemented")
    if not 0 < values["obstacle_factor"] <= 1:
        raise ValueError("obstacle_factor must be in (0,1]")
    if values["path_planner.angle_bins"] < 8:
        raise ValueError("path_planner.angle_bins must be an integer >= 8")
    if values["path_planner.non_straight_penalty"] < 1:
        raise ValueError("path_planner.non_straight_penalty must be >= 1")
    if values["path_planner.heuristic_weight"] < 1:
        raise ValueError("path_planner.heuristic_weight must be >= 1")
    multipliers = values["path_planner.turning_radius_multipliers"]
    if (not isinstance(multipliers, list) or not multipliers
            or any(type(v) not in (int, float) or not math.isfinite(v) or v < 1 for v in multipliers)):
        raise ValueError("path_planner.turning_radius_multipliers must be a nonempty list of finite numbers >= 1")
    if not 0 < values["path_planner.reuse_max_heading_error"] <= math.pi:
        raise ValueError("path_planner.reuse_max_heading_error must be in (0, pi]")
    nonnegative = {k for k in HOT_PARAMETERS if ".k_" in k}
    nonnegative |= {"path_planner." + k for k in
                    ("change_penalty", "cost_penalty", "footprint_padding")}
    positive = {k for k in DEFAULTS if k.startswith("navigation.") and isinstance(DEFAULTS[k], float)}
    positive |= {"path_planner." + k for k in
                 ("minimum_turning_radius", "motion_step", "collision_step", "analytic_expansion_max_length",
                  "reuse_max_deviation", "reuse_search_distance")}
    positive |= {k for k in DEFAULTS if k.endswith(("tolerance", "control_frequency", "resample_ratio"))}
    nonnegative |= {k for k in DEFAULTS if k.endswith("lookahead_time")}
    positive.discard("path_planner.default_tolerance")
    # 跟踪航速上限为 0 表示用船模的最高航速。
    positive.discard("navigation.track_max_speed")
    nonnegative.add("navigation.track_max_speed")
    # 航速上限为 0 表示不限。
    positive.discard("navigation.speed_cap")
    nonnegative.add("navigation.speed_cap")
    positive.discard("navigation.track_finish_hold_time")
    nonnegative.add("navigation.track_finish_hold_time")
    positive |= {T + "los." + k for k in ("trajectory_time_interval", "trajectory_time", "switch_dist", "goal_tolerance", "lookahead_distance", "yaw_rate_max")}
    positive |= {C + "lqr_controller." + k for k in ("discrete_dt", "solve_eps", "solve_timeout")}
    positive.add(T + "los.kp_yaw")
    if any(values[k] < 0 for k in nonnegative) or any(values[k] <= 0 for k in positive):
        raise ValueError("Gains must be nonnegative; frequencies, times and geometric limits must be positive")
    if values[T + "los.trajectory_time"] < values[T + "los.trajectory_time_interval"]:
        raise ValueError("Trajectory horizon must cover at least one output interval")
    if not 0. <= values[T + "los.route_intercept_angle_deg"] < 90.:
        raise ValueError("Route intercept angle must be within [0, 90) degrees")
    for suffix, length, strictly_positive in (("Q_matrix_diag", 6, False), ("R_matrix_diag", 2, True)):
        matrix = values[C + "lqr_controller." + suffix]
        if len(matrix) != length or any(v < 0 or (strictly_positive and v == 0) for v in matrix):
            raise ValueError(f"Invalid {suffix}")
    adrc = C + "adrc_controller."
    if values[adrc + "sample_time"] <= 0 or values[adrc + "max_sample_gap"] <= 0:
        raise ValueError("ADRC sample_time and max_sample_gap must be positive")
    if values[C + "controller_name"] == "adrc" and not math.isclose(
            values[adrc + "sample_time"], 1.0 / values[C + "control_frequency"],
            rel_tol=1e-9, abs_tol=1e-12):
        raise ValueError("ADRC sample_time must equal the reciprocal of control_frequency")
    if not 0 < values[adrc + "command_limit"] <= 1:
        raise ValueError("ADRC command_limit must be in (0,1]")
    for suffix in ("k_p_speed", "k_i_speed", "k_p_heading", "k_d_heading",
                   "k_i_heading", "acceleration_gain"):
        if values[adrc + suffix] < 0:
            raise ValueError(f"ADRC {suffix} must be nonnegative")
    if not 0 < values[adrc + "error_reset_deg"] <= 180:
        raise ValueError("ADRC error_reset_deg must be in (0,180]")
    for prefix in ("force", "speed_integral", "moment", "heading_integral"):
        lower, upper = values[adrc + prefix + "_min"], values[adrc + prefix + "_max"]
        if lower > 0 or upper < 0 or lower >= upper:
            raise ValueError(f"ADRC {prefix} range must be ordered and contain zero")
    window = values[adrc + "filter_window_length"]
    history = values[adrc + "filter_history_length"]
    if window < 2 or history < window:
        raise ValueError("ADRC filter history must be at least the window length, and window must be >= 2")
    station = C + "station_adrc_controller."
    if not math.isclose(values[station + "sample_time"], 1.0 / values[C + "control_frequency"],
                        rel_tol=1e-9, abs_tol=1e-12):
        raise ValueError("station ADRC sample_time must equal the reciprocal of control_frequency")
    if not 0 < values[station + "command_limit"] <= 1 or values[station + "command_slew_rate"] <= 0:
        raise ValueError("Invalid station ADRC command envelope")
    for key in ("position_tolerance", "heading_tolerance_deg", "recover_speed",
                "recover_speed_tolerance", "alignment_time", "max_sample_gap"):
        if values[station + key] <= 0:
            raise ValueError(f"station ADRC {key} must be positive")
    if values[station + "heading_tolerance_deg"] > 180:
        raise ValueError("station ADRC heading_tolerance_deg must be in (0,180]")
    if values[station + "position_speed_gain"] < 0 or values[station + "alignment_yaw_rate"] < 0 \
            or values[station + "free_heading_yaw_damping"] < 0:
        raise ValueError("station ADRC outer-loop gains must be nonnegative")
    for suffix in ("k_p_speed", "k_i_speed", "k_p_heading", "k_d_heading",
                   "k_i_heading", "acceleration_gain"):
        if values[station + suffix] < 0:
            raise ValueError(f"station ADRC {suffix} must be nonnegative")
    for prefix in ("force", "speed_integral", "moment", "heading_integral"):
        lower, upper = values[station + prefix + "_min"], values[station + prefix + "_max"]
        if lower > 0 or upper < 0 or lower >= upper:
            raise ValueError(f"station ADRC {prefix} range must be ordered and contain zero")
    if not 0 < values[station + "error_reset_deg"] <= 180:
        raise ValueError("station ADRC error_reset_deg must be in (0,180]")
    window = values[station + "filter_window_length"]
    history = values[station + "filter_history_length"]
    if window < 2 or history < window or int(window) != window or int(history) != history:
        raise ValueError("station ADRC filter history must be at least the window length, and window must be >= 2")
    model = USVModel.from_mapping(section(values, "dynamics."))
    # 推力分配参数与船模一起校验：转速上下限须允许正反转，且能达到单桨最大推力。
    ThrusterOutput(model, section(values, C + "thrust_allocator."))
    # 横向环同样随船模校验：启用时船模须能产生横向力，横向力限幅含零且不超过 max_lateral_force。
    LateralThrust(model, section(values, C + "lateral_controller."))
    # 矢量平移控制器也随船模校验：内环配置、速度上限和推力包络；没有横向力的船模只校验配置本身。
    # 它的 sample_time 只是首拍和观测中断后的默认步长，实际步长取相邻观测时间戳之差，所以不要求等于控制周期。
    TranslationController(model, section(values, C + "translation_controller."))
    # 避碰参数的取值范围（距离、时间为正，硬净距小于期望净距，候选集合不过大等）。
    AvoidanceConfig.from_mapping(section(values, AVOIDANCE_PREFIX))
    return values


# 标准化输入后覆盖默认值并完整验证，最终按默认类型保持 ROS double 参数一致。
def resolve_parameters(values):
    values = normalize_parameters(values)
    unknown = set(values) - set(DEFAULTS)
    if unknown:
        raise ValueError(f"Unsupported navigation parameters: {sorted(unknown)}")
    result = deepcopy(DEFAULTS)
    result.update(values)
    validate_parameters(result)
    # ROS doubles must remain doubles even when project YAML used an integer.
    return {k: float(v) if isinstance(DEFAULTS[k], float) else v for k, v in result.items()}


# 按前缀选参数并剥离前缀，得到单个纯算法可直接消费的配置。
def section(values, prefix):
    return {k[len(prefix):]: v for k, v in values.items() if k.startswith(prefix)}


# 使用禁止重复键的安全 YAML 加载器；ROS 导出快照不接受为项目原始配置。
def load_yaml(path):
    class UniqueKeyLoader(yaml.SafeLoader):
        pass

    def unique_mapping(loader, node, deep=False):
        mapping = {}
        for key_node, value_node in node.value:
            key = loader.construct_object(key_node, deep=deep)
            if key in mapping:
                raise ValueError(f"Duplicate YAML key {key!r} in {path}")
            mapping[key] = loader.construct_object(value_node, deep=deep)
        return mapping

    UniqueKeyLoader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, unique_mapping)
    with Path(path).open(encoding="utf-8") as stream:
        result = yaml.load(stream, Loader=UniqueKeyLoader)
    if not isinstance(result, dict):
        raise ValueError(f"Expected project YAML mapping: {path}")
    if any(isinstance(v, dict) and "ros__parameters" in v for v in result.values()):
        raise ValueError("ROS parameter dumps are snapshots, not project configuration files")
    return result


# 按动力学、控制、轨迹、路径配置的约定层级合并，再形成完整有效参数快照。
def load_project_parameters(dynamics_path, controller_path, trajectory_path, planner_path):
    values = flatten(load_yaml(dynamics_path))
    for path in (controller_path, trajectory_path):
        merge_explicit(values, flatten(load_yaml(path), "usv_simulation"))
    merge_explicit(values, flatten(load_yaml(planner_path)))
    return resolve_parameters(values)


# 只接受既有热参数键，先验证整个候选配置再返回，其他改动要求重启。
def validate_update(current, changes):
    forbidden = set(changes) - HOT_PARAMETERS
    if forbidden:
        raise ValueError(f"Restart required for: {sorted(forbidden)}")
    candidate = dict(current, **changes)
    validate_parameters(candidate)
    return candidate
