# 统一项目 YAML 与 ROS 参数快照：展开层级、处理兼容别名、验证物理约束并限制在线可改项。
"""Project YAML compatibility and validated ROS parameter snapshots."""
from copy import deepcopy
from dataclasses import asdict
import math
from pathlib import Path
import yaml
from collision_avoidance.config import DEFAULTS as AVOIDANCE_DEFAULTS, AvoidanceConfig
from common.models import USVModel

C = "usv_simulation.controller."
T = "usv_simulation.trajectory_planner."
# 终点判定半径的下限，米：LOS 路点的空间精度。
MIN_GOAL_DISTANCE_TOLERANCE_M = 1e-9

DEFAULTS = {
    "planner_name": "astar", "obstacle_factor": 0.25,
    "path_planner.outline_map": True, "path_planner.enable_resample": True,
    "path_planner.enable_shortcut": True,
    "path_planner.resample_ratio": 0.5, "path_planner.convert_offset": 0.0,
    "path_planner.default_tolerance": 0.0, "path_planner.expand_zone": True,
    "path_planner.show_safety_corridor": False,
    "navigation.planning_frequency": 5.0,
    "navigation.state_timeout": 0.5,
    "navigation.map_timeout": 1.5, "navigation.trajectory_timeout": 1.0,
    "navigation.planning_timeout": 1.0, "navigation.max_expansions": 500000,
    # 地图外目标的出口点距代价地图边缘的内缩距离，米；实际取值不小于一格、不大于地图短边的四分之一。
    "navigation.planning_window_margin": 10.0,
    "navigation.costmap_topic": "costmap_raw",
    "navigation.footprint_length": 2.2, "navigation.footprint_width": 1.2,
    # 执行端（CCS 适配节点）相关：决策定时周期 Hz；终点判定半径，米；航路轨迹的预瞄时间，秒。
    C + "control_frequency": 10.0,
    C + "goal_distance_tolerance": 1.5,
    C + "lookahead_time": 2.6,
    T + "planner_name": "los",
    T + "los.trajectory_time_interval": 0.5, T + "los.trajectory_time": 20.0,
    T + "los.switch_dist": 5.0, T + "los.goal_tolerance": 1.0,
    T + "los.lookahead_distance": 1.0, T + "los.yaw_rate_max": 0.3,
    T + "los.kp_yaw": 1.0,
    T + "los.slowdown_distance": 3.0,
    # 航路模式回航线的最大切入角，度；0 为不回航线（每拍从船位直连下一个航点）。
    T + "los.route_intercept_angle_deg": 25.0,
}
DEFAULTS.update({"dynamics." + k: v for k, v in asdict(USVModel()).items()})
# 动态目标避碰（决策规划进程使用）：键和默认值取自避碰算法包，YAML 写在 common_planner_params.yaml 的 collision_avoidance 段。
AVOIDANCE_PREFIX = "collision_avoidance."
DEFAULTS.update({AVOIDANCE_PREFIX + k: v for k, v in AVOIDANCE_DEFAULTS.items()})
# 允许在线改动的是 LOS 四个导引参数；模型、频率、容差等保持启动时值。
HOT_PARAMETERS = frozenset(T + "los." + k for k in
                           ("lookahead_distance", "switch_dist", "kp_yaw", "yaw_rate_max"))
# 可以留空的字符串参数：空串表示关闭该功能。其余字符串参数（话题名、算法名等）都不能为空。
OPTIONAL_STRINGS = frozenset()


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


# 统一历史拼写别名，避碰的整数列表转双精度数组，满足 ROS 参数声明类型。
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
    # YAML integer lists must become double arrays for ROS.
    for key in (AVOIDANCE_PREFIX + k for k, v in AVOIDANCE_DEFAULTS.items() if isinstance(v, list)):
        if key in result:
            value = result[key]
            if not isinstance(value, list) or any(type(v) not in (int, float) for v in value):
                raise ValueError(f"{key} must be a numeric array")
            result[key] = [float(v) for v in value]
    return result


# 检查类型、有限性、枚举、正负范围和轨迹时间关系，再验证船舶模型与避碰参数。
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
    if values[C + "goal_distance_tolerance"] <= MIN_GOAL_DISTANCE_TOLERANCE_M:
        raise ValueError(f"{C}goal_distance_tolerance must be greater than 1e-9 m (LOS waypoint spatial precision)")
    if values["planner_name"] not in ("astar", "dijkstra", "gbfs"):
        raise ValueError("Only astar, dijkstra and gbfs are implemented")
    if values[T + "planner_name"] != "los":
        raise ValueError("Only the LOS trajectory planner is implemented")
    if not 0 < values["obstacle_factor"] <= 1:
        raise ValueError("obstacle_factor must be in (0,1]")
    nonnegative = {k for k in DEFAULTS if k.endswith("lookahead_time")}
    positive = {k for k in DEFAULTS if k.startswith("navigation.") and isinstance(DEFAULTS[k], float)}
    positive |= {k for k in DEFAULTS if k.endswith(("tolerance", "control_frequency", "resample_ratio"))}
    positive.discard("path_planner.default_tolerance")
    positive |= {T + "los." + k for k in ("trajectory_time_interval", "trajectory_time", "switch_dist", "goal_tolerance", "lookahead_distance", "yaw_rate_max", "slowdown_distance")}
    positive.add(T + "los.kp_yaw")
    if any(values[k] < 0 for k in nonnegative) or any(values[k] <= 0 for k in positive):
        raise ValueError("Gains must be nonnegative; frequencies, times and geometric limits must be positive")
    if values[T + "los.trajectory_time"] < values[T + "los.trajectory_time_interval"]:
        raise ValueError("Trajectory horizon must cover at least one output interval")
    if not 0. <= values[T + "los.route_intercept_angle_deg"] < 90.:
        raise ValueError("Route intercept angle must be within [0, 90) degrees")
    USVModel.from_mapping(section(values, "dynamics."))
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


# 按动力学、执行端、轨迹、路径配置的约定层级合并，再形成完整有效参数快照。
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
