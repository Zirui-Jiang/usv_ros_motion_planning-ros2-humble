# 验证共享导航配置：两种船型的项目 YAML 能解析、执行端只剩三项、在线可改的只有 LOS 导引参数。
"""Project YAML resolution and the executor section of the navigation parameters."""
from pathlib import Path

import pytest

from usv_navigation.configuration import (C, DEFAULTS, HOT_PARAMETERS, T, load_project_parameters,
                                          resolve_parameters, validate_update)

CONFIG = Path(__file__).resolve().parents[1] / "config"


def project(robot):
    return load_project_parameters(
        CONFIG / f"robots/{robot}/dynamics_{robot}.yaml", CONFIG / f"robots/{robot}/controller_params_{robot}.yaml",
        CONFIG / "trajectory_planner/trajectory_planner_params.yaml",
        CONFIG / "path_planner/common_planner_params.yaml")


# 两份船型配置都能完整解析；执行端只有决策定时周期、终点判定半径和预瞄时间。
@pytest.mark.parametrize("robot, tolerance", [("wamv", 1.5), ("otter", 3.0)])
def test_project_yaml_resolves(robot, tolerance):
    values = project(robot)
    assert values["dynamics.name"] == robot
    assert sorted(key for key in DEFAULTS if key.startswith(C)) == [
        C + "control_frequency", C + "goal_distance_tolerance", C + "lookahead_time"]
    assert (values[C + "control_frequency"], values[C + "goal_distance_tolerance"],
            values[C + "lookahead_time"]) == (10.0, tolerance, 2.6)
    assert values["planner_name"] == "astar" and values[T + "planner_name"] == "los"


# 已删除的控制器算法参数不再被接受，避免旧 YAML 悄悄不起作用。
@pytest.mark.parametrize("key", [C + "controller_name", C + "pid_controller.k_p_speed",
                                 C + "adrc_controller.goal_distance_tolerance", "navigation.chart_topic"])
def test_removed_parameters_are_rejected(key):
    with pytest.raises(ValueError, match="Unsupported"):
        resolve_parameters({key: 1.0})


# 终点判定半径须为正，规划算法只能是八邻域栅格搜索。
@pytest.mark.parametrize("overrides", [{C + "goal_distance_tolerance": 0.0}, {"planner_name": "hybrid_astar"},
                                       {C + "lookahead_time": -1.0}])
def test_invalid_values_are_rejected(overrides):
    with pytest.raises(ValueError):
        resolve_parameters(overrides)


# 在线只允许改 LOS 的四个导引参数，其它改动要求重启。
def test_only_los_guidance_is_hot():
    assert HOT_PARAMETERS == {T + "los." + key for key in
                              ("lookahead_distance", "switch_dist", "kp_yaw", "yaw_rate_max")}
    values = resolve_parameters({})
    assert validate_update(values, {T + "los.switch_dist": 8.0})[T + "los.switch_dist"] == 8.0
    with pytest.raises(ValueError, match="Restart required"):
        validate_update(values, {C + "goal_distance_tolerance": 5.0})
