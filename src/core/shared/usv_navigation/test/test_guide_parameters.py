# 远距离规划第二阶段的参数：地图话题可以留空（关闭），粗格大小与安全距离必须为正。
from pathlib import Path

import pytest

from usv_navigation.configuration import load_project_parameters, resolve_parameters

CONFIG = Path(__file__).resolve().parents[1] / "config"


# 验证：默认不订阅已知地图（空串合法），其余字符串参数仍不能为空。
def test_chart_topic_may_be_empty_but_other_strings_may_not():
    values = resolve_parameters({})
    assert values["navigation.chart_topic"] == ""
    assert (values["navigation.guide_resolution"], values["navigation.guide_clearance"]) == (5.0, 5.0)
    assert resolve_parameters({"navigation.chart_topic": "chart/obstacle_grid"})["navigation.chart_topic"]
    with pytest.raises(ValueError, match="costmap_topic"):
        resolve_parameters({"navigation.costmap_topic": ""})


@pytest.mark.parametrize("key", ["navigation.guide_resolution", "navigation.guide_clearance"])
def test_guide_sizes_must_be_positive(key):
    with pytest.raises(ValueError):
        resolve_parameters({key: 0.0})


# 验证：共享项目 YAML 里写的就是默认值，Otter 船型配置能完整解析。
def test_project_yaml_keeps_the_chart_disabled():
    values = load_project_parameters(CONFIG / "robots/otter/dynamics_otter.yaml",
                                     CONFIG / "robots/otter/controller_params_otter.yaml",
                                     CONFIG / "trajectory_planner/trajectory_planner_params.yaml",
                                     CONFIG / "path_planner/common_planner_params.yaml")
    assert values["navigation.chart_topic"] == ""
    assert values["navigation.guide_resolution"] == 5.0
