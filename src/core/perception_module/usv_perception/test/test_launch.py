# 独立感知启动回归：解析 launch 节点和参数，检查解释器、命名空间、图层清单及 YAML 错误。
"""Exercise the independent perception launch without starting subprocesses."""
import importlib.util
from pathlib import Path

import pytest
import yaml

pytest.importorskip("launch")
pytest.importorskip("launch_ros")

PACKAGE = Path(__file__).resolve().parents[1]


def _launch_graph(monkeypatch, overrides=None):
    import ament_index_python.packages
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, OpaqueFunction

    def share(name):
        assert name == "usv_perception", "The standalone perception launch must use its own package resources"
        return str(PACKAGE)

    monkeypatch.setattr(ament_index_python.packages, "get_package_share_directory", share)
    path = PACKAGE / "launch/perception.launch.py"
    assert path.is_file(), "Independent perception launch entry is missing"
    spec = importlib.util.spec_from_file_location("perception_launch_under_test", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    context.launch_configurations.update(overrides or {})
    actions = []
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
        elif isinstance(action, OpaqueFunction):
            actions.extend(action.execute(context) or [])
        else:
            actions.append(action)
    return context, actions


def _value(context, raw):
    from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
    return perform_substitutions(context, normalize_to_list_of_substitutions(raw))


def _nodes(context, actions):
    from launch_ros.actions import Node
    return {(_value(context, node.node_package), _value(context, node.node_executable)): node
            for node in actions if isinstance(node, Node)}


def _parameters(context, node):
    from launch_ros.utilities import evaluate_parameters
    result = {}
    for values in evaluate_parameters(context, node._Node__parameters):
        result.update(values)
    return result


# 验证：独立入口只启动建图、代价地图与监控三个节点并传递默认参数。
def test_standalone_perception_starts_only_its_three_business_nodes(monkeypatch):
    from launch.actions import IncludeLaunchDescription
    context, actions = _launch_graph(monkeypatch)
    assert not any(isinstance(action, IncludeLaunchDescription) for action in actions)
    nodes = _nodes(context, actions)
    assert set(nodes) == {
        ("usv_perception", "perception_mapping_node"),
        ("usv_perception", "costmap_support_node"),
        ("usv_perception", "perception_monitor"),
    }
    for executable, name in (("perception_mapping_node", "mapping"),
                             ("costmap_support_node", "costmap"),
                             ("perception_monitor", "usv_perception")):
        node = nodes[("usv_perception", executable)]
        assert _value(context, node._Node__node_name) == name
        assert _value(context, node._Node__node_namespace) == "otter"
        assert _parameters(context, node)["use_sim_time"] is True
    mapping = _parameters(context, nodes[("usv_perception", "perception_mapping_node")])
    assert (mapping["width"], mapping["resolution"], mapping["offset_x"], mapping["offset_y"]) == (
        1473, 1.0, 23.0, -10.0)
    monitor = _parameters(context, nodes[("usv_perception", "perception_monitor")])
    # Otter 没有靠泊用的代价地图 YAML，只有启动时的航路档，监控节点不会切换分辨率。
    assert set(monitor) == {"watched_topics", "use_sim_time", "costmap_node", "route_costmap"}
    assert list(monitor["watched_topics"]) == ["odom", "costmap_raw", "map"]
    assert monitor["costmap_node"] == "costmap"
    assert list(monitor["route_costmap"]) == [0.5, 400.0, 400.0]


# 验证：WAM-V 默认带上靠泊档，两个档位分别取自航路和靠泊两份代价地图 YAML 的分辨率与窗口边长；
# 代价地图节点仍按航路配置启动。
def test_wamv_monitor_receives_route_and_berth_costmap_profiles(monkeypatch):
    context, actions = _launch_graph(monkeypatch, {"robot_type": "wamv"})
    nodes = _nodes(context, actions)
    monitor = _parameters(context, nodes[("usv_perception", "perception_monitor")])
    assert list(monitor["route_costmap"]) == [0.5, 400.0, 400.0]
    assert list(monitor["berth_costmap"]) == [0.1, 100.0, 100.0]
    costmap = _parameters(context, nodes[("usv_perception", "costmap_support_node")])
    assert (costmap["resolution"], costmap["width"], costmap["height"]) == (0.5, 400, 400)


# 验证：靠泊档可以换成别的 YAML，只取其中的分辨率和窗口边长；给空串或文件不存在就不带靠泊档。
def test_berth_costmap_profile_can_be_replaced_or_disabled(monkeypatch, tmp_path):
    values = yaml.safe_load((PACKAGE / "config/robots/wamv/global_costmap_params_wamv_berth.yaml").read_text())
    values["costmap"].update(resolution=0.2, width=120, height=120)
    # 其余键即使不同也不会随切换生效，不影响启动。
    values["costmap"]["update_frequency"] = 4.0
    custom = tmp_path / "custom berth.yaml"
    custom.write_text(yaml.safe_dump(values))
    context, actions = _launch_graph(monkeypatch, {"robot_type": "wamv", "berth_costmap_config": str(custom)})
    nodes = _nodes(context, actions)
    monitor = _parameters(context, nodes[("usv_perception", "perception_monitor")])
    assert list(monitor["berth_costmap"]) == [0.2, 120.0, 120.0]
    assert _parameters(context, nodes[("usv_perception", "costmap_support_node")])["update_frequency"] == 2.0
    for path in ("", str(tmp_path / "missing.yaml")):
        context, actions = _launch_graph(monkeypatch, {"robot_type": "wamv", "berth_costmap_config": path})
        monitor = _parameters(context, _nodes(context, actions)[("usv_perception", "perception_monitor")])
        assert "berth_costmap" not in monitor and list(monitor["route_costmap"]) == [0.5, 400.0, 400.0]


# 验证：PATH 上存在不兼容 Python 时仍使用启动进程的正确解释器。
@pytest.mark.parametrize("executable", ["perception_mapping_node", "perception_monitor"])
def test_python_nodes_start_with_incompatible_python_on_path(monkeypatch, tmp_path, executable):
    """A Conda-first PATH must not select a different Python for ROS wrappers."""
    import os
    import subprocess
    import sys
    from launch.actions import ExecuteProcess

    context, actions = _launch_graph(monkeypatch)
    node = _nodes(context, actions)[("usv_perception", executable)]
    other_python = tmp_path / "python3"
    other_python.write_text("#!/bin/sh\necho incompatible-python >&2\nexit 86\n")
    other_python.chmod(0o755)
    wrapper = tmp_path / "node_entry"
    wrapper.write_text("#!/usr/bin/env python3\nimport sys\nprint(sys.executable)\n")
    wrapper.chmod(0o755)
    context.environment["PATH"] = str(tmp_path) + os.pathsep + context.environment["PATH"]
    # Resolve the real node's launch prefix and execute a lightweight wrapper
    # with the same shebang as the installed node, without starting ROS.
    probe = ExecuteProcess(cmd=[str(wrapper)], prefix=node.process_description.prefix)
    probe.process_description.prepare(context, probe)
    result = subprocess.run(probe.process_description.final_cmd,
                            env=probe.process_description.final_env,
                            capture_output=True, text=True, timeout=5)
    assert result.returncode == 0, result.stderr
    assert result.stdout.strip() == sys.executable


# 验证：自定义 YAML、出生偏移和命名空间正确到达建图和代价地图。
def test_custom_yaml_and_namespace_reach_lidar_mapping_and_costmap(monkeypatch, tmp_path):
    mapping = yaml.safe_load((PACKAGE / "config/costmap/mapping.yaml").read_text())
    mapping.update(width=256, resolution=0.25, tf_wait_timeout=0.15, offset_x=-8.0, offset_y=-9.0)
    mapping_path = tmp_path / "custom mapping.yaml"
    mapping_path.write_text(yaml.safe_dump(mapping))
    costmap = yaml.safe_load((PACKAGE / "config/robots/otter/global_costmap_params_otter.yaml").read_text())
    costmap["costmap"]["update_frequency"] = 3.0
    costmap_path = tmp_path / "custom costmap.yaml"
    costmap_path.write_text(yaml.safe_dump(costmap))
    context, actions = _launch_graph(monkeypatch, {
        "mapping_config": str(mapping_path), "costmap_config": str(costmap_path),
        "robot_namespace": "/boat_two/", "use_sim_time": "false",
        "robot_x": "41.0", "robot_y": "-17.0",
    })
    nodes = _nodes(context, actions)
    for node in nodes.values():
        assert _value(context, node._Node__node_namespace) == "boat_two"
        assert _parameters(context, node)["use_sim_time"] is False
    mapper = nodes[("usv_perception", "perception_mapping_node")]
    mapping = _parameters(context, mapper)
    assert (mapping["width"], mapping["resolution"], mapping["tf_wait_timeout"]) == (256, 0.25, 0.15)
    assert (mapping["offset_x"], mapping["offset_y"]) == (41.0, -17.0)
    assert [(_value(context, source), _value(context, target))
            for source, target in mapper._Node__remappings] == [("scan", "sensors/lidars/lidar/scan")]
    costmap_node = nodes[("usv_perception", "costmap_support_node")]
    costmap = _parameters(context, costmap_node)
    assert costmap["update_frequency"] == 3.0
    assert (costmap["global_frame"], costmap["robot_base_frame"]) == ("boat_two/map", "boat_two/base_link")
    assert list(costmap["plugins"]) == ["obstacle_layer", "inflation_layer"]
    assert costmap["obstacle_layer.scan.topic"] == "/boat_two/sensors/lidars/lidar/scan"
    assert costmap["obstacle_layer.scan.sensor_frame"] == "boat_two/lidar_link"
    assert [(_value(context, source), _value(context, target))
            for source, target in costmap_node._Node__remappings] == [
        ("costmap_raw", "/boat_two/costmap_raw"), ("costmap", "/boat_two/costmap"),
        ("costmap_updates", "/boat_two/costmap_updates"),
    ]


# 验证：空命名空间在生成节点前被拒绝。
def test_empty_namespace_fails_before_returning_nodes(monkeypatch):
    with pytest.raises(ValueError, match="robot_namespace must be nonempty"):
        _launch_graph(monkeypatch, {"robot_namespace": "///"})


# 验证：代价地图必须明确给出非空插件清单。
@pytest.mark.parametrize("plugins", [None, [], "obstacle_layer"])
def test_costmap_requires_explicit_nonempty_plugin_list(monkeypatch, tmp_path, plugins):
    values = yaml.safe_load((PACKAGE / "config/robots/otter/global_costmap_params_otter.yaml").read_text())
    values["costmap"]["plugins"] = plugins
    path = tmp_path / "invalid costmap.yaml"
    path.write_text(yaml.safe_dump(values))
    with pytest.raises(ValueError, match="explicit nonempty plugins list"):
        _launch_graph(monkeypatch, {"costmap_config": str(path)})


# 验证：启动配置不能实际启用静态地图层。
def test_costmap_cannot_enable_static_layer(monkeypatch, tmp_path):
    values = yaml.safe_load((PACKAGE / "config/robots/otter/global_costmap_params_otter.yaml").read_text())
    values["costmap"]["plugins"].insert(0, "static_layer")
    path = tmp_path / "static costmap.yaml"
    path.write_text(yaml.safe_dump(values))
    with pytest.raises(ValueError, match="static_layer to remain disabled"):
        _launch_graph(monkeypatch, {"costmap_config": str(path)})


# 验证：ladds_obstacles 打开时 0141 静态层排在清单最前、话题随命名空间改写；默认不装载。
def test_ladds_obstacles_prepends_the_0141_static_layer(monkeypatch):
    context, actions = _launch_graph(monkeypatch, {"ladds_obstacles": "true", "robot_namespace": "boat_two"})
    costmap = _parameters(context, _nodes(context, actions)[("usv_perception", "costmap_support_node")])
    assert list(costmap["plugins"]) == ["ladds_obstacle_layer", "obstacle_layer", "inflation_layer"]
    assert costmap["ladds_obstacle_layer.plugin"] == "nav2_costmap_2d::StaticLayer"
    assert costmap["ladds_obstacle_layer.map_topic"] == "/boat_two/ladds/obstacle_grid"
    assert costmap["ladds_obstacle_layer.map_subscribe_transient_local"] is True
    default_context, default_actions = _launch_graph(monkeypatch)
    default = _parameters(
        default_context, _nodes(default_context, default_actions)[("usv_perception", "costmap_support_node")])
    assert list(default["plugins"]) == ["obstacle_layer", "inflation_layer"]


# 验证：打开 ladds_obstacles 但配置缺少 0141 静态层段时启动前报错。
def test_ladds_obstacles_requires_the_static_layer_section(monkeypatch, tmp_path):
    values = yaml.safe_load((PACKAGE / "config/robots/otter/global_costmap_params_otter.yaml").read_text())
    del values["costmap"]["ladds_obstacle_layer"]
    path = tmp_path / "no 0141 layer.yaml"
    path.write_text(yaml.safe_dump(values))
    with pytest.raises(ValueError, match="ladds_obstacle_layer"):
        _launch_graph(monkeypatch, {"costmap_config": str(path), "ladds_obstacles": "true"})


# 验证：给了已知地图时启动地图节点，chart 层排在清单最前，话题随命名空间改写；默认两者都没有。
def test_chart_map_starts_the_chart_node_and_prepends_the_chart_layer(monkeypatch, tmp_path):
    chart = tmp_path / "chart.yaml"
    chart.write_text("image: chart.pgm\nresolution: 1.0\norigin: [0.0, 0.0, 0.0]\n")
    context, actions = _launch_graph(monkeypatch, {"chart_map": str(chart), "robot_namespace": "boat_two"})
    nodes = _nodes(context, actions)
    costmap = _parameters(context, nodes[("usv_perception", "costmap_support_node")])
    assert list(costmap["plugins"]) == ["chart_layer", "obstacle_layer", "inflation_layer"]
    assert costmap["chart_layer.plugin"] == "nav2_costmap_2d::StaticLayer"
    assert costmap["chart_layer.map_topic"] == "/boat_two/chart/obstacle_grid"
    assert costmap["chart_layer.map_subscribe_transient_local"] is True
    chart_node = nodes[("usv_perception", "perception_chart_node")]
    assert _value(context, chart_node._Node__node_namespace) == "boat_two"
    assert _parameters(context, chart_node)["map_file"] == str(chart)
    default_context, default_actions = _launch_graph(monkeypatch)
    assert ("usv_perception", "perception_chart_node") not in _nodes(default_context, default_actions)


# 验证：已知地图文件不存在时启动前报错；与 0141 层同时打开时报错（滚动窗口下两个静态层会互相覆盖）。
def test_chart_map_must_exist_and_excludes_the_0141_layer(monkeypatch, tmp_path):
    with pytest.raises(ValueError, match="chart_map"):
        _launch_graph(monkeypatch, {"chart_map": str(tmp_path / "missing.yaml")})
    chart = tmp_path / "chart.yaml"
    chart.write_text("image: chart.pgm\nresolution: 1.0\norigin: [0.0, 0.0, 0.0]\n")
    with pytest.raises(ValueError, match="ladds_obstacles"):
        _launch_graph(monkeypatch, {"chart_map": str(chart), "ladds_obstacles": "true"})


# 验证：重复 YAML 键和 ROS 参数导出快照被拒绝作为工程配置。
@pytest.mark.parametrize("argument,text", [
    ("mapping_config", "width: 8\nwidth: 16\n"),
    ("costmap_config", "costmap:\n  ros__parameters:\n    resolution: 0.5\n"),
])
def test_config_rejects_ambiguous_yaml_or_parameter_dump(monkeypatch, tmp_path, argument, text):
    path = tmp_path / "invalid project.yaml"
    path.write_text(text)
    with pytest.raises(ValueError, match="Duplicate YAML key|ROS parameter dumps"):
        _launch_graph(monkeypatch, {argument: str(path)})
