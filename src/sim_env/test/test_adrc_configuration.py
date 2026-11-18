from pathlib import Path

import pytest
import yaml

from sim_env.configuration import C, HOT_PARAMETERS, load_project_parameters, resolve_parameters, validate_update


CONFIG = Path(__file__).resolve().parents[2] / "core/shared/usv_navigation/config"
ADRC = C + "adrc_controller."
STATION_ADRC = C + "station_adrc_controller."


def test_adrc_defaults_resolve_and_remain_startup_only():
    values = resolve_parameters({C + "controller_name": "adrc"})

    assert values[ADRC + "sample_time"] == 0.1
    assert values[ADRC + "max_sample_gap"] == 0.5
    assert values[ADRC + "k_p_speed"] == 8.0
    assert values[ADRC + "heading_integral_max"] == 0.25
    assert values[ADRC + "force_min"] == -8.0
    assert values[ADRC + "force_max"] == 8.0
    assert values[ADRC + "moment_min"] == -10.0
    assert values[ADRC + "moment_max"] == 10.0
    assert not any(key.startswith(ADRC) for key in HOT_PARAMETERS)
    with pytest.raises(ValueError, match="Restart"):
        validate_update(values, {ADRC + "k_p_speed": 9.0})


def test_dedicated_adrc_yaml_preserves_existing_controllers_and_selects_adrc():
    base = CONFIG
    original = yaml.safe_load((base / "robots/otter/controller_params_otter.yaml").read_text(encoding="utf-8"))
    dedicated_path = base / "robots/otter/adrc_controller_params_otter.yaml"
    dedicated = yaml.safe_load(dedicated_path.read_text(encoding="utf-8"))

    assert dedicated["controller"]["controller_name"] == "adrc"
    assert dedicated["controller"]["pid_controller"] == original["controller"]["pid_controller"]
    assert dedicated["controller"]["lqr_controller"] == original["controller"]["lqr_controller"]
    values = load_project_parameters(
        base / "robots/otter/dynamics_otter.yaml",
        dedicated_path,
        base / "trajectory_planner/trajectory_planner_params.yaml",
        base / "path_planner/common_planner_params.yaml",
    )
    assert values[C + "controller_name"] == "adrc"
    assert values[ADRC + "filter_history_length"] == 50
    assert values[ADRC + "force_min"] == -40.0
    assert values[ADRC + "force_max"] == 40.0
    assert values[ADRC + "speed_integral_min"] == -30.0
    assert values[ADRC + "speed_integral_max"] == 30.0
    assert values[ADRC + "moment_min"] == -10.0
    assert values[ADRC + "moment_max"] == 10.0
    assert values[ADRC + "heading_integral_min"] == -2.0
    assert values[ADRC + "heading_integral_max"] == 2.0


# 实船参数文件只在 ADRC 艏向环上与 Otter 默认不同，且整套参数能通过规范化校验并建出控制器。
def test_real_boat_yaml_only_changes_the_adrc_heading_loop():
    def load(name):
        return resolve_parameters(load_project_parameters(
            CONFIG / "robots/otter/dynamics_otter.yaml", CONFIG / "robots/otter" / name,
            CONFIG / "trajectory_planner/trajectory_planner_params.yaml",
            CONFIG / "path_planner/common_planner_params.yaml"))

    default, real = load("controller_params_otter.yaml"), load("controller_params_otter_real.yaml")
    changed = {key for key in default.keys() | real.keys() if default.get(key) != real.get(key)}
    expected = {ADRC + key: value for key, value in {
        "k_p_heading": 0.9, "k_d_heading": 0.35, "k_i_heading": 0.015,
        "moment_min": -5.0, "moment_max": 5.0,
        "heading_integral_min": -0.5, "heading_integral_max": 0.5}.items()}
    assert changed == set(expected)
    assert {key: real[key] for key in expected} == expected
    assert real[C + "controller_name"] == "adrc"


# 实船动力学文件：质量惯量与水动力系数按文档换算后通过船模校验，默认航速下温和制动能在 8 秒预测窗内停住。
def test_real_boat_dynamics_loads_and_brakes_within_the_prediction_window():
    from common.dynamics import predict_control_path
    from common.models import ControlCommand, USVModel, VesselState
    from sim_env.configuration import section

    values = resolve_parameters(load_project_parameters(
        CONFIG / "robots/otter/dynamics_otter_real.yaml", CONFIG / "robots/otter/controller_params_otter_real.yaml",
        CONFIG / "trajectory_planner/trajectory_planner_params.yaml",
        CONFIG / "path_planner/common_planner_params.yaml"))
    model = USVModel.from_mapping(section(values, "dynamics."))
    assert (model.mass, model.i_z) == (60.0, 13.141)
    assert (model.x_dot_u, model.y_dot_v, model.n_dot_r) == (3.0, 80.6158, 21.7663)
    assert (model.x_u, model.y_v, model.n_r) == (-7.0562, -21.6, -5.832)
    assert (model.x_u_u, model.y_v_v, model.n_r_r) == (-4.1507, -144.0, -69.984)
    _, stopped = predict_control_path(VesselState(u=model.cruising_speed), ControlCommand(0., 0.), model, .1)
    assert stopped


@pytest.mark.parametrize("suffix,value", [
    ("sample_time", 0.0),
    ("max_sample_gap", 0.0),
    ("command_limit", 0.0),
    ("command_limit", 1.01),
    ("k_p_heading", -0.01),
    ("error_reset_deg", 0.0),
    ("error_reset_deg", 180.01),
    ("filter_window_length", 1),
])
def test_adrc_scalar_bounds_are_rejected(suffix, value):
    with pytest.raises(ValueError):
        resolve_parameters({ADRC + suffix: value})


@pytest.mark.parametrize("changes", [
    {ADRC + "force_min": 1.0},
    {ADRC + "force_max": -1.0},
    {ADRC + "force_min": 2.0, ADRC + "force_max": 1.0},
    {ADRC + "speed_integral_min": 1.0},
    {ADRC + "heading_integral_max": -0.1},
    {ADRC + "filter_window_length": 11, ADRC + "filter_history_length": 10},
])
def test_adrc_ordered_ranges_and_filter_history_are_rejected(changes):
    with pytest.raises(ValueError):
        resolve_parameters(changes)


def test_selected_adrc_sample_time_matches_control_frequency():
    resolve_parameters({C + "controller_name": "adrc", ADRC + "sample_time": 0.1 + 1e-14})
    with pytest.raises(ValueError, match="sample_time.*control_frequency"):
        resolve_parameters({C + "controller_name": "adrc", ADRC + "sample_time": 0.2})


def test_unselected_adrc_sample_time_does_not_constrain_existing_controllers():
    values = resolve_parameters({C + "controller_name": "pid", ADRC + "sample_time": 0.2})
    assert values[ADRC + "sample_time"] == 0.2


def test_station_adrc_defaults_are_independent_and_startup_only():
    values = resolve_parameters({})
    assert values[STATION_ADRC + "position_speed_gain"] == 0.5
    assert values[STATION_ADRC + "k_p_speed"] == 30.0
    assert values[STATION_ADRC + "moment_min"] == -8.0
    assert values[STATION_ADRC + "command_limit"] == 0.4
    assert not any(key.startswith(STATION_ADRC) for key in HOT_PARAMETERS)
    with pytest.raises(ValueError, match="Restart"):
        validate_update(values, {STATION_ADRC + "k_p_speed": 31.0})


def test_station_adrc_sample_time_always_matches_control_frequency():
    resolve_parameters({STATION_ADRC + "sample_time": 0.1 + 1e-14})
    with pytest.raises(ValueError, match="station ADRC sample_time"):
        resolve_parameters({C + "controller_name": "pid", STATION_ADRC + "sample_time": 0.2})


@pytest.mark.parametrize("suffix,value", [
    ("command_limit", 0.0),
    ("command_slew_rate", 0.0),
    ("position_speed_gain", -0.1),
    ("free_heading_yaw_damping", -0.1),
    ("filter_window_length", 1),
    ("heading_tolerance_deg", 181.0),
])
def test_invalid_station_adrc_scalars_are_rejected(suffix, value):
    with pytest.raises(ValueError):
        resolve_parameters({STATION_ADRC + suffix: value})
