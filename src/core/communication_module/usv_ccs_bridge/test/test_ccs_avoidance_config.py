# CCS 的避碰参数（navigation_overrides.yaml 的 collision_avoidance 段）能通过避碰参数校验，并且在海里量级的会遇里
# 给出合规的首次行动：右舷交叉让路时向右偏置、偏出横距不小于安全会遇距离量级。
"""The CCS collision-avoidance overrides are valid and act at nautical-mile scale."""
import math
from pathlib import Path

import numpy as np
import pytest
import yaml

from collision_avoidance import AvoidanceConfig, Kinematics, Memory, Target, decide
from collision_avoidance.config import DEFAULTS
from usv_decision.avoidance import PREFIX, avoidance_config, safety_distance_overrides

OVERRIDES = Path(__file__).resolve().parents[1] / "config" / "navigation_overrides.yaml"
KNOT = 0.514444


def ccs_config():
    document = yaml.safe_load(OVERRIDES.read_text(encoding="utf-8"))
    return AvoidanceConfig.from_mapping(document["planner"]["collision_avoidance"])


# 决策启动配置里的避碰段（完整键名），即 CCS 覆盖表叠在避碰默认值上。
def ccs_parameters():
    document = yaml.safe_load(OVERRIDES.read_text(encoding="utf-8"))
    return {PREFIX + key: value for key, value in {**DEFAULTS, **document["planner"]["collision_avoidance"]}.items()}


def _crossing(config, scale=1.0):
    speed = 16.0 * KNOT
    route = np.array([[0.0, 0.0], [12000.0 * scale, 0.0]])
    # 右舷来船：在本船前方约 2.5 千米（随 scale 放大）处横越航线，两船几乎同时到达交点。
    target = Target("1", 2500.0 * scale, -1500.0 * scale, 0.0, 10.0 * KNOT, 40.0, 0.0)
    return decide((0.0, 0.0), 0.0, speed, 0.0, route, speed, [target], Memory(), config, own_radius=6.4,
                  kinematics=Kinematics(yaw_rate_max=0.08, kp_yaw=1.0, switch_distance=80.0, goal_tolerance=20.0))


def test_overrides_are_valid():
    config = ccs_config()
    assert config.local_planner == "dwa" and not config.reachability_enabled
    assert config.safety_distance >= 900.0 and config.dwa_eval_horizon / config.dwa_step <= 400


@pytest.mark.parametrize("scale", [1.0, 1.5])
def test_crossing_give_way_turns_to_starboard_at_ccs_scale(scale):
    # scale 1.5：平台预设 0.5 海里 × 1.5 下发给决策后的配置，会遇几何同比放大。
    config = avoidance_config(dict(ccs_parameters(), **safety_distance_overrides(ccs_parameters(), 926.0 * scale)))
    decision = _crossing(config, scale)
    encounter = decision.diagnostics["encounters"][0]
    assert encounter["situation"] == "CROSSING_GIVE_WAY"
    maneuver = decision.memory.maneuver
    assert maneuver is not None and maneuver.offset_deg >= config.apparent_right_crossing_deg
    assert maneuver.lateral < -0.5 * config.safety_distance
    assert decision.diagnostics["selected_clearance"] >= config.safety_distance
    assert decision.diagnostics["elapsed_ms"] < 5000.0
    points = np.asarray(decision.execution.points)
    assert points[:, 1].min() < -0.5 * config.safety_distance and math.isfinite(points[-1, 0])


# 平台每个场景的预设值 × 1.5 下发给决策：安全会遇距离和时间、长度尺度相对覆盖表的 0.5 海里同比放大，步数不变；
# 比覆盖表小时只换安全会遇距离；非正数拒收。
def test_scenario_safe_distance_overrides():
    parameters = ccs_parameters()
    overrides = safety_distance_overrides(parameters, 0.5 * 1852.0 * 1.5)
    config = avoidance_config(dict(parameters, **overrides))
    assert config.safety_distance == 1389.0
    assert (config.encounter_tcpa, config.dwa_eval_horizon, config.dwa_step) == pytest.approx((1350.0, 1350.0, 7.5),
                                                                                              rel=1e-3)
    assert config.dwa_eval_horizon / config.dwa_step == pytest.approx(ccs_config().dwa_eval_horizon
                                                                      / ccs_config().dwa_step)
    assert (config.tracking_margin, config.hard_distance) == (ccs_config().tracking_margin, ccs_config().hard_distance)
    assert safety_distance_overrides(parameters, 0.2 * 1852.0 * 1.5) == {PREFIX + "safety_distance": 555.6}
    for bad in (0.0, -10.0, float("nan")):
        with pytest.raises(ValueError):
            safety_distance_overrides(parameters, bad)
