# CCS 的避碰参数（navigation_overrides.yaml 的 collision_avoidance 段）能通过避碰参数校验，并且在海里量级的会遇里
# 给出合规的首次行动：右舷交叉让路时向右偏置、偏出横距不小于安全会遇距离量级。
"""The CCS collision-avoidance overrides are valid and act at nautical-mile scale."""
import math
from pathlib import Path

import numpy as np
import yaml

from collision_avoidance import AvoidanceConfig, Kinematics, Memory, Target, decide

OVERRIDES = Path(__file__).resolve().parents[1] / "config" / "navigation_overrides.yaml"
KNOT = 0.514444


def ccs_config():
    document = yaml.safe_load(OVERRIDES.read_text(encoding="utf-8"))
    return AvoidanceConfig.from_mapping(document["planner"]["collision_avoidance"])


def test_overrides_are_valid():
    config = ccs_config()
    assert config.local_planner == "dwa" and not config.reachability_enabled
    assert config.safety_distance >= 900.0 and config.dwa_eval_horizon / config.dwa_step <= 400


def test_crossing_give_way_turns_to_starboard_at_ccs_scale():
    config = ccs_config()
    speed = 16.0 * KNOT
    route = np.array([[0.0, 0.0], [12000.0, 0.0]])
    # 右舷来船：在本船前方约 2.5 千米处横越航线，两船几乎同时到达交点。
    target = Target("1", 2500.0, -1500.0, 0.0, 10.0 * KNOT, 40.0, 0.0)
    decision = decide((0.0, 0.0), 0.0, speed, 0.0, route, speed, [target], Memory(), config, own_radius=6.4,
                      kinematics=Kinematics(yaw_rate_max=0.08, kp_yaw=1.0, switch_distance=80.0, goal_tolerance=20.0))
    encounter = decision.diagnostics["encounters"][0]
    assert encounter["situation"] == "CROSSING_GIVE_WAY"
    maneuver = decision.memory.maneuver
    assert maneuver is not None and maneuver.offset_deg >= config.apparent_right_crossing_deg
    assert maneuver.lateral < -0.5 * config.safety_distance
    assert decision.diagnostics["selected_clearance"] >= config.safety_distance
    assert decision.diagnostics["elapsed_ms"] < 5000.0
    points = np.asarray(decision.execution.points)
    assert points[:, 1].min() < -0.5 * config.safety_distance and math.isfinite(points[-1, 0])
