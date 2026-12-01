# 仿真目标船场景解析与运动测试：航向航速直线、航点折线、延迟、走完后停下或继续，以及随包场景文件都能解析。
"""Target-vessel scenario parsing and motion."""
import math
from pathlib import Path

import pytest

from sim_env.target_scenario import load_scenario, model_sdf, parse_scenario, scenario_goal

SCENARIOS = Path(__file__).resolve().parents[1] / "config" / "targets"


def test_straight_motion_with_delay():
    (plan,) = parse_scenario({"targets": [{"id": "a", "x": 10, "y": 0, "heading_deg": 90, "speed": 2,
                                           "start_delay": 5}]})
    assert plan.state(None) == (10.0, 0.0, math.pi / 2, 0.0, 0.0)
    assert plan.state(4.0)[:2] == (10.0, 0.0)
    x, y, heading, vx, vy = plan.state(15.0)
    assert (x, y) == pytest.approx((10.0, 20.0)) and (vx, vy) == pytest.approx((0.0, 2.0))
    assert plan.radius == pytest.approx(0.5 * math.hypot(8.0, 3.0))


def test_waypoints_then_stop_or_continue():
    values = {"id": "w", "x": 0, "y": 0, "speed": 1, "waypoints": [[10, 0], [10, 10]]}
    (stop,) = parse_scenario({"targets": [dict(values, end="stop")]})
    (keep,) = parse_scenario({"targets": [values]})
    assert stop.state(5.0)[:2] == pytest.approx((5.0, 0.0))
    assert stop.state(15.0)[:2] == pytest.approx((10.0, 5.0))
    assert stop.state(30.0) == pytest.approx((10.0, 10.0, math.pi / 2, 0.0, 0.0))
    assert keep.state(30.0)[:2] == pytest.approx((10.0, 20.0))


@pytest.mark.parametrize("values, message", [
    ({"targets": [{"id": "a", "x": 0}]}, "target #0"),
    ({"targets": [{"id": "a", "x": 0, "y": 0, "bogus": 1}]}, "unknown"),
    ({"targets": [{"id": "a b", "x": 0, "y": 0}]}, "id"),
    ({"targets": [{"id": "a", "x": 0, "y": 0}, {"id": "a", "x": 1, "y": 1}]}, "unique"),
    ({"targets": [{"id": "a", "x": 0, "y": 0, "speed": -1}]}, "nonnegative"),
    ({}, "targets"),
])
def test_invalid_scenarios(values, message):
    with pytest.raises(ValueError, match=message):
        parse_scenario(values)


# 场景可以带本船目标点（连续航行场景），没写时用默认值。
def test_scenario_goal():
    assert scenario_goal(SCENARIOS / "traffic.yaml", (0.0, 0.0)) == (1223.0, -10.0)
    assert scenario_goal(SCENARIOS / "head_on.yaml", (323.0, -10.0)) == (323.0, -10.0)


# 随包的场景文件都能读，模型 SDF 带碰撞体（激光能扫到）。
@pytest.mark.parametrize("path", sorted(SCENARIOS.glob("*.yaml")), ids=lambda p: p.stem)
def test_shipped_scenarios_parse(path):
    plans = load_scenario(path)
    assert plans
    assert "<collision" in model_sdf("target_" + plans[0].id, plans[0])
