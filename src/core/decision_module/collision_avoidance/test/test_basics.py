# 避碰基础模块测试：参数校验、目标预测与 CPA、目标筛选、折线几何、会遇分类与记忆、代价地图中运动目标的抹除。
"""Unit tests for configuration, targets, geometry, encounters and masking."""
import math

import numpy as np
import pytest

from collision_avoidance import (AvoidanceConfig, DEFAULTS, Polyline, Target, classify, cpa,
                                 mask_moving_targets, predict, select_targets, simplify, update_encounters)
from collision_avoidance.encounters import (CROSSING_GIVE_WAY, CROSSING_STAND_ON, GIVE_WAY, HEAD_ON, OVERTAKEN,
                                            OVERTAKING, STAND_ON, STATIC)
from common.models import GridSnapshot

CONFIG = AvoidanceConfig.from_mapping({})


def target(x, y, vx, vy, radius=4.0, stamp=0.0, name="t"):
    return Target(name, x, y, vx, vy, radius, stamp)


# 默认值通过校验；列表参数变成去重排序的元组；未知键、硬净距不小于期望净距、零改向角都报错。
def test_configuration_defaults_and_validation():
    assert CONFIG.course_offsets_deg == tuple(sorted(DEFAULTS["course_offsets_deg"]))
    assert AvoidanceConfig.from_mapping({"speed_factors": [1, 0.5, 0.5]}).speed_factors == (0.5, 1.0)
    with pytest.raises(ValueError, match="Unknown"):
        AvoidanceConfig.from_mapping({"bogus": 1.0})
    with pytest.raises(ValueError, match="hard_distance"):
        AvoidanceConfig.from_mapping({"hard_distance": 25.0})
    with pytest.raises(ValueError, match="course_offsets_deg"):
        AvoidanceConfig.from_mapping({"course_offsets_deg": [0.0, 30.0]})
    with pytest.raises(ValueError, match="bool"):
        AvoidanceConfig.from_mapping({"enabled": 1})
    assert CONFIG.safe_radius(1.0, 4.0, 10.0) == pytest.approx(30.5)
    assert CONFIG.hard_radius(1.0, 4.0) == pytest.approx(10.0)


# 迎面 200 米、相对速度 4 米/秒：50 秒后最近点，距离为横向偏移；相对静止时 tcpa 为 0。
def test_cpa_and_prediction():
    tcpa, dcpa = cpa((0, 0), (2, 0), (200, 10), (-2, 0))
    assert tcpa == pytest.approx(50.0) and dcpa == pytest.approx(10.0)
    assert cpa((0, 0), (1, 0), (5, 5), (1, 0)) == (0.0, pytest.approx(math.hypot(5, 5)))
    xs, ys = predict([target(0, 0, 1, 2, stamp=10.0)], [10.0, 12.0])
    np.testing.assert_allclose(xs, [[0.0, 2.0]])
    np.testing.assert_allclose(ys, [[0.0, 4.0]])


# 过期、来自未来、超出范围的目标被丢掉；同编号只留最新；按距离取最近的若干个。
def test_select_targets_filters_and_ranks():
    items = [target(100, 0, 0, 0, name="near"), target(500, 0, 0, 0, name="far"),
             target(50, 0, 0, 0, stamp=-5.0, name="stale"), target(60, 0, 0, 0, stamp=5.0, name="future"),
             target(300, 0, 0, 0, stamp=-1.0, name="near"), target(2000, 0, 0, 0, name="out")]
    chosen = select_targets(items, (0, 0), 0.0, timeout=2.0, consider_range=1500.0, limit=2)
    assert [t.id for t in chosen] == ["near", "far"]
    assert chosen[0].x == 100


# 弧长取点、带区间的投影、后缀与共线点简化。
def test_polyline_geometry():
    line = Polyline([[0, 0], [10, 0], [10, 10]])
    assert line.length == pytest.approx(20.0)
    np.testing.assert_allclose(line.point_at(15.0), [10.0, 5.0])
    arc, distance = line.project((5.0, 2.0))
    assert arc == pytest.approx(5.0) and distance == pytest.approx(2.0)
    arcs, _ = line.project(np.array([[11.0, 1.0]]), lower=[12.0], upper=[20.0])
    assert arcs[0] == pytest.approx(11.0)
    np.testing.assert_allclose(line.suffix(12.0), [[10.0, 2.0], [10.0, 10.0]])
    dense = np.column_stack((np.linspace(0, 100, 201), np.zeros(201)))
    np.testing.assert_allclose(simplify(np.vstack((dense, [[100.0, 50.0]]))), [[0, 0], [100, 0], [100, 50]])


# 会遇分类：本船在原点、艏向东、2 米/秒。
@pytest.mark.parametrize("item, situation, role", [
    (target(200, 0, -2, 0), HEAD_ON, GIVE_WAY),
    (target(150, -150, 0, 2), CROSSING_GIVE_WAY, GIVE_WAY),
    (target(150, 150, 0, -2), CROSSING_STAND_ON, STAND_ON),
    (target(50, 0, 0.8, 0), OVERTAKING, GIVE_WAY),
    (target(-100, 0, 3.5, 0), OVERTAKEN, STAND_ON),
    (target(100, 0, 0.1, 0), STATIC, "NONE"),
])
def test_classification(item, situation, role):
    assert classify((0, 0), 0.0, 2.0, item, 0.0, CONFIG) == (situation, role)


# 规则关闭时一律按静止物处理；对遇判定对左右小偏差都成立。
def test_classification_without_rules_and_near_head_on():
    off = AvoidanceConfig.from_mapping({"colregs_enabled": False})
    assert classify((0, 0), 0.0, 2.0, target(200, 0, -2, 0), 0.0, off)[0] == STATIC
    # 航向相反：左舷 22.5° 以内按对遇；右舷 6° 以内按对遇（GB/T 46851 附录 C），再偏就是右舷交叉（本船同样让路）。
    assert classify((0, 0), 0.0, 2.0, target(200, 30, -2, 0), 0.0, CONFIG)[0] == HEAD_ON
    assert classify((0, 0), 0.0, 2.0, target(200, -15, -2, 0), 0.0, CONFIG)[0] == HEAD_ON
    assert classify((0, 0), 0.0, 2.0, target(200, -30, -2, 0), 0.0, CONFIG) == ("CROSSING_GIVE_WAY", GIVE_WAY)


# 规则 18：从左舷来的帆船/捕鱼船等，本船（机动船）也要让路；但本船追越它时仍按追越（规则 13 优先）；锚泊船按静止物。
# 规则 19：能见度不良时一律按能见度不良局面，没有直航船。
def test_privileged_vessels_and_restricted_visibility():
    def special(x, y, vx, vy, category):
        return Target("s", x, y, vx, vy, 4.0, 0.0, "", category)
    assert classify((0, 0), 0.0, 2.0, special(150, 150, 0, -2, "sailing"), 0.0, CONFIG) == ("PRIVILEGED_VESSEL", GIVE_WAY)
    assert classify((0, 0), 0.0, 2.0, special(50, 0, 0.8, 0, "fishing"), 0.0, CONFIG) == (OVERTAKING, GIVE_WAY)
    assert classify((0, 0), 0.0, 2.0, special(100, 0, 1.0, 0, "anchored"), 0.0, CONFIG)[0] == STATIC
    # GB/T 46851 3.11：特殊船需被主动避让，被它追越时本船也让。
    assert classify((0, 0), 0.0, 2.0, special(-60, 0, 4.0, 0, "not_under_command"), 0.0, CONFIG) == (
        "PRIVILEGED_VESSEL", GIVE_WAY)
    fog = AvoidanceConfig.from_mapping({"restricted_visibility": True})
    assert classify((0, 0), 0.0, 2.0, target(150, 150, 0, -2), 0.0, fog) == ("RESTRICTED_VISIBILITY", GIVE_WAY)


# 记忆：有风险时建立并锁定局面；距离拉开到解除距离外才解除；目标消失超过 forget_time 才删除。
def test_encounter_memory_lifecycle():
    radius = lambda t: CONFIG.safe_radius(1.25, t.radius)
    approaching = target(150, -150, 0, 2, name="c")
    first = update_encounters((), [approaching], {"c"}, (0, 0), 0.0, 2.0, 0.0, CONFIG, radius)
    assert [(e.situation, e.role) for e in first] == [(CROSSING_GIVE_WAY, GIVE_WAY)]
    # 本船转向后几何变了，局面仍保持。
    later = update_encounters(first, [target(10, -30, 0, 2, name="c")], set(), (0, 0), -1.0, 2.0, 5.0, CONFIG, radius)
    assert later[0].situation == CROSSING_GIVE_WAY and later[0].since == 0.0
    passed = update_encounters(later, [target(0, 80, 0, 2, name="c")], set(), (0, 0), 0.0, 2.0, 60.0, CONFIG, radius)
    assert passed == ()
    lost = update_encounters(first, [], set(), (0, 0), 0.0, 2.0, 5.0, CONFIG, radius)
    assert len(lost) == 1
    assert update_encounters(first, [], set(), (0, 0), 0.0, 2.0, 11.0, CONFIG, radius) == ()


# 运动目标外接圆加余量内的格子清零，静止目标与远处格子不动，输入快照不被修改。
def test_mask_clears_only_moving_targets():
    data = np.zeros((100, 100), np.uint8)
    data[48:53, 48:53] = 254      # moving target at (0, 0)
    data[10:13, 10:13] = 254      # static target at (-39, -39)
    data[90:93, 90:93] = 254      # unrelated obstacle
    grid = GridSnapshot(data, 1.0, -50.0, -50.0, stamp=1.0)
    targets = [target(0, 0, 2, 0, radius=2.0, stamp=1.0), target(-38.5, -38.5, 0, 0, radius=2.0, stamp=1.0)]
    masked = mask_moving_targets(grid, targets, 1.0, margin=1.0, static_speed=0.3)
    assert masked is not grid
    assert masked.data[48:53, 48:53].max() == 0
    assert masked.data[10:13, 10:13].min() == 254
    assert masked.data[90:93, 90:93].min() == 254
    assert grid.data[48:53, 48:53].min() == 254
    assert mask_moving_targets(grid, targets[1:], 1.0, margin=1.0, static_speed=0.3) is grid
