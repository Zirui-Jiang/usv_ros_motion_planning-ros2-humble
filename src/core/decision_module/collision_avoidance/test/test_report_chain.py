# 10-22 版转艏角速度采样的两段式动态窗口（local_planner: dwa_v1，只作对照）与多模式预测 + 西格玛点概率风险、船首扩张的动态安全域
# 在典型会遇下的决定，以及按航速放大的参数、规则评价的细节。默认局部规划见 test_dwa_planner.py。
"""Decisions of the DWA two-leg planner and shared rule details in canonical encounters."""
import math

import numpy as np
import pytest

from collision_avoidance import AvoidanceConfig, Kinematics, Memory, Target, decide, predict_modes
from collision_avoidance.encounters import (CROSSING_STAND_ON, GIVE_WAY, HEAD_ON, PRIVILEGED_VESSEL, STAND_ON,
                                            Encounter)
from collision_avoidance.geometry import Polyline
from collision_avoidance.rules import REVERSAL, STAND_ON_MANEUVER, STARBOARD_PASSING, evaluate_rules
from collision_avoidance.tactical import NEW, _clearances, _dwa_candidates, _extensions, _terminal_risk

CONFIG = AvoidanceConfig.from_mapping({"local_planner": "dwa_v1"})
PATH = np.array([[0.0, 0.0], [300.0, 0.0]])
RADIUS = 1.25


def target(x, y, vx, vy, radius=4.27, name="t", category=""):
    return Target(name, x, y, vx, vy, radius, 0.0, "", category)


def run(targets, memory=Memory(), config=CONFIG, now=0.0, position=(0.0, 0.0), heading=0.0, speed=2.0):
    path = np.vstack((position, PATH[1:]))
    return decide(position, heading, speed, now, path, 2.0, targets, memory, config, own_radius=RADIUS,
                  kinematics=Kinematics())


# 概率特性与动态安全域默认打开。
def test_probabilistic_defaults():
    assert CONFIG.velocity_obstacle_enabled and CONFIG.reachability_enabled
    assert CONFIG.prediction_turn_probability > 0 and CONFIG.position_sigma > 0 and CONFIG.bow_domain_factor > 1


# 动态窗口样本：终了艏向取自 dwa_v1_heading_offsets_deg（相对原航线），转过的角度与之一致，两舷都有，
# 航速系数齐全；终了艏向就是此刻艏向时为直航（转艏角速度 0）。
def test_dwa_samples_turn_to_route_relative_headings():
    candidates = _dwa_candidates(Polyline(PATH), (0.0, 0.0), 0.0, 2.0, 2.0, 0.0, None, CONFIG, Kinematics(), math.inf)
    arc = ~np.isnan(candidates.arc_rate)
    turning = arc & (np.abs(np.nan_to_num(candidates.arc_rate)) > 1e-9)
    assert set(np.round(candidates.offset[arc], 6)) == set(CONFIG.dwa_v1_heading_offsets_deg)
    turned = -np.degrees(candidates.arc_rate[turning] * candidates.turn_time[turning])
    np.testing.assert_allclose(turned, candidates.offset[turning], atol=1e-6)
    assert (candidates.arc_rate[arc] > 0).any() and (candidates.arc_rate[arc] < 0).any()
    assert (np.abs(candidates.offset[arc & ~turning]) < 1e-9).all() and (arc & ~turning).any()
    assert set(np.round(candidates.factor[arc], 6)) == set(CONFIG.dwa_v1_speed_factors)


# 船已偏离航线方向时，样本集合仍按原航线定（有与航线平行的终了艏向），另有保持此刻艏向直航的样本。
def test_dwa_samples_include_route_parallel_and_current_heading():
    heading = math.radians(-40.0)
    candidates = _dwa_candidates(Polyline(PATH), (0.0, 30.0), heading, 2.0, 2.0, 0.0, None, CONFIG, Kinematics(),
                                 math.inf)
    arc = ~np.isnan(candidates.arc_rate)
    assert (np.abs(candidates.offset[arc]) < 1e-6).any()
    straight = arc & (np.nan_to_num(candidates.arc_rate) == 0.0)
    np.testing.assert_allclose(candidates.offset[straight], 40.0)


# 延续：同一终了艏向、同一航速系数的动态窗口样本是当前机动的延续，不算新的行动。
def test_dwa_extension_matches_same_heading_and_speed():
    first = run([target(200, 0, -2, 0)])
    maneuver = first.memory.maneuver
    assert maneuver.yaw_rate_deg is not None
    candidates = _dwa_candidates(Polyline(PATH), (0.0, 0.0), 0.0, 2.0, 2.0, 0.0, maneuver, CONFIG, Kinematics(),
                                 math.inf)
    extension = _extensions(candidates, maneuver) & np.array([kind == NEW for kind in candidates.kind])
    assert extension.any()
    assert np.allclose(candidates.offset[extension], maneuver.offset_deg)
    assert np.allclose(candidates.factor[extension], maneuver.speed_factor)


# 对遇：右转（动态窗口弧线），首次改向明显（不小于 30° + 余量）或降速一半以下；预测净距不小于要求净距。
@pytest.mark.parametrize("lateral", [0.0, 6.0, -6.0])
def test_head_on_turns_to_starboard(lateral):
    decision = run([target(200, lateral, -2, 0)])
    assert decision.diagnostics["encounters"][0]["situation"] == "HEAD_ON"
    maneuver = decision.memory.maneuver
    assert maneuver is not None and maneuver.offset_deg > 0
    if maneuver.yaw_rate_deg is not None:
        assert maneuver.yaw_rate_deg < 0
        assert abs(maneuver.yaw_rate_deg * maneuver.turn_time) >= CONFIG.apparent_course_deg + CONFIG.apparent_margin_deg - 1e-6
    assert decision.diagnostics["selected_clearance"] >= CONFIG.safety_distance
    assert "rule_departure" not in decision.diagnostics
    # 执行折线首点是船位，其后沿弧线向右舷（南侧）。
    points = decision.execution.points
    np.testing.assert_allclose(points[0], (0.0, 0.0))
    assert points[2, 1] < points[1, 1] <= 0.5


# 右舷交叉、本船让路：不左转、不横越其船首（降速或右转都可以）。
def test_crossing_give_way():
    decision = run([target(120, -120, 0, 2)])
    assert decision.diagnostics["encounters"][0]["situation"] == "CROSSING_GIVE_WAY"
    maneuver = decision.memory.maneuver
    assert maneuver is not None and (maneuver.offset_deg > 0 or maneuver.speed_factor <= 0.5)
    assert "rule_departure" not in decision.diagnostics
    assert decision.diagnostics["selected_clearance"] >= CONFIG.safety_distance


# 左舷交叉、本船直航：紧迫危险之前保向保速。
def test_stand_on_keeps_course():
    decision = run([target(120, 120, 0, -2)])
    assert decision.diagnostics["encounters"][0]["situation"] == "CROSSING_STAND_ON"
    assert decision.memory.maneuver is None and decision.execution is None


# 追越慢船、两条目标同时会遇：右舷让开，净距足够。
@pytest.mark.parametrize("targets", [[target(50, 0, 0.8, 0)],
                                     [target(220, 0, -2, 0, name="h"), target(110, -100, 0, 2, name="c")]])
def test_overtaking_and_two_targets(targets):
    decision = run(targets)
    maneuver = decision.memory.maneuver
    assert maneuver is not None and maneuver.offset_deg >= 0
    assert decision.diagnostics["selected_clearance"] >= CONFIG.safety_distance - 2.0


# 继续动态窗口机动：下一拍沿弧线继续（保持同一次机动），执行折线仍从弧线上尚未驶过的点开始。
def test_dwa_maneuver_is_kept_along_its_arc():
    first = run([target(200, 0, -2, 0)])
    maneuver = first.memory.maneuver
    assert maneuver.yaw_rate_deg is not None and maneuver.arc
    position = maneuver.arc[0]
    later = run([Target("t", 196.0, 0.0, -2.0, 0.0, 4.27, 2.0)], memory=first.memory, now=2.0, position=position,
                heading=math.radians(maneuver.yaw_rate_deg) * 2.0)
    assert later.memory.maneuver is not None and later.memory.maneuver.started == maneuver.started
    assert later.diagnostics["decision"] in ("commit", "keep")


# 对遇的通过舷别：最近点在推演时域内时，从右舷通过的候选标为违规、从左舷通过的不标；推演末端仍在接近（最近点在时域
# 之外）的候选不判舷别——目标在正前方时末端的左右只差很小的横向偏差，两条几乎相同的候选不能一个合规、一个违规。
def test_passing_side_judged_only_within_horizon():
    relative = np.arange(int(round(CONFIG.horizon / CONFIG.rollout_step)) + 1) * CONFIG.rollout_step

    def passing_flags(distance, laterals):
        xs = np.tile(2.0 * relative, (len(laterals), 1))
        ys = np.tile(np.asarray(laterals, dtype=float)[:, None], (1, len(relative)))
        targets = [target(distance, 0.0, -2.0, 0.0)]
        prediction = predict_modes(targets, relative, CONFIG)
        clearance = _clearances(xs, ys, prediction, relative, CONFIG, RADIUS)
        count = len(laterals)
        rules = evaluate_rules(np.zeros(count), np.ones(count), np.zeros(count, dtype=bool),
                               [Encounter("t", HEAD_ON, GIVE_WAY, 0.0, 0.0)], targets, xs, ys, np.zeros_like(xs),
                               clearance, relative, CONFIG)
        return (rules.flags & STARBOARD_PASSING) != 0

    # 相对接近 4 米/秒：540 米外最近点在 135 秒（时域之外），300 米外在 75 秒。
    assert not passing_flags(540.0, [0.5, -0.5]).any()
    assert list(passing_flags(300.0, [30.0, -30.0])) == [True, False]


# 能见度不良：正横前来的船不向左转。
def test_restricted_visibility_no_port_turn():
    fog = AvoidanceConfig.from_mapping({"restricted_visibility": True})
    decision = run([target(120, 120, 0, -2)], config=fog)
    assert decision.diagnostics["encounters"][0]["situation"] == "RESTRICTED_VISIBILITY"
    assert decision.memory.maneuver is not None and decision.memory.maneuver.offset_deg >= 0


# 按航速放大：16 节（8.23 米/秒）时要求净距约 49 米、跟踪余量约 12 米、避让段至少约 33 米、推演步长约 0.49 秒；
# 低速（2 米/秒）时不变。
def test_parameters_scale_with_speed():
    assert CONFIG.scaled(2.0) is CONFIG
    fast = CONFIG.scaled(8.23)
    assert fast.safety_distance == pytest.approx(6.0 * 8.23)
    assert fast.tracking_margin == pytest.approx(1.5 * 8.23)
    assert fast.min_leg_length == pytest.approx(4.0 * 8.23)
    assert fast.rollout_step == pytest.approx(4.0 / 8.23)
    path = np.array([[0.0, 0.0], [2000.0, 0.0]])
    decision = decide((0.0, 0.0), 0.0, 8.23, 0.0, path, 8.23, [target(1600, 0, -3, 0)], Memory(), CONFIG,
                      own_radius=3.11, kinematics=Kinematics())
    assert decision.diagnostics["safety_distance"] == pytest.approx(6.0 * 8.23, abs=0.01)


# 动态窗口样本没有重复（±yaw_rate_max 两侧的档位取绝对值后差一个舍入误差，曾让一半转艏角速度的样本各出现两次）。
def test_dwa_samples_are_unique():
    candidates = _dwa_candidates(Polyline(PATH), (0.0, 10.0), math.radians(-29.8), 2.0, 2.0, 0.0, None, CONFIG,
                                 Kinematics(), math.inf)
    rows = np.round(np.column_stack((candidates.offset, candidates.factor, candidates.hold,
                                     np.nan_to_num(candidates.arc_rate, nan=99.0), candidates.ax, candidates.ay)), 6)
    assert len(np.unique(rows, axis=0)) == len(rows)


# 推演时域之外的会遇：末端仍在对着目标接近、外推最近点进入期望净距的候选有代价（降速把对遇推到时域之外不再显得
# 没有冲突）；横向让开足够远或已在远离的候选没有。
def test_terminal_risk_counts_encounters_beyond_horizon():
    relative = np.arange(int(round(CONFIG.horizon / CONFIG.rollout_step)) + 1) * CONFIG.rollout_step
    targets = [target(590.0, 0.0, -2.0, 0.0)]
    prediction = predict_modes(targets, relative, CONFIG)
    xs = np.vstack((0.5 * relative, 0.5 * relative, -0.5 * relative))
    ys = np.vstack((np.zeros_like(relative), np.full_like(relative, -100.0), np.zeros_like(relative)))
    hard = CONFIG.hard_radius(RADIUS, prediction.radius)
    term = _terminal_risk(xs, ys, prediction, relative, CONFIG, RADIUS, hard)
    assert term[0] > 1.0
    assert term[1] == 0.0
    # 第三条往回走：目标仍以 1.5 米/秒追近，但外推最近点在末端之后约 273 秒，超过一个推演时长，不计。
    assert term[2] == 0.0


# 改向的舷别在会遇解除后仍保留到目标不再被跟踪：同一条船再次进入会遇时仍算同一次避让。
def test_side_memory_kept_while_target_tracked():
    memory = Memory(side=1.0, side_targets=("t",))
    far = run([target(250.0, 200.0, 0.0, 2.0)], memory=memory)
    assert far.memory.side == 1.0 and far.memory.side_targets == ("t",)
    gone = run([], memory=memory)
    assert gone.memory.side == 0.0 and gone.memory.side_targets == ()


# 直航船正在为别的船机动时，回到原航线（候选 0）只在会与直航对象形成碰撞风险时才算直航船擅自机动：
# 直航对象已在远处、回航线与它没有风险时可以回航线，不被困在避让航向上一直往外走。
@pytest.mark.parametrize("item, blocked", [((300.0, 0.0, -2.0, 0.0), True), ((300.0, 300.0, 0.0, 2.0), False)])
def test_stand_on_may_resume_route_without_risk(item, blocked):
    relative = np.arange(int(round(CONFIG.horizon / CONFIG.rollout_step)) + 1) * CONFIG.rollout_step
    targets = [target(*item)]
    prediction = predict_modes(targets, relative, CONFIG)
    xs = np.vstack((2.0 * relative, 2.0 * relative))
    ys = np.vstack((np.zeros_like(relative), np.full_like(relative, -300.0)))   # 原航线；当前机动（远离目标）
    clearance = _clearances(xs, ys, prediction, relative, CONFIG, RADIUS)
    rules = evaluate_rules(np.array([0.0, 90.0]), np.ones(2), np.zeros(2, dtype=bool),
                           [Encounter("t", CROSSING_STAND_ON, STAND_ON, 0.0, 0.0)], targets, xs, ys, np.zeros_like(xs),
                           clearance, relative, CONFIG, default=1)
    assert not rules.obliged
    assert bool(rules.flags[0] & STAND_ON_MANEUVER) == blocked
    assert not rules.flags[1] & STAND_ON_MANEUVER


# 换舷例外只看别的船：先为左舷特殊船向左让路，它横越到右舷后再次进入会遇（被判成右舷特殊船）时，向右仍是对同一条船
# 先左后右，标 REVERSAL；要求向右的是另一条船时才不标。
@pytest.mark.parametrize("side_targets, flagged", [(("t",), True), ((), False)])
def test_reversal_exemption_ignores_the_same_vessel(side_targets, flagged):
    relative = np.arange(int(round(CONFIG.horizon / CONFIG.rollout_step)) + 1) * CONFIG.rollout_step
    targets = [target(0.0, -60.0, 0.0, -1.0, category="sailing")]
    prediction = predict_modes(targets, relative, CONFIG)
    xs = np.vstack((2.0 * relative, 2.0 * relative))
    ys = np.zeros((2, len(relative)))
    clearance = _clearances(xs, ys, prediction, relative, CONFIG, RADIUS)
    encounter = Encounter("t", PRIVILEGED_VESSEL, GIVE_WAY, 0.0, 0.0, math.radians(-90.0))
    rules = evaluate_rules(np.array([0.0, 30.0]), np.ones(2), np.array([False, True]), [encounter], targets, xs, ys,
                           np.zeros_like(xs), clearance, relative, CONFIG, side=-1.0, side_targets=side_targets)
    assert bool(rules.flags[1] & REVERSAL) == flagged
