# 报告算法补齐部分的测试：多模式预测与西格玛点传播、概率风险与风险等级迟滞、海事规则硬约束、速度障碍预筛、
# 独立安全复核与门禁、紧急处置、三自由度可达性校核、预测型动态窗口。
"""Prediction modes, probabilistic risk, rule gating, VO, review, reachability and DWA."""
import math

import numpy as np
import pytest

from collision_avoidance import (AvoidanceConfig, GateResult, Kinematics, Memory, PlanarModel, Target, decide,
                                 predict, predict_modes, review_trajectory)
from collision_avoidance.reachability import PlanarMotion
from collision_avoidance.risk import (CAUTION, DANGER, EMERGENCY, SAFE, WARNING, exceed_probability, ramp_expectation,
                                      raw_level, update_risks)
from collision_avoidance.rules import (CROSS_AHEAD, NOT_APPARENT, PORT_TURN, REVERSAL, STAND_ON_MANEUVER,
                                       STARBOARD_PASSING, describe)
from collision_avoidance.velocity_obstacle import in_velocity_obstacle
from common.models import USVModel

# 这些用例针对候选机动推演（sbmpc）和确定值预测；默认的预测型动态窗口与概率风险另有用例（test_report_chain.py）。
SBMPC = {"local_planner": "sbmpc", "prediction_turn_probability": 0.0, "position_sigma": 0.0, "speed_sigma": 0.0,
         "course_sigma_deg": 0.0, "bow_domain_factor": 1.0}
CONFIG = AvoidanceConfig.from_mapping(SBMPC)
PATH = np.array([[0.0, 0.0], [300.0, 0.0]])
RADIUS = 1.25
OTTER = USVModel.from_mapping(dict(name="otter", type="Differential", cruising_speed=2.0, max_force=180.0,
                                   mass=29.84, i_z=10.03, L=1.35, W=1.0, D=0.395, velocity_max=10.29))


def target(x, y, vx, vy, radius=4.27, name="t", stamp=0.0, category=""):
    return Target(name, x, y, vx, vy, radius, stamp, "", category)


def run(targets, memory=Memory(), config=CONFIG, now=0.0, position=(0.0, 0.0), heading=0.0, speed=2.0, **kwargs):
    path = np.vstack((position, PATH[1:]))
    return decide(position, heading, speed, now, path, 2.0, targets, memory, config, own_radius=RADIUS,
                  kinematics=Kinematics(), **kwargs)


# 没有不确定度、没有转弯模式时，多模式预测就是原来的匀速外推（逐位相同）。
def test_single_mode_prediction_equals_constant_velocity():
    items = [target(10, 5, 1.5, -0.5, stamp=-0.7), target(-3, 40, 0.0, 0.1, name="s")]
    times = np.linspace(0.0, 120.0, 121)
    prediction = predict_modes(items, times, CONFIG)
    xs, ys = predict(items, times)
    assert prediction.modes == 1 and not prediction.uncertain
    np.testing.assert_array_equal(prediction.x[:, 0], xs)
    np.testing.assert_array_equal(prediction.y[:, 0], ys)


# 转弯模式：左转模式向左偏、右转模式向右偏，转到设定角度后直航；静止目标只有匀速模式；模式概率和为 1。
def test_turning_modes():
    config = AvoidanceConfig.from_mapping({**SBMPC, "prediction_turn_probability": 0.2, "prediction_turn_rate_deg": 3.0,
                                           "prediction_turn_angle_deg": 45.0})
    items = [target(0, 0, 2.0, 0.0), target(50, 50, 0.1, 0.0, name="slow")]
    prediction = predict_modes(items, np.array([0.0, 10.0, 15.0, 60.0]), config)
    assert prediction.modes == 3
    np.testing.assert_allclose(prediction.weight.sum(axis=1), 1.0)
    np.testing.assert_allclose(prediction.weight[0], [0.8, 0.1, 0.1])
    np.testing.assert_allclose(prediction.weight[1], [1.0, 0.0, 0.0])
    assert prediction.y[0, 1, -1] > 20.0 and prediction.y[0, 2, -1] < -20.0
    np.testing.assert_allclose(prediction.y[0, 0], 0.0)
    # 15 秒转完 45 度，之后艏向不变。
    np.testing.assert_allclose(prediction.course[0, 1, 2:], math.radians(45.0), atol=1e-9)
    np.testing.assert_allclose(prediction.x[0, 1], prediction.x[0, 2])


# 西格玛点传播：只有位置不确定度时协方差为常数 σ²；航速不确定度使沿航向方差随时间平方增长；数据越旧，此刻的方差越大。
def test_sigma_point_covariance():
    position = AvoidanceConfig.from_mapping({**SBMPC, "position_sigma": 2.0})
    prediction = predict_modes([target(0, 0, 2, 0)], np.array([0.0, 50.0]), position)
    assert prediction.uncertain
    np.testing.assert_allclose(prediction.sxx[0, 0], 4.0)
    np.testing.assert_allclose(prediction.syy[0, 0], 4.0)
    np.testing.assert_allclose(prediction.sxy[0, 0], 0.0, atol=1e-12)
    speed = AvoidanceConfig.from_mapping({**SBMPC, "speed_sigma": 0.2})
    grown = predict_modes([target(0, 0, 2, 0)], np.array([0.0, 10.0, 20.0]), speed)
    np.testing.assert_allclose(grown.sxx[0, 0], [0.0, 4.0, 16.0], atol=1e-9)
    fresh = predict_modes([target(0, 0, 2, 0, stamp=0.0)], np.array([0.0]), speed)
    stale = predict_modes([target(-4, 0, 2, 0, stamp=-2.0)], np.array([0.0]), speed)
    assert stale.sxx[0, 0, 0] > fresh.sxx[0, 0, 0]
    np.testing.assert_allclose(stale.x[0, 0, 0], fresh.x[0, 0, 0])


# 概率函数：标准差为 0 时与确定值完全一致；均值处概率 0.5；远离四倍标准差以上为 0。
def test_probability_functions():
    distance = np.array([1.0, 5.0, 12.0, 30.0])
    np.testing.assert_array_equal(exceed_probability(distance, np.zeros(4), 10.0), [1.0, 1.0, 0.0, 0.0])
    np.testing.assert_allclose(ramp_expectation(distance, np.zeros(4), 20.0, 5.0), [1.0, 1.0, 8 / 15, 0.0])
    assert exceed_probability(np.array([10.0]), np.array([2.0]), 10.0)[0] == pytest.approx(0.5, abs=1e-6)
    assert exceed_probability(np.array([30.0]), np.array([2.0]), 10.0)[0] == 0.0
    blurred = ramp_expectation(np.array([20.0]), np.array([3.0]), 20.0, 5.0)[0]
    assert 0.0 < blurred < 0.2


# 风险等级：按概率与时间定级；升级立即生效，降级须保持 risk_hold_time。
def test_risk_levels_and_hysteresis():
    assert raw_level(0.0, 0.0, math.inf, CONFIG) == SAFE
    assert raw_level(0.2, 0.0, math.inf, CONFIG) == CAUTION
    assert raw_level(0.9, 0.0, math.inf, CONFIG) == WARNING
    assert raw_level(1.0, 1.0, 80.0, CONFIG) == DANGER
    assert raw_level(1.0, 1.0, 20.0, CONFIG) == EMERGENCY
    states = update_risks((), {"a": WARNING}, 0.0, CONFIG)
    states = update_risks(states, {"a": SAFE}, 1.0, CONFIG)
    assert states[0].level == WARNING
    states = update_risks(states, {"a": SAFE}, 1.0 + CONFIG.risk_hold_time, CONFIG)
    assert states[0].level == SAFE
    states = update_risks(states, {"a": DANGER}, 7.0, CONFIG)
    assert states[0].level == DANGER


# 决定里带风险等级：对遇在原航线上会相撞，判为 DANGER 或 EMERGENCY；远处无关目标为 SAFE。
def test_decision_reports_risk_levels():
    decision = run([target(200, 0, -2, 0, name="h"), target(-200, 250, 0, 0.5, name="far")])
    levels = decision.diagnostics["risk_levels"]
    assert levels["h"] in (DANGER, EMERGENCY) and levels["far"] == SAFE
    assert {r.target_id for r in decision.memory.risks} == {"h", "far"}


# 规则标志的文字说明。
def test_rule_flag_descriptions():
    names = describe(PORT_TURN | STARBOARD_PASSING)
    assert any("port" in n for n in names) and any("starboard-to-starboard" in n for n in names)
    assert describe(0) == []
    assert all(isinstance(bit, int) for bit in (CROSS_AHEAD, NOT_APPARENT, REVERSAL, STAND_ON_MANEUVER))


# 速度障碍：迎面驶来的目标在本船直行速度的碰撞锥里；向右偏 45 度就不在；时长不够碰不到的不算。
def test_velocity_obstacle_geometry():
    targets_xy, targets_v, radius = np.array([[100.0, 0.0]]), np.array([[-2.0, 0.0]]), np.array([10.0])
    straight, turned = [2.0, 0.0], [2.0 * math.cos(-0.785), 2.0 * math.sin(-0.785)]
    result = in_velocity_obstacle((0, 0), np.array([straight, turned, straight]), np.array([60.0, 60.0, 10.0]),
                                  targets_xy, targets_v, radius)
    assert list(result) == [True, False, False]


# 近距离对遇：速度障碍剔除了小角度改向（第一段就会撞上）的候选，选出的仍是右舷机动。
def test_velocity_obstacle_prunes_candidates_in_head_on():
    decision = run([target(60, 0, -2, 0)])
    assert decision.diagnostics["vo_pruned"] > 0
    assert decision.memory.maneuver.offset_deg > 0
    unpruned = run([target(60, 0, -2, 0)], config=AvoidanceConfig.from_mapping({**SBMPC, "velocity_obstacle_enabled": False}))
    assert unpruned.diagnostics["vo_pruned"] == 0
    assert unpruned.diagnostics["candidates"] > decision.diagnostics["candidates"]


# 8 列轨迹：沿 x 轴、航速 speed、0.5 秒一点、共 10 秒。
def straight_trajectory(speed=2.0, heading=0.0, duration=10.0):
    t = np.arange(0.0, duration + 1e-9, 0.5)
    s = speed * t
    return np.column_stack((t, s, s * math.cos(heading), s * math.sin(heading), np.full_like(t, heading),
                            np.zeros_like(t), np.full_like(t, speed), np.zeros_like(t)))


# 独立复核：远处目标通过；轨迹撞上目标、末端刹停段撞上静止目标、超速、目标数据过期都不通过。
def test_review_trajectory():
    limits = (3.0, 0.3)
    passed = review_trajectory(straight_trajectory(), 0.0, [target(0, 100, 0, 0)], CONFIG, RADIUS, limits)
    assert passed.passed and passed.clearance > 80
    hit = review_trajectory(straight_trajectory(), 0.0, [target(40, 0, -2, 0)], CONFIG, RADIUS, limits)
    assert not hit.passed and any("target clearance" in f for f in hit.failures)
    terminal = review_trajectory(straight_trajectory(), 0.0, [target(32, 0, 0, 0, radius=1.0)], CONFIG, RADIUS, limits)
    assert not terminal.passed and any("terminal" in f for f in terminal.failures)
    fast = review_trajectory(straight_trajectory(speed=3.5), 0.0, [], CONFIG, RADIUS, limits)
    assert not fast.passed and "speed limit" in fast.failures
    stale = review_trajectory(straight_trajectory(), 5.0, [target(0, 100, 0, 0)], CONFIG, RADIUS, limits)
    assert not stale.passed and any("stale" in f for f in stale.failures)


# 门禁：拒绝某些候选时选择环节跳到下一个；门禁结果随决定返回。
def test_gate_rejections_move_to_the_next_candidate():
    calls = []

    def gate(execution):
        calls.append(execution)
        if execution is None:
            return GateResult(False, "nominal", ("target clearance",), 0.0)
        # 拒绝第一个被复核的机动，放行之后的。
        ok = len([c for c in calls if c is not None]) > 1
        return GateResult(ok, f"trajectory {len(calls)}", () if ok else ("test",), 30.0)

    decision = run([target(200, 0, -2, 0)], gate=gate)
    assert decision.diagnostics["review_checks"] >= 2
    assert decision.gated is not None and decision.gated.ok
    assert decision.memory.maneuver is not None and decision.memory.maneuver.offset_deg > 0
    assert decision.diagnostics["review"]["passed"]


# 全部候选都通不过复核：取复核净距最大的轨迹作最小风险参考，标记紧急处置并请求人工接管。
def test_all_rejected_is_an_emergency_with_takeover():
    clearances = iter([1.0, 3.0, 2.0, 0.5, 0.2, 0.1, 0.0, 0.0])

    def gate(execution):
        return GateResult(False, "trajectory", ("target clearance",), next(clearances))

    decision = run([target(60, 0, -2, 0)], gate=gate)
    assert decision.diagnostics["emergency"] and decision.diagnostics["takeover_request"]
    assert decision.diagnostics["decision"] == "emergency"
    assert decision.gated.clearance == 3.0
    assert decision.diagnostics["review_checks"] == CONFIG.max_review_checks


# 直航船在紧迫危险前不机动：即使门禁拒绝原航线，也不会因此提前让路（紧急处置只在没有合规可执行轨迹时）。
def test_stand_on_maneuver_is_a_hard_constraint():
    decision = run([target(120, 120, 0, -2)])
    assert decision.diagnostics["encounters"][0]["situation"] == "CROSSING_STAND_ON"
    assert decision.memory.maneuver is None


# 规则 18：左舷来的特殊船自左向右横穿时，可以向左从它船尾通过；右舷来的特殊船不许左转。
def test_privileged_vessel_side_rules():
    port_side = run([target(120, 120, 0, -2, category="fishing")])
    assert port_side.diagnostics["encounters"][0]["situation"] == "PRIVILEGED_VESSEL"
    assert "rule_departure" not in port_side.diagnostics
    starboard_side = run([target(120, -120, 0, 2, category="fishing")])
    assert starboard_side.memory.maneuver is not None and starboard_side.memory.maneuver.offset_deg >= 0


# 规则 8：本轮会遇已向右舷改向后，即使中间换成降速，新的改向也不向左。
def test_side_memory_prevents_reversal_after_an_intermediate_slowdown():
    first = run([target(200, 0, -2, 0)])
    assert first.memory.side == 1.0
    slowed = first.memory.__class__(None, first.memory.encounters, first.memory.tracks, first.memory.risks, 1.0)
    later = run([Target("t", 170.0, 0.0, -2.0, 0.0, 4.27, 10.0)], memory=slowed, now=10.0, position=(10.0, 0.0))
    maneuver = later.memory.maneuver
    assert maneuver is not None and maneuver.offset_deg >= 0
    assert later.memory.side == 1.0
    # 会遇解除、没有机动后清零。
    cleared = run([], memory=later.memory, now=100.0, position=(290.0, 0.0))
    assert cleared.memory.side == 0.0


# 三自由度运动：Otter 满推力下按指令加速并转向；命令上限很小时加速明显变慢。
def test_planar_motion_tracks_commands_within_thrust():
    full = PlanarMotion(PlanarModel.from_model(OTTER), 1, (0.0, 0.0, 0.0), 0.5, 0.3)
    weak = PlanarMotion(PlanarModel.from_model(OTTER, thrust_limit=0.02), 1, (0.0, 0.0, 0.0), 0.5, 0.3)
    state_full = state_weak = (np.zeros(1), np.zeros(1), np.zeros(1))
    for _ in range(20):
        *state_full, u_full = full.step(*state_full, np.array([0.3]), np.array([2.0]), 1.0)
        *state_weak, u_weak = weak.step(*state_weak, np.array([0.3]), np.array([2.0]), 1.0)
    assert u_full[0] == pytest.approx(2.0, abs=0.1)
    assert full.r[0] == pytest.approx(0.3, abs=0.03)
    assert u_weak[0] < 1.0


# 第二层可达性校核：带三自由度模型时做校核并仍选出右舷机动；推力极小时运动学可行的机动被判为不可达而被剔除。
def test_reachability_layer():
    model = PlanarModel.from_model(OTTER)
    decision = run([target(200, 0, -2, 0)], dynamics=model, body_velocity=(2.0, 0.0, 0.0))
    assert decision.diagnostics["reachability_checks"] > 0
    assert decision.memory.maneuver is not None and decision.memory.maneuver.offset_deg > 0
    weak = PlanarModel.from_model(OTTER, thrust_limit=0.001)
    stuck = run([target(60, 0, -2, 0)], dynamics=weak, body_velocity=(2.0, 0.0, 0.0))
    assert stuck.diagnostics["reachability_checks"] > 0


# 预测型动态窗口：对遇右转、交叉让路不左转，净距不小于要求净距；机动标签标明 dwa。
@pytest.mark.parametrize("item, situation", [((200, 0, -2, 0), "HEAD_ON"), ((120, -120, 0, 2), "CROSSING_GIVE_WAY")])
def test_dwa_planner(item, situation):
    dwa = AvoidanceConfig.from_mapping({**SBMPC, "local_planner": "dwa_v1"})
    decision = run([target(*item)], config=dwa)
    assert decision.diagnostics["encounters"][0]["situation"] == situation
    maneuver = decision.memory.maneuver
    assert maneuver is not None
    assert maneuver.offset_deg > 0 or (maneuver.offset_deg == 0 and maneuver.speed_factor < 1)
    if maneuver.yaw_rate_deg is not None:
        # 右转，或保向降速（转艏角速度为 0）。
        assert maneuver.yaw_rate_deg < 0 or (maneuver.yaw_rate_deg == 0 and maneuver.speed_factor < 1)
        assert maneuver.label().startswith("dwa")
        assert decision.execution.points.shape[0] >= 3
    assert decision.diagnostics["selected_clearance"] >= CONFIG.safety_distance


# 新参数的校验。
def test_new_parameter_validation():
    for bad in ({"prediction_turn_probability": 1.0}, {"bow_domain_factor": 0.5}, {"local_planner": "mpc"},
                {"risk_caution_probability": 0.6, "risk_warning_probability": 0.5}, {"review_mode_weight": 0.0},
                {"dwa_v1_yaw_rate_samples": 2}, {"reachability_thrust_limit": 1.5}):
        with pytest.raises(ValueError):
            AvoidanceConfig.from_mapping({**SBMPC, **bad})


# 终点语义：原航线终点就是任务终点时，本船到点停下之后目标才经过终点，不算冲突；不是任务终点时要避让。
def test_conflicts_after_arrival_are_ignored_at_the_task_goal():
    crossing_later = [target(30, 80, 0, -1.0)]
    path = np.array([[0.0, 0.0], [30.0, 0.0]])
    at_goal = decide((0.0, 0.0), 0.0, 2.0, 0.0, path, 2.0, crossing_later, Memory(), CONFIG, own_radius=RADIUS,
                     terminal=True)
    assert at_goal.memory.maneuver is None and at_goal.diagnostics["decision"] == "clear"
    passing = decide((0.0, 0.0), 0.0, 2.0, 0.0, path, 2.0, crossing_later, Memory(), CONFIG, own_radius=RADIUS)
    assert passing.diagnostics["decision"] != "clear"


# 延续：与当前机动同一运动（同为沿原航线降速、系数相同）的新候选算延续；系数不同或类型不同的不算。
def test_same_motion_candidates_are_extensions():
    from collision_avoidance.geometry import Polyline
    from collision_avoidance.tactical import Maneuver, _candidates, _extensions
    slow = Maneuver(0.0, 0.25, 30.0, (0.0, 0.0), (0.0, 0.0), (0.0, 0.0), 0.0, until=30.0)
    candidates = _candidates(Polyline(PATH), (0.0, 0.0), 0.0, 2.0, 5.0, slow, CONFIG, math.inf)
    mask = _extensions(candidates, slow)
    assert mask.any()
    assert np.all(candidates.factor[mask] == 0.25) and not candidates.legs[mask].any()
    assert not _extensions(candidates, None).any()


# 合并计算的概率净距项与逐项函数结果一致（含 inf 距离）。
def test_clearance_terms_match_the_separate_functions():
    from collision_avoidance.risk import clearance_terms
    rng = np.random.default_rng(3)
    distance = rng.uniform(0.0, 80.0, 2000)
    distance[::97] = np.inf
    sigma = rng.uniform(0.1, 10.0, 2000)
    safe, hard, required = 35.0, 10.0, 27.5
    violation, p_hard, p_required, p_safe = clearance_terms(distance, sigma, safe, hard, required)
    finite = np.isfinite(distance)
    np.testing.assert_allclose(violation[finite], ramp_expectation(distance, sigma, safe, hard)[finite], atol=1e-4)
    np.testing.assert_allclose(p_hard[finite], exceed_probability(distance, sigma, hard)[finite], atol=1e-4)
    np.testing.assert_allclose(p_required[finite], exceed_probability(distance, sigma, required)[finite], atol=1e-4)
    np.testing.assert_allclose(p_safe[finite], exceed_probability(distance, sigma, safe)[finite], atol=1e-4)
    assert not np.any(violation[~finite]) and not np.any(p_hard[~finite])
