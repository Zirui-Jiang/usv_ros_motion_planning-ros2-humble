# 战术避碰决定测试：本船在原点、沿 x 轴向东 2 米/秒，按典型会遇局面检查选出的机动及其净距、规则与保持逻辑。
"""Decisions of the tactical layer in canonical COLREGs encounters."""
import math

import numpy as np
import pytest

from collision_avoidance import AvoidanceConfig, Kinematics, Maneuver, Memory, Target, advance, decide

# 这些用例针对候选机动推演（sbmpc）和确定值预测；默认的预测型动态窗口与概率风险另有用例（test_report_chain.py）。
SBMPC = {"local_planner": "sbmpc", "prediction_turn_probability": 0.0, "position_sigma": 0.0, "speed_sigma": 0.0,
         "course_sigma_deg": 0.0, "bow_domain_factor": 1.0}
CONFIG = AvoidanceConfig.from_mapping(SBMPC)
PATH = np.array([[0.0, 0.0], [300.0, 0.0]])
RADIUS = 1.25


def target(x, y, vx, vy, radius=4.27, name="t"):
    return Target(name, x, y, vx, vy, radius, 0.0)


# 原航线首点是船位（与规划进程里一样），之后沿 x 轴到 (300, 0)。
def run(targets, memory=Memory(), config=CONFIG, now=0.0, position=(0.0, 0.0), heading=0.0, speed=2.0, **kwargs):
    path = np.vstack((position, PATH[1:]))
    return decide(position, heading, speed, now, path, 2.0, targets, memory, config, own_radius=RADIUS,
                  kinematics=Kinematics(), **kwargs)


def offset(decision):
    return decision.memory.maneuver.offset_deg if decision.memory.maneuver else 0.0


# 对遇：右转，明显改向（不小于 30 度），左舷对左舷通过，选中机动的预测净距不小于期望净距。
@pytest.mark.parametrize("lateral", [0.0, 6.0, -6.0])
def test_head_on_turns_to_starboard(lateral):
    decision = run([target(200, lateral, -2, 0)])
    assert decision.diagnostics["encounters"][0]["situation"] == "HEAD_ON"
    assert offset(decision) >= 30.0
    assert decision.diagnostics["selected_clearance"] >= CONFIG.safety_distance
    assert decision.execution is not None and decision.execution.points.shape[1] == 2
    # 执行折线首点是船位，第二点是右舷（南侧）的避让点。
    np.testing.assert_allclose(decision.execution.points[0], (0.0, 0.0))
    assert decision.execution.points[1, 1] < -5.0


# 右舷交叉、本船让路：不左转，从对方船尾通过（预测中不横越其船首），净距足够。
def test_crossing_give_way_passes_astern():
    decision = run([target(120, -120, 0, 2)])
    assert decision.diagnostics["encounters"][0]["situation"] == "CROSSING_GIVE_WAY"
    maneuver = decision.memory.maneuver
    assert maneuver is not None and (maneuver.offset_deg > 0 or maneuver.speed_factor < 1.0)
    assert decision.diagnostics["selected_clearance"] >= CONFIG.safety_distance


# 左舷交叉、本船直航：紧迫危险之前保向保速（不机动），即使原航线预测会相撞。
def test_crossing_stand_on_keeps_course_until_emergency():
    decision = run([target(120, 120, 0, -2)])
    assert decision.diagnostics["encounters"][0]["situation"] == "CROSSING_STAND_ON"
    assert decision.memory.maneuver is None and decision.execution is None
    assert decision.diagnostics["nominal_clearance"] < 0
    assert decision.diagnostics["emergencies"] == {"t": False}


# 直航船紧迫危险（规则 17(b)）：自行避让，且不向左转（17(c)）。
def test_stand_on_acts_in_emergency_without_turning_to_port():
    encounter = run([target(120, 120, 0, -2)]).memory
    # 目标已在左前方 40 米、约 20 秒后相遇：局面仍是直航，但已紧迫。
    decision = run([target(40, 40, 0, -2)], memory=encounter)
    assert decision.diagnostics["emergencies"] == {"t": True}
    maneuver = decision.memory.maneuver
    assert maneuver is not None and maneuver.offset_deg >= 0.0
    assert decision.diagnostics["selected_clearance"] > CONFIG.hard_distance


# 追越慢船：本船让路，保持足够横距。
def test_overtaking_keeps_clear():
    decision = run([target(50, 0, 0.8, 0)])
    assert decision.diagnostics["encounters"][0]["situation"] == "OVERTAKING"
    assert decision.memory.maneuver is not None
    assert decision.diagnostics["selected_clearance"] >= CONFIG.safety_distance


# 起步时（实际航速 0）前方偏左有同向慢船：按计划航速判为追越（本船让路），不因此刻静止判成交叉直航。
def test_encounter_is_classified_with_the_intended_motion_when_starting():
    decision = run([target(75, 8, 0.72, -0.14)], speed=0.0)
    assert decision.diagnostics["encounters"][0]["situation"] == "OVERTAKING"


# 被快船追越：紧迫之前保向保速。
def test_being_overtaken_stands_on():
    decision = run([target(-100, 0, 3.5, 0)])
    assert decision.diagnostics["encounters"][0]["situation"] == "OVERTAKEN"
    assert decision.memory.maneuver is None


# 无碰撞危险：直接沿原航线，走预筛快速路径，不生成会遇记录。
def test_clear_target_needs_no_maneuver():
    decision = run([target(120, -200, 0, 2)])
    assert decision.diagnostics["decision"] == "clear"
    assert decision.execution is None and decision.memory.maneuver is None and decision.memory.encounters == ()


# 静止目标挡在航线上：绕开且保持期望净距，静止物不分会遇局面。
def test_static_target_is_avoided():
    decision = run([target(100, 0, 0, 0)])
    assert decision.diagnostics["encounters"][0]["situation"] == "STATIC"
    assert decision.memory.maneuver is not None
    assert decision.diagnostics["selected_clearance"] >= CONFIG.safety_distance - 1.0


# 规则 2(b)：右舷被静态障碍挡住（复核不通过）时，对遇也可以左转或减速避让，不会硬闯。
def test_blocked_starboard_side_allows_alternative():
    def static_ok(points):
        return bool(np.all(points[:, 1] >= -1.0))
    decision = run([target(200, 0, -2, 0)], static_ok=static_ok)
    maneuver = decision.memory.maneuver
    assert maneuver is not None and maneuver.offset_deg <= 0.0
    assert decision.diagnostics["static_checks"] >= 1


# 关闭规则时只按安全与代价选，仍能避开对遇目标。
def test_rules_disabled_still_avoids():
    config = AvoidanceConfig.from_mapping({**SBMPC, "colregs_enabled": False})
    decision = run([target(200, 0, -2, 0)], config=config)
    assert decision.diagnostics["encounters"][0]["situation"] == "STATIC"
    assert decision.memory.maneuver is not None
    assert decision.diagnostics["selected_clearance"] >= CONFIG.safety_distance


# 机动保持：刚开始的机动在 commit_time 内保持；之后在不更好时继续；原航线无冲突后恢复。
def test_maneuver_is_kept_then_resumed():
    first = run([target(200, 0, -2, 0)])
    maneuver = first.memory.maneuver
    kept = run([target(196, 0, -2, 0)], memory=first.memory, now=1.0, position=(2.0, -0.5), heading=-0.3)
    assert kept.diagnostics["decision"] == "commit" and kept.memory.maneuver.started == maneuver.started
    # 目标已驶过本船并远去：恢复原航线。
    done = run([target(-80, 0, -2, 0)], memory=first.memory, now=60.0, position=(110.0, -30.0), heading=0.0)
    assert done.diagnostics["decision"] == "resume" and done.memory.maneuver is None


# 机动推进：越过避让点进入回归段，越过回归点结束；沿原航线降速到时恢复。
def test_advance_phases():
    maneuver = Maneuver(30.0, 1.0, 30.0, (0.0, 0.0), (50.0, -30.0), (100.0, 0.0), 0.0)
    assert advance(maneuver, (10.0, -5.0), 5.0, 5.0).phase == 0
    assert advance(maneuver, (52.0, -29.0), 30.0, 5.0).phase == 1
    assert advance(maneuver, (101.0, 0.0), 60.0, 5.0) is None
    slow = Maneuver(0.0, 0.5, 30.0, (0.0, 0.0), (0.0, 0.0), (0.0, 0.0), 0.0, until=30.0)
    assert advance(slow, (10.0, 0.0), 29.0, 5.0) is slow
    assert advance(slow, (10.0, 0.0), 30.0, 5.0) is None


# 船已偏到航线南侧 25 米（例如上一个机动中途）：改向角以航线方向（东）为基准，右转候选的避让点仍在南侧，
# 不能按“接回航线那一段”（朝北）算，否则右转会变成朝航线另一侧转。
def test_offsets_are_relative_to_the_route_when_off_track():
    path = np.array([[60.0, -25.0], [65.0, 0.0], [300.0, 0.0]])
    decision = decide((60.0, -25.0), 0.0, 2.0, 0.0, path, 2.0, [target(200, -20, -2, 0)], Memory(), CONFIG,
                      own_radius=RADIUS, kinematics=Kinematics())
    maneuver = decision.memory.maneuver
    assert maneuver is not None and maneuver.offset_deg > 0
    assert maneuver.waypoint[1] < -25.0 and maneuver.waypoint[0] > 60.0


# 航路模式：回归点不越过 rejoin_limit（下一个必经航点）。
def test_rejoin_limit_is_respected():
    decision = run([target(200, 0, -2, 0)], rejoin_limit=120.0)
    assert decision.memory.maneuver is not None
    assert decision.memory.maneuver.rejoin[0] <= 120.0 + 1e-6


# 多目标：对遇与右舷交叉同时存在时两条都保持期望净距。
def test_two_targets():
    decision = run([target(220, 0, -2, 0, name="h"), target(110, -100, 0, 2, name="c")])
    situations = {e["id"]: e["situation"] for e in decision.diagnostics["encounters"]}
    assert situations["h"] == "HEAD_ON"
    assert decision.memory.maneuver is not None
    assert decision.diagnostics["selected_clearance"] >= CONFIG.safety_distance - 2.0


# 规则 18：从左舷来的帆船，本船不能当直航船，要让路、不横越其船首、不左转。
def test_privileged_vessel_from_port_is_given_way():
    sailing = Target("s", 120, 120, 0, -2, 4.27, 0.0, "", "sailing")
    decision = run([sailing])
    assert decision.diagnostics["encounters"][0]["situation"] == "PRIVILEGED_VESSEL"
    maneuver = decision.memory.maneuver
    assert maneuver is not None and maneuver.offset_deg >= 0
    assert decision.diagnostics["selected_clearance"] >= CONFIG.safety_distance


# 规则 19：能见度不良时，左前方来的船也要避让（没有直航船），且不向左转；右舷正横后赶上来的船，不朝它（向右）转。
def test_restricted_visibility_turn_restrictions():
    fog = AvoidanceConfig.from_mapping({**SBMPC, "restricted_visibility": True})
    ahead = run([target(120, 120, 0, -2)], config=fog)
    assert ahead.diagnostics["encounters"][0]["situation"] == "RESTRICTED_VISIBILITY"
    assert ahead.memory.maneuver is not None and ahead.memory.maneuver.offset_deg >= 0
    # 右舷正横后约 120 度、3.5 米/秒航向 30 度追上来，40 秒后在 (80, 0) 相撞。
    speed, course = 3.5, math.radians(30.0)
    behind = run([target(80 - 140 * math.cos(course), -140 * math.sin(course), speed * math.cos(course),
                         speed * math.sin(course))], config=fog)
    maneuver = behind.memory.maneuver
    assert behind.diagnostics["encounters"][0]["situation"] == "RESTRICTED_VISIBILITY"
    assert maneuver is not None and maneuver.offset_deg <= 0


# 漏检：机动进行中目标在一帧里缺失（快照未过期），按上次快照外推继续保持机动，不当成目标消失而恢复原航线。
def test_missed_detection_keeps_the_maneuver():
    first = run([target(200, 0, -2, 0)])
    assert first.memory.maneuver is not None and first.memory.tracks
    missed = run([], memory=first.memory, now=1.0, position=(2.0, -0.4), heading=-0.2)
    assert missed.memory.maneuver is not None and missed.memory.maneuver.started == first.memory.maneuver.started
    gone = run([], memory=first.memory, now=CONFIG.target_timeout + 0.5, position=(4.0, -1.0), heading=-0.3)
    assert gone.memory.maneuver is None


# 机动中途不改到另一舷：已在右转避让时，左转候选被重罚。
def test_no_side_reversal_during_a_maneuver():
    first = run([target(200, 0, -2, 0)])
    moved = Target("t", 184.0, 0.0, -2.0, 0.0, 4.27, 8.0)
    later = run([moved], memory=first.memory, now=8.0, position=(16.0, -6.0), heading=-0.4)
    assert later.memory.maneuver is not None and later.memory.maneuver.offset_deg > 0


# 鲁棒性：随机与退化输入（目标与本船重合、本船静止、航线只剩一点、50 个目标）都不抛异常，返回合法决定。
def test_decide_is_robust_to_random_and_degenerate_inputs():
    rng = np.random.default_rng(7)
    for trial in range(60):
        count = int(rng.integers(0, 50 if trial % 10 == 0 else 4))
        targets = [Target(f"r{i}", *rng.uniform(-300, 300, 2), *rng.uniform(-4, 4, 2), float(rng.uniform(0, 20)),
                          float(rng.uniform(-1.5, 0.0)), "", str(rng.choice(["", "sailing", "anchored", "weird"])))
                   for i in range(count)]
        position = tuple(rng.uniform(-50, 50, 2))
        path = np.vstack((position, rng.uniform(-300, 300, (int(rng.integers(0, 4)), 2))))
        decision = decide(position, float(rng.uniform(-4, 4)), float(rng.uniform(0, 3)), 0.0, path,
                          float(rng.uniform(0.1, 3)), targets, Memory(), CONFIG, own_radius=RADIUS)
        assert isinstance(decision.memory, Memory)
        assert decision.execution is None or np.isfinite(decision.execution.points if decision.execution.points
                                                         is not None else [0.0]).all()
    collocated = decide((0, 0), 0.0, 0.0, 0.0, np.array([[0.0, 0.0], [100.0, 0.0]]), 2.0,
                        [target(0, 0, 1, 0)], Memory(), CONFIG, own_radius=RADIUS)
    assert isinstance(collocated.memory, Memory)


# 一次完整评估（有冲突）也应在可接受时间内完成；阈值放宽，只防止数量级回退。
def test_decision_time_is_bounded():
    decision = run([target(200, 0, -2, 0)])
    assert decision.diagnostics["candidates"] > 50
    assert decision.diagnostics["elapsed_ms"] < 3000.0
