# 10-22 晚的速度障碍局部规划（local_planner: vo_v1，现只作对照）：会遇状态机（DCPA/TCPA 门槛）+ 速度障碍选避让速度 + 预测型动态窗口推演评价。
# 典型会遇下的首次决定，以及“转出 → 平行 → 回航线”的完整过程。
"""Velocity-obstacle planner vo_v1 (comparison only): first decisions and a full encounter."""
import math

import numpy as np

from collision_avoidance import AvoidanceConfig, Kinematics, Memory, Target, decide

CONFIG = AvoidanceConfig.from_mapping({"local_planner": "vo_v1"})
PATH = np.array([[0.0, 0.0], [400.0, 0.0]])
RADIUS = 1.25


def target(x, y, vx, vy, radius=4.27, name="t", stamp=0.0, category=""):
    return Target(name, x, y, vx, vy, radius, stamp, "", category)


def run(targets, memory=Memory(), config=CONFIG, now=0.0, position=(0.0, 0.0), heading=0.0, speed=2.0):
    path = np.vstack((position, PATH[1:]))
    return decide(position, heading, speed, now, path, 2.0, targets, memory, config, own_radius=RADIUS,
                  kinematics=Kinematics())


# 选这套方法时概率特性、速度障碍、三自由度校核都开。
def test_defaults():
    assert CONFIG.local_planner == "vo_v1" and CONFIG.velocity_obstacle_enabled and CONFIG.reachability_enabled
    assert CONFIG.encounter_dcpa_factor >= 1.0 and CONFIG.encounter_tcpa > 0


# 对遇：保持向右舷改向的航向（相对航线至少 30° + 余量），执行折线是从船位沿该航向的一条直线。
def test_head_on_holds_a_starboard_course():
    decision = run([target(200, 0, -2, 0)])
    assert decision.diagnostics["encounters"][0]["situation"] == "HEAD_ON"
    maneuver = decision.memory.maneuver
    assert maneuver is not None and maneuver.mode == "hold"
    assert maneuver.offset_deg >= CONFIG.apparent_course_deg + CONFIG.apparent_margin_deg
    assert "rule_departure" not in decision.diagnostics
    points = decision.execution.points
    np.testing.assert_allclose(points[0], (0.0, 0.0))
    assert len(points) == 2 and points[1, 1] < 0.0


# 右舷交叉、本船让路：不左转（向右或降速一半以下），预测净距不小于要求净距。
def test_crossing_give_way_no_port_turn():
    decision = run([target(120, -120, 0, 2)])
    assert decision.diagnostics["encounters"][0]["situation"] == "CROSSING_GIVE_WAY"
    maneuver = decision.memory.maneuver
    assert maneuver is not None and (maneuver.offset_deg > 0 or maneuver.speed_factor <= 0.5)
    assert decision.diagnostics["selected_clearance"] >= CONFIG.safety_distance
    assert "rule_departure" not in decision.diagnostics


# 左舷交叉、本船直航：紧迫危险之前保向保速。
def test_stand_on_keeps_course_and_speed():
    decision = run([target(120, 120, 0, -2)])
    assert decision.diagnostics["encounters"][0]["situation"] == "CROSSING_STAND_ON"
    assert decision.memory.maneuver is None and decision.execution is None


# 会遇进入看 DCPA/TCPA：从 1.2 倍期望距离处通过的对遇船也进入会遇（门槛 1.5 倍）；远远通过的不进入，也不机动。
def test_encounter_entry_uses_cpa_gate():
    safe = CONFIG.safe_radius(RADIUS, 4.27)
    near = run([target(200, -1.2 * safe, -2, 0)])
    assert "t" in near.diagnostics["risky"]
    far = run([target(200, -4.0 * safe, -2, 0)])
    assert far.memory.maneuver is None and far.diagnostics["risky"] == []


# 简化的闭环：本船沿执行折线（或原航线）以计划航速行驶、转艏不受限，每秒决定一次。
def simulate(plans, seconds=240.0, speed=2.0):
    position, heading, memory = np.array([0.0, 0.0]), 0.0, Memory()
    modes, offsets, distances = [], [], []
    for step in range(int(seconds)):
        now = float(step)
        targets = [Target(name, x + vx * now, y + vy * now, vx, vy, 4.27, now) for name, x, y, vx, vy in plans]
        decision = decide(tuple(position), heading, speed, now, np.vstack((position, PATH[1:])), speed, targets, memory,
                          CONFIG, own_radius=RADIUS, kinematics=Kinematics())
        memory = decision.memory
        maneuver = memory.maneuver
        modes.append(None if maneuver is None else maneuver.mode)
        if maneuver is not None and maneuver.mode == "hold":
            offsets.append(maneuver.offset_deg)
        execution = decision.execution
        goal = PATH[1] if execution is None or execution.points is None else execution.points[1]
        direction = goal - position
        if np.linalg.norm(direction) < 1.0:
            break
        heading = math.atan2(direction[1], direction[0])
        factor = 1.0 if execution is None else execution.speed_factor
        position = position + speed * factor * np.array([math.cos(heading), math.sin(heading)])
        distances.append(min(math.hypot(t.x - position[0], t.y - position[1]) - 4.27 - RADIUS for t in targets))
    return modes, offsets, min(distances)


# 对遇的完整过程：先向右舷保持航向，让开后改为平行航线，驶过后回到航线；始终不向左，净距不小于要求净距。
def test_head_on_turn_out_parallel_and_return():
    modes, offsets, clearance = simulate([("t", 300.0, 0.0, -2.0, 0.0)])
    assert offsets and offsets[0] > 0 and min(offsets) >= 0.0
    assert "return" in modes or modes[-1] is None
    first_hold = modes.index("hold")
    assert all(m is None for m in modes[:first_hold])
    assert clearance >= CONFIG.safety_distance
    assert modes[-1] in (None, "return")


# 回航线要等让路对象驶过：对遇船还在前方接近时不回航线。
def test_no_return_before_passing():
    modes, _, _ = simulate([("t", 300.0, 0.0, -2.0, 0.0)], seconds=60.0)
    assert "return" not in modes
