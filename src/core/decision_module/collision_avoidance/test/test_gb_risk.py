# GB/T 46851 附录 A 的碰撞风险等级（T(DCRC)、T(DCQS) 的数值求解）、附录 B/C 的安全会遇距离与局面扇区，
# 以及默认局部规划在直航时按国标口径出手、仍在安全会遇距离外通过。
"""GB/T 46851 risk levels, safe distance of approach and the stand-on vessel."""
import math

import numpy as np

from collision_avoidance import AvoidanceConfig, Kinematics, Memory, Polyline, Target, decide
from collision_avoidance.encounters import sector_of
from collision_avoidance.gb_risk import CLOSE_QUARTERS, COLLISION_RISK, NEVER, NO_RISK, latest_turn, level_of

CONFIG = AvoidanceConfig.from_mapping({})
RADIUS = 1.25
ROUTE = np.array([[0.0, 0.0], [600.0, 0.0]])


# 原航线：船位接上它在航线上的投影点之后的部分（与决策节点一样，规划给出的航线从船位附近开始）。
def nominal(position):
    x = min(max(float(position[0]), ROUTE[0, 0]), ROUTE[-1, 0])
    return np.vstack((position, (x, 0.0), ROUTE[-1]))


def head_on(range_m, step=1.0, horizon=180.0):
    relative = np.arange(0.0, horizon + 1e-9, step)
    tx = (range_m - 2.0 * relative)[None, :]
    return tx, np.zeros_like(tx), relative


# 对遇：初始改向角小、界限大的 T(DCRC) 早于最大改向角的 T(DCQS)；距离越近两者越小，近到一定程度为负（已来不及）；
# 保向保速就能远远驶过时为 NEVER。
def test_latest_turn_orders_dcrc_before_dcqs():
    tx, ty, relative = head_on(400.0)
    t_rc = latest_turn((0, 0), 0.0, 2.0, tx, ty, relative, [40.0], math.radians(20.0), 0.3)[0]
    t_qs = latest_turn((0, 0), 0.0, 2.0, tx, ty, relative, [30.0], math.radians(90.0), 0.3)[0]
    assert 0.0 <= t_rc < t_qs < 100.0
    near = latest_turn((0, 0), 0.0, 2.0, *head_on(60.0), [40.0], math.radians(20.0), 0.3)[0]
    assert near == -1.0
    passing = latest_turn((0, 0), 0.0, 2.0, tx, ty + 80.0, relative, [40.0], math.radians(20.0), 0.3)[0]
    assert passing == NEVER


# 表 A.2：没到 T(DCRC) 为无危险，两个临界时刻之间为碰撞危险，过了 T(DCQS) 为紧迫局面。
def test_levels():
    assert level_of(NEVER, NEVER) == NO_RISK and level_of(12.0, 40.0) == NO_RISK
    assert level_of(0.0, 10.0) == COLLISION_RISK and level_of(-1.0, -1.0) == CLOSE_QUARTERS


# 附录 C 扇区与附录 B 结构的安全会遇距离：交叉、正横按过首/过尾放大，对遇不放大；目标船越长越大。
def test_sectors_and_safe_distance():
    assert sector_of("CROSSING_GIVE_WAY", math.radians(-30.0)) == "right_crossing"
    assert sector_of("CROSSING_GIVE_WAY", math.radians(-90.0)) == "right_abeam"
    assert sector_of("CROSSING_STAND_ON", math.radians(30.0)) == "left_crossing"
    assert sector_of("HEAD_ON", 0.1) == "head_on"
    base = CONFIG.safety_distance
    assert CONFIG.sda("head_on", 8.0) == base
    assert CONFIG.sda("right_crossing", 8.0, ahead=True) > CONFIG.sda("right_crossing", 8.0) > base
    assert CONFIG.sda("head_on", 100.0) > CONFIG.sda("head_on", 30.0) > CONFIG.sda("head_on", 8.0)
    assert CONFIG.initial_turn("right_abeam") == 60.0 and CONFIG.initial_turn("head_on") == CONFIG.apparent_course_deg


def run(targets, memory=Memory(), now=0.0, position=(0.0, 0.0), heading=0.0, speed=2.0):
    path = nominal(position)
    return decide(position, heading, speed, now, path, 2.0, targets, memory, CONFIG, own_radius=RADIUS,
                  kinematics=Kinematics())


# 决策给出各目标的国标风险等级与避让重点船。
def test_decision_reports_gb_levels():
    decision = run([Target("t", 200.0, 0.0, -2.0, 0.0, 4.27, 0.0)])
    info = decision.diagnostics["gb"]["t"]
    assert info["level"] in (NO_RISK, COLLISION_RISK, CLOSE_QUARTERS) and info["sda"] >= CONFIG.safety_distance
    assert decision.diagnostics["gb_key_ship"] == "t"


# 左舷交叉、本船直航、对方不让路（行动不协调）：开始时保向保速；到了国标的出手点才机动，向右，且在安全会遇距离外通过。
def test_stand_on_acts_late_and_keeps_safe_distance():
    position, heading, memory, speed = np.array([0.0, 0.0]), 0.0, Memory(), 2.0
    first_action, clearances = None, []
    for step in range(260):
        now = float(step)
        target = Target("t", 160.0, 160.0 - 2.0 * now, 0.0, -2.0, 4.27, now)
        decision = run([target], memory, now, tuple(position), heading, speed)
        memory = decision.memory
        if memory.maneuver is not None and first_action is None:
            first_action = (now, memory.maneuver)
        execution = decision.execution
        line = Polyline(nominal(position) if execution is None or execution.points is None
                        else execution.points)
        s, _ = line.project(position)
        goal = line.point_at(min(line.length, s + 5.0))
        direction = goal - position
        if position[0] >= ROUTE[-1, 0] - 2.0 or np.linalg.norm(direction) < 1.0:
            break
        heading = math.atan2(direction[1], direction[0])
        factor = 1.0 if execution is None else execution.speed_factor
        position = position + speed * factor * np.array([math.cos(heading), math.sin(heading)])
        clearances.append(math.hypot(target.x - position[0], target.y - position[1]) - 4.27 - RADIUS)
    assert first_action is not None and first_action[0] > 20.0
    assert first_action[1].offset_deg >= 0.0
    assert min(clearances) >= CONFIG.sda("left_crossing", 8.54) - 1.0
