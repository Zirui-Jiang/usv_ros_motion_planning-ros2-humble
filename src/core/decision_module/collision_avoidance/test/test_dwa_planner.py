# 默认局部规划（local_planner: dwa，报告 4.5 VO + Predictive DWA）：典型会遇下的首次决定（偏置平行航线的舷别、横距、
# 规则与净距），以及“转出 → 平行 → 驶过让清后转回”的完整过程只做一次机动、不向左、净距不小于要求净距。
"""Default report-chain planner (VO screening + predictive dynamic window)."""
import math

import numpy as np

from collision_avoidance import AvoidanceConfig, Kinematics, Memory, Polyline, Target, decide
from collision_avoidance.dwa_planner import _Shape, turn_segment

CONFIG = AvoidanceConfig.from_mapping({})
ROUTE = np.array([[0.0, 0.0], [400.0, 0.0]])
RADIUS = 1.25


# 原航线：船位接上它在航线上的投影点之后的部分（与决策节点一样，规划给出的航线从船位附近开始）。
def nominal(position):
    x = min(max(float(position[0]), ROUTE[0, 0]), ROUTE[-1, 0])
    return np.vstack((position, (x, 0.0), ROUTE[-1]))


def target(x, y, vx, vy, radius=4.27, name="t", stamp=0.0, category=""):
    return Target(name, x, y, vx, vy, radius, stamp, "", category)


# 原航线：船位接上整条航线（与决策节点一样，缓存的航线不随机动改变）。
def run(targets, memory=Memory(), config=CONFIG, now=0.0, position=(0.0, 0.0), heading=0.0, speed=2.0):
    path = nominal(position)
    return decide(position, heading, speed, now, path, 2.0, targets, memory, config, own_radius=RADIUS,
                  kinematics=Kinematics())


# 默认就是这套方法；速度障碍预筛与三自由度校核都开。
def test_defaults():
    assert CONFIG.local_planner == "dwa" and CONFIG.velocity_obstacle_enabled and CONFIG.reachability_enabled
    assert 0 < CONFIG.dwa_breach_probability <= CONFIG.dwa_keep_probability
    assert min(CONFIG.dwa_offset_angles_deg) >= CONFIG.apparent_course_deg


# 偏出段：横距从 0 到 D，末端与航线平行；峰值角不超过给定值；横距很小时降低峰值角而不过冲。
def test_turn_segment_reaches_offset_parallel():
    radius = 2.0 / CONFIG.dwa_turn_rate
    xs, ds, peak = turn_segment(0.0, 0.0, -40.0, math.radians(40.0), radius, CONFIG.dwa_smooth)
    assert abs(ds[-1] + 40.0) < 1.0 and peak <= math.radians(40.0) + 1e-6
    assert np.all(np.diff(xs) > 0)
    xs, ds, peak = turn_segment(0.0, 0.0, -3.0, math.radians(40.0), radius, CONFIG.dwa_smooth)
    assert ds.min() >= -3.5 and peak < math.radians(40.0)


# 偏置航线：平行段在给定弧长处开始转回，回到航线后接原航线其余部分；放不下回归段时为 None。
def test_offset_polyline_returns_to_route():
    route = Polyline(ROUTE)
    frame = (0.0, 0.0, 0.0)
    shape = _Shape(frame, 0.0, -30.0, math.radians(40.0), math.radians(25.0), 25.0, CONFIG.dwa_smooth)
    points, s_back, s_end, back_point, end_point = shape.polyline(route, frame, (0.0, 0.0), 200.0, route.length)
    assert abs(s_back - 200.0) < 1e-6 and s_end > s_back
    assert abs(back_point[1] + 30.0) < 1e-6 and abs(end_point[1]) < 1e-6
    assert points[:, 1].min() < -29.0 and abs(points[-1, 1]) < 1e-6 and points[-1, 0] == 400.0
    assert shape.polyline(route, frame, (0.0, 0.0), 200.0, 120.0) is None


# 对遇：向右舷偏置（改向角为正、横距为负），通过方式合规，执行折线先偏右、最后回到航线。
def test_head_on_offsets_to_starboard():
    decision = run([target(200, 0, -2, 0)])
    assert decision.diagnostics["encounters"][0]["situation"] == "HEAD_ON"
    maneuver = decision.memory.maneuver
    assert maneuver is not None and maneuver.mode == "offset"
    assert maneuver.offset_deg > 0 and maneuver.lateral < 0
    assert "rule_departure" not in decision.diagnostics and not decision.diagnostics.get("emergency")
    points = decision.execution.points
    np.testing.assert_allclose(points[0], (0.0, 0.0))
    assert points[:, 1].min() < 0.0 and abs(points[-1, 1]) < 1e-6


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


# 局面按两船位置和本船实际运动的方向定（静止时用艏向），不按航线方向：船停在起点、艏向正北，航线却向东北，正前方来船
# 对驶是对遇（按航线方向它在左舷 45°，会被判成交叉直航）。
def test_encounter_uses_the_heading_not_the_route():
    path = np.array([[0.0, 0.0], [0.0, 0.0], [300.0, 300.0]])
    decision = decide((0.0, 0.0), math.pi / 2, 0.0, 0.0, path, 2.0, [target(0, 100, 0, -2)], Memory(), CONFIG,
                      own_radius=RADIUS, kinematics=Kinematics())
    encounter = decision.diagnostics["encounters"][0]
    assert encounter["situation"] == "HEAD_ON" and encounter["bearing_deg"] == 0.0


# 实际运动方向：船体系速度（含横漂）的方向，即艏向 + 漂角；没有速度或航速太低时用艏向。
def test_motion_course_is_the_velocity_direction():
    from collision_avoidance.dwa_planner import _motion_course
    assert abs(_motion_course(0.5, (2.0, -2.0, 0.0), 0.3) - (0.5 - math.pi / 4)) < 1e-9
    assert _motion_course(0.5, (0.1, 0.0, 0.0), 0.3) == 0.5
    assert _motion_course(0.5, None, 0.3) == 0.5


# 艏向此刻偏左 20°（来回摆或横漂），船实际仍向东走：正前方对驶的船按实际运动方向是对遇；按此刻艏向会被判成右舷交叉。
def test_encounter_uses_the_motion_not_a_swinging_heading():
    ahead = [target(200, 0, -2, 0)]
    heading = math.radians(20.0)
    velocity = (2.0 * math.cos(heading), -2.0 * math.sin(heading), 0.0)      # 船体系：向东 2 米/秒
    for config, situation in ((CONFIG, "HEAD_ON"),
                              (AvoidanceConfig.from_mapping({"encounter_reference": "heading"}), "CROSSING_GIVE_WAY")):
        decision = decide((0.0, 0.0), heading, 2.0, 0.0, nominal((0.0, 0.0)), 2.0, ahead, Memory(), config,
                          own_radius=RADIUS, kinematics=Kinematics(), body_velocity=velocity)
        assert decision.diagnostics["encounters"][0]["situation"] == situation


# 目标第一拍没有速度（按静止物）时可能向左偏；下一拍判成对遇，舷别锁定作废、改为向右（规则 14），不再一直向左。
def test_side_lock_released_when_a_static_target_turns_out_head_on():
    first = run([target(200, -3, 0, 0)])
    assert first.diagnostics["encounters"][0]["situation"] == "STATIC"
    assert first.memory.maneuver is not None and first.memory.maneuver.lateral > 0
    second = run([target(196, -3, -2, 0, stamp=2.0)], first.memory, now=2.0, position=(4.0, 0.2))
    assert second.diagnostics["encounters"][0]["situation"] == "HEAD_ON"
    assert second.diagnostics.get("side_rebased") and second.memory.maneuver.lateral < 0


# 远远通过的目标不进入会遇，也不机动；没有目标时偏离航线就平滑回去。
def test_clear_and_smooth_return():
    far = run([target(200, -150, -2, 0)])
    assert far.memory.maneuver is None and far.execution is None and far.diagnostics["decision"] == "clear"
    back = run([], position=(50.0, -40.0))
    assert back.memory.maneuver is not None and back.memory.maneuver.mode == "dwa_return"
    points = back.execution.points
    assert abs(points[-1, 1]) < 1e-6 and np.all(np.diff(points[:, 1]) >= -1e-6)


# 简化的闭环：本船沿执行折线（或原航线）以计划航速纯追踪、转艏不受限，每秒决定一次。
def simulate(plans, seconds=260.0, speed=2.0):
    position, heading, memory = np.array([0.0, 0.0]), 0.0, Memory()
    starts, laterals, distances, decisions = [], [], [], []
    for step in range(int(seconds)):
        now = float(step)
        targets = [Target(name, x + vx * now, y + vy * now, vx, vy, 4.27, now) for name, x, y, vx, vy in plans]
        decision = run(targets, memory, now=now, position=tuple(position), heading=heading, speed=speed)
        memory = decision.memory
        decisions.append(decision.diagnostics["decision"])
        maneuver = memory.maneuver
        if maneuver is not None and maneuver.mode == "offset":
            if not starts or starts[-1] != maneuver.started:
                starts.append(maneuver.started)
            laterals.append(maneuver.lateral)
        execution = decision.execution
        line = Polyline(nominal(position) if execution is None or execution.points is None
                        else execution.points)
        s, _ = line.project(position)
        goal = line.point_at(min(line.length, s + 5.0))
        direction = goal - position
        if np.linalg.norm(direction) < 1.0 or position[0] >= ROUTE[-1, 0] - 2.0:
            break
        heading = math.atan2(direction[1], direction[0])
        factor = 1.0 if execution is None else execution.speed_factor
        position = position + speed * factor * np.array([math.cos(heading), math.sin(heading)])
        distances.append(min(math.hypot(t.x - position[0], t.y - position[1]) - 4.27 - RADIUS for t in targets))
    return starts, laterals, min(distances), decisions, position


# 对遇的完整过程：一次向右偏置、平行驶过、再回到航线；始终不向左，净距不小于要求净距，最后回到航线附近。
def test_head_on_single_maneuver_and_return():
    starts, laterals, clearance, decisions, position = simulate([("t", 300.0, 0.0, -2.0, 0.0)])
    assert len(starts) == 1 and laterals and max(laterals) < 0.0
    assert clearance >= CONFIG.safety_distance
    assert abs(position[1]) < 3.0 and "emergency" not in decisions


# 右舷交叉让路的完整过程：不向左，净距不小于要求净距，机动不超过两次。
def test_crossing_give_way_full_encounter():
    starts, laterals, clearance, decisions, _ = simulate([("t", 140.0, -140.0, 0.0, 2.0)])
    assert 1 <= len(starts) <= 2 and max(laterals) <= 0.0
    assert clearance >= CONFIG.safety_distance and "emergency" not in decisions


# 船正好在转向点前的航线上（航线首点与船位重合，去共线点会把它并掉）：原航线仍保留转向点前的整段，打算的航向沿第一段，
# 而不是从转向点后的航段算起。
def test_route_keeps_the_first_leg_when_the_ship_is_on_it():
    from collision_avoidance.dwa_planner import _course_along, _route_of
    from collision_avoidance.geometry import simplify
    raw = np.array([[0.0, 0.0], [0.0, 0.0], [300.0, 0.0], [400.0, -100.0]])
    route, connector = _route_of(raw, Polyline(simplify(raw)))
    assert abs(route.length - (300.0 + math.hypot(100.0, 100.0))) < 0.1 and connector == 0.0
    assert abs(_course_along(route, (0.0, 0.0), 2.0, 1.0)) < 1e-6
    # 船偏离航线时，船位到航线首点的连线不算原航线。
    raw = np.array([[0.0, 40.0], [10.0, 0.0], [300.0, 0.0]])
    route, connector = _route_of(raw, Polyline(simplify(raw)))
    assert abs(route.length - 290.0) < 1e-6 and abs(connector - math.hypot(10.0, 40.0)) < 1e-6
