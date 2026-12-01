# 默认局部规划（local_planner: dwa，报告 4.5 VO + Predictive DWA）：典型会遇下的首次决定（偏置平行航线的舷别、横距、
# 规则与净距），以及“转出 → 平行 → 驶过让清后转回”的完整过程只做一次机动、不向左、净距不小于要求净距。
"""Default report-chain planner (VO screening + predictive dynamic window)."""
import math

import numpy as np

from collision_avoidance import AvoidanceConfig, Kinematics, Memory, Polyline, Target, decide
from collision_avoidance.dwa_planner import (_Shape, _economy, _follow, _hooks, _rank_relaxed, _tangent_angles,
                                             turn_segment)
from collision_avoidance.rules import PORT_TURN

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


# —— CCS 尺度：有碰撞危险才出手、不走急转折返（参数与 usv_ccs_bridge 的 navigation_overrides.yaml 相同，安全会遇距离 0.2 海里）——
CCS = dict(safety_distance=370.4, hard_distance=100.0, tracking_margin=50.0, consider_range=20000.0, horizon=600.0,
           rollout_step=5.0, dwa_eval_horizon=900.0, dwa_step=5.0, dwa_point_spacing=10.0, dwa_uncertainty_time=120.0,
           encounter_tcpa=900.0, velocity_obstacle_time=300.0, dwa_return_offset=30.0, dwa_done_distance=30.0,
           dwa_pass_margin_time=30.0, dwa_apparent_window=300.0, dwa_settle_hysteresis=100.0, dwa_speed_factors=[1.0],
           dwa_weight_turn=200.0, dwa_weight_time=2.0, dwa_speed_time_constant=10.0, deceleration=0.25, commit_time=30.0,
           forget_time=30.0, risk_emergency_time=120.0, risk_hold_time=15.0, stand_on_lead_time=15.0,
           stand_on_action_time=180.0, mask_margin=20.0, reachability_enabled=False, prediction_turn_rate_deg=1.0,
           position_sigma=10.0, speed_sigma=0.2, sda_length_breaks_m=[10000.0], sda_length_factors=[1.0, 1.001])
CCS_SPEED = 6.8
CCS_KIN = Kinematics(yaw_rate_max=0.08, kp_yaw=1.0, switch_distance=80.0, goal_tolerance=20.0)


def ccs_config(**extra):
    return AvoidanceConfig.from_mapping({**CCS, "dwa_action_lead": 60.0, "dwa_hook_gap": 90.0, **extra})


# 向东 30 千米的直线航线上一拍决定；path 与决策节点一样从船位接上垂足。
def ccs_decide(targets, config, x=0.0, y=0.0, heading=0.0, memory=Memory(), now=0.0):
    path = np.array([[x, y], [x, 0.0], [30000.0, 0.0]])
    return decide((x, y), heading, CCS_SPEED, now, path, CCS_SPEED, targets, memory, config, own_radius=6.4,
                  kinematics=CCS_KIN)


# 船沿执行折线理想航行的推演 (1, N, 3)，时间步长 step 秒。
def along(points, step=5.0, seconds=900.0):
    line = Polyline(points)
    arcs = np.minimum(CCS_SPEED * np.arange(0.0, seconds + 1e-9, step), line.length)
    xy = line.point_at(arcs)
    return np.concatenate((xy, np.zeros((len(arcs), 1))), axis=1)[None]


# 由一串相对转艏角（度，每 5 秒一个）积分出的推演 (1, N, 3)。
def track_from(headings):
    radians = np.radians(np.asarray(headings, dtype=float))
    x = np.r_[0.0, np.cumsum(CCS_SPEED * 5.0 * np.cos(radians[:-1]))]
    y = np.r_[0.0, np.cumsum(CCS_SPEED * 5.0 * np.sin(radians[:-1]))]
    return np.stack((x, y, radians), axis=1)[None]


NO_HISTORY = (np.zeros(0), np.zeros(0))
RELATIVE = np.arange(0.0, 400.0 + 1e-9, 5.0)


def hooked(headings, history=NO_HISTORY, heading=0.0):
    padded = np.r_[headings, np.full(len(RELATIVE) - len(headings), headings[-1])]
    return bool(_hooks(history, heading, track_from(padded), RELATIVE, 30.0, 60.0)[0])


# 急转折返：转出 50° 后直航不到 60 秒又转回算；直航够久、转得小、只转一次、同向继续转都不算。
def test_hook_needs_two_opposite_big_turns_close_together():
    out = list(np.arange(0.0, -50.0, -10.0))
    back = list(np.arange(-50.0, 1.0, 10.0))
    assert hooked(out + [-50.0] * 4 + back)              # 直航 20 秒
    assert not hooked(out + [-50.0] * 20 + back)         # 直航 100 秒
    assert not hooked(out + [-50.0] * 20)                # 只转一次
    assert not hooked([0.0, -5.0, -10.0, -15.0, -20.0, -15.0, -10.0, -5.0, 0.0])    # 20° 以内
    assert not hooked(out + [-50.0] * 4 + list(np.arange(-50.0, -99.0, -10.0)))     # 同向继续转


# 候选和刚转过的弯也算折返：刚向右转完 50°，马上转回算；继续直航不算；完全过去的折返不算在此刻的候选头上。
def test_hook_uses_the_recent_heading_history():
    times = np.arange(-60.0, 0.0, 5.0)
    turned = np.clip(np.radians(-5.0) * (times + 60.0) / 5.0, np.radians(-50.0), 0.0)
    assert hooked(list(np.arange(-50.0, 1.0, 10.0)), (times, turned), math.radians(-50.0))
    assert not hooked([-50.0] * 10, (times, turned), math.radians(-50.0))
    past = np.r_[np.radians([0.0, -25.0, -50.0, -50.0, -25.0, 0.0]), np.zeros(6)]
    assert not hooked([0.0] * 10, (times, past), 0.0)


# 船斜着往外开时“按此刻横距平行”：只转回平行，平行段放在实际到达的横距上；原来硬拉回此刻横距，折线 10 米内横跳几十米。
def test_parallel_at_the_current_offset_does_not_jump_back():
    for d0, psi_deg in ((-1287.0, -71.0), (-338.0, -80.0)):
        shape = _Shape((0.0, d0, 0.0), math.radians(psi_deg), d0, math.radians(40.0), math.radians(25.0),
                       CCS_SPEED / 0.08, 0.5, spacing=10.0, coarse=10.0)
        s_all, d_all, *_ = shape.frenet(3000.0, 1e9, 1e9)
        assert shape.D < d0 - 20.0
        assert np.abs(np.diff(d_all)).max() < 12.0


# 单是转回平行就越过要求横距时同样只转回平行；还差得远时照常转到偏出角、到要求的横距。
def test_turn_segment_overshoot_keeps_the_natural_offset():
    radius = CCS_SPEED / 0.08
    stop = turn_segment(-300.0, math.radians(-60.0), -300.0, math.radians(40.0), radius, 0.5)[1][-1]
    assert stop < -320.0
    assert turn_segment(-300.0, math.radians(-60.0), -310.0, math.radians(40.0), radius, 0.5)[1][-1] == stop
    assert abs(turn_segment(-300.0, math.radians(-60.0), -900.0, math.radians(40.0), radius, 0.5)[1][-1] + 900.0) < 1e-6


# 步长 5 秒时原航线推演不能自激振荡：原来累计转艏约 4000°，原航线和继续机动的代价虚高约 14000 米。
def test_follow_does_not_oscillate_with_a_long_step():
    route = np.array([[0.0, 0.0], [23057.7, -15494.2]])
    heading = math.atan2(route[1, 1], route[1, 0])
    out = _follow([route], [0.0], [1.0], (0.0, 0.0), heading, CCS_SPEED, CCS_SPEED, ccs_config(), np.array([0.08]), 1.0,
                  900.0)
    assert math.degrees(np.abs((np.diff(out[0, :, 2]) + np.pi) % (2 * np.pi) - np.pi).sum()) < 5.0


# 有碰撞危险才出手：对遇船 8 千米外（TCPA 约 10 分钟）只记会遇，保向保速走航线；不加这道门时立刻出手；到点后向右避让。
def test_holds_the_route_until_collision_risk():
    far = target(8000.0, 0.0, -CCS_SPEED, 0.0, 50.0, "h")
    decision = ccs_decide([far], ccs_config())
    assert decision.diagnostics["encounters"][0]["situation"] == "HEAD_ON"
    t_rc = decision.diagnostics["gb"]["h"]["t_rc"]
    assert t_rc > 60.0
    assert decision.memory.maneuver is None and decision.execution is None
    assert ccs_decide([far], ccs_config(dwa_action_lead=-1.0)).memory.maneuver is not None
    gap = 8000.0 - 2.0 * CCS_SPEED * (t_rc - 30.0)      # 走到 T(DCRC) 前 30 秒
    near = ccs_decide([target(gap, 0.0, -CCS_SPEED, 0.0, 50.0, "h")], ccs_config())
    assert near.memory.maneuver is not None and near.memory.maneuver.lateral < 0.0
    assert near.diagnostics["selected_clearance"] >= 370.4


# 保向保速就能在理想距离外驶过的让路对象（T(DCRC) 不存在）不用动。
def test_no_action_when_holding_course_clears():
    decision = ccs_decide([target(4000.0, 700.0, -CCS_SPEED, 0.0, 50.0, "h")], ccs_config())
    assert decision.diagnostics["gb"]["h"]["t_rc"] is None
    assert decision.memory.maneuver is None


# 静止物没有局面，同样到点才动：3 千米外的浮标还早，800 米处该动了。
def test_static_target_also_waits_until_due():
    def buoy(x):
        return target(x, 0.0, 0.0, 0.0, 20.0, "b")
    assert ccs_decide([buoy(3000.0)], ccs_config()).memory.maneuver is None
    assert ccs_decide([buoy(800.0)], ccs_config()).memory.maneuver is not None


# 直航对象的 T(DCRC) 到了不算本船该出手，也不能带着别的让路对象提前动（直航船走紧迫危险那条路）。
def test_stand_on_critical_time_does_not_bring_the_action_forward():
    stand_on = target(1500.0, 1500.0, 0.0, -CCS_SPEED, 50.0, "s")      # 左舷来船，约 220 秒后相遇
    head_on = target(8000.0, 0.0, -CCS_SPEED, 0.0, 50.0, "h")
    decision = ccs_decide([stand_on, head_on], ccs_config(dwa_action_lead=0.0))
    gb = decision.diagnostics["gb"]
    assert gb["s"]["t_rc"] is not None and gb["h"]["t_rc"] > 0.0
    assert not decision.diagnostics["emergencies"].get("s")
    assert decision.memory.maneuver is None


# 一旦出手，所有有风险的让路对象一起考虑：对遇船到点时，还没到点的右舷交叉船也算进这次机动的目标。
def test_acting_covers_every_risky_give_way_target():
    head_on = target(2800.0, 0.0, -CCS_SPEED, 0.0, 50.0, "h")
    crossing = target(5000.0, -4000.0, 0.0, CCS_SPEED, 50.0, "c")
    decision = ccs_decide([head_on, crossing], ccs_config())
    gb = decision.diagnostics["gb"]
    assert gb["h"]["t_rc"] <= 60.0 and (gb["c"]["t_rc"] is None or gb["c"]["t_rc"] > 60.0)
    assert set(decision.memory.maneuver.targets) == {"c", "h"}


# 折返检查：右舷交叉船（CCS 场景 1t_scene_011 换到向东的航线），关掉时选“转出就转回”的小横距，打开后执行折线本身没有折返，横距加大。
def test_hook_check_lengthens_a_short_jog():
    crossing = target(1823.7, -3910.9, 3.563, 8.714, 50.0, "c")
    extra = dict(dwa_action_lead=-1.0)
    plain = ccs_decide([crossing], ccs_config(dwa_hook_gap=0.0, **extra))
    checked = ccs_decide([crossing], ccs_config(**extra))
    relative = np.arange(0.0, 900.0 + 1e-9, 5.0)
    assert plain.memory.maneuver is not None and checked.memory.maneuver is not None
    assert _hooks(NO_HISTORY, 0.0, along(plain.execution.points), relative, 30.0, 90.0)[0]
    assert not _hooks(NO_HISTORY, 0.0, along(checked.execution.points), relative, 30.0, 90.0)[0]
    assert abs(checked.memory.maneuver.lateral) > abs(plain.memory.maneuver.lateral)


# 留不够要求距离时（只剩“不碰撞”那一层）也要动：“什么都不做”最便宜，但不能因此被选中。安全会遇距离 2 海里、右舷交叉船已在其内。
def test_does_not_stay_idle_when_the_distance_cannot_be_kept():
    crossing = target(1823.7, -3910.9, 3.563, 8.714, 50.0, "c")
    decision = ccs_decide([crossing], ccs_config(safety_distance=3704.0))
    assert decision.diagnostics["decision"] != "nominal"
    assert decision.memory.maneuver is not None


# 留不够要求距离时比的是安全：离要求距离差得少的优先，同档才比代价；合规的优先于背离规则的；继续当前机动没有明显更好的就不换。
def test_relaxed_ranking_prefers_distance_over_cost():
    def row(minimum, cost, flags=0, base=None):
        return dict(minimum=np.array([minimum, 900.0]), cost=cost, flags=flags, base=base)
    required = np.array([500.0, 400.0])
    idle = row(100.0, 0.0, base=0)
    wide = row(300.0, 2000.0)
    wider_but_port = row(450.0, 500.0, flags=PORT_TURN)
    same_band_cheap = row(310.0, 900.0)
    order = _rank_relaxed([idle, wide, wider_but_port, same_band_cheap], required, 50.0)
    assert order[0] is same_band_cheap and order[1] is wide and order[2] is idle and order[3] is wider_but_port
    keep = row(280.0, 9000.0, base=1)
    assert _rank_relaxed([wide, keep, idle], required, 50.0)[0] is keep
    assert _rank_relaxed([row(400.0, 1.0), keep, idle], required, 50.0)[0] is not keep


# CCS 配置的偏出角采样（与 navigation_overrides.yaml 相同）。
def sampling_config(**extra):
    return ccs_config(**{**dict(dwa_angle_step_deg=5.0, apparent_course_deg=20.0, apparent_margin_deg=5.0,
                                dwa_offset_scales=[0.6, 1.0, 1.55, 2.4, 3.0], dwa_hold_candidates=True,
                                dwa_slow_factors=[0.5, 0.4, 0.3, 0.25], stand_on_turn_deg=20.0), **extra})


# 偏出角不锁死：对遇到点时选得出比固定表最小档（40°）更小的角度，又不低于“改向明显”的要求（对遇 20° + 5°）；关掉采样时还是查表。
def test_offset_angle_is_not_limited_to_the_table():
    t_rc = ccs_decide([target(8000.0, 0.0, -CCS_SPEED, 0.0, 50.0, "h")], ccs_config()).diagnostics["gb"]["h"]["t_rc"]
    near = target(8000.0 - 2.0 * CCS_SPEED * (t_rc - 30.0), 0.0, -CCS_SPEED, 0.0, 50.0, "h")
    sampled = ccs_decide([near], sampling_config()).memory.maneuver
    assert 25.0 <= sampled.offset_deg < 40.0 and sampled.lateral < 0.0
    fixed = ccs_decide([near], ccs_config()).memory.maneuver
    assert fixed.offset_deg in (40.0, 55.0, 70.0, 90.0)


# “刚好避开”的角度：沿这个航向直航，相对运动恰好与界限圆相切。
def test_tangent_angles_are_tangent_to_the_limit():
    position, speed, limit = (0.0, 0.0), CCS_SPEED, 500.0
    xy, velocity = np.array([[4000.0, -200.0]]), np.array([[-CCS_SPEED, 0.0]])
    for sign in (-1.0, 1.0):
        angles = _tangent_angles(position, speed, 0.0, sign, xy, velocity, [limit])
        assert angles
        for angle in angles:
            course = math.radians(sign * angle)
            relative = velocity[0] - (speed * math.cos(course), speed * math.sin(course))
            miss = abs(xy[0, 0] * relative[1] - xy[0, 1] * relative[0]) / np.hypot(*relative)
            assert abs(miss - limit) < 1.0
    assert _tangent_angles(position, speed, 0.0, -1.0, np.array([[300.0, 0.0]]), velocity, [limit]) == []


# 直航船不等到只有大角度才来得及（CCS 场景 1t_scene_014 第 1040 秒的几何）：按 20° 判断时已经出手，只减速不转向；按最大偏出角时还在保向。
def test_stand_on_acts_while_a_small_action_still_works():
    stand_on = target(-109.5, 1054.1, 6.006, -3.278, 50.0, "s")
    early = ccs_decide([stand_on], sampling_config())
    assert early.diagnostics["emergencies"]["s"] and early.memory.maneuver is not None
    assert early.memory.maneuver.speed_factor <= 0.5 and abs(early.memory.maneuver.lateral) < 0.5
    late = ccs_decide([stand_on], sampling_config(stand_on_turn_deg=0.0))
    assert not late.diagnostics["emergencies"]["s"] and late.memory.maneuver is None


# 打开改向保持时，评价时域结束还没回到航线的要另计回航代价，否则保持得越久越显得便宜。
def test_ending_off_route_costs_the_way_back():
    route = Polyline(np.array([[0.0, 0.0], [30000.0, 0.0]]))
    steps = np.arange(0.0, 500.0, 5.0)
    def track(y):
        return np.stack((CCS_SPEED * steps, np.full(steps.shape, y), np.zeros(steps.shape)), axis=1)[None]
    def cost(y, config):
        progress = CCS_SPEED * steps[None]
        return float(_economy(track(y), progress, route, 0.0, progress[0], CCS_SPEED, config)[0])
    assert cost(500.0, ccs_config(dwa_hold_candidates=True)) > cost(0.0, ccs_config(dwa_hold_candidates=True)) + 100.0
    assert cost(500.0, ccs_config()) == cost(0.0, ccs_config())


# 艏向记录：打开折返检查时每拍记一条、只留近期；关闭时不记。
def test_heading_history_is_kept_only_when_used():
    memory = Memory()
    for now in range(0, 400, 10):
        memory = ccs_decide([], ccs_config(), memory=memory, now=float(now)).memory
    assert memory.headings and memory.headings[0][0] >= 390.0 - 90.0 - 120.0
    assert ccs_decide([], ccs_config(dwa_hook_gap=0.0)).memory.headings == ()
