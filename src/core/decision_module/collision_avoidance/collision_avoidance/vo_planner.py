# 速度障碍 + 会遇状态机的局部规划（local_planner: vo_v1，10-22 晚的版本，现只作对照；默认见 dwa_planner.py）。做法参照两篇文献：
# Kuwata 等（IEEE JOE 2014）在速度空间里用碰撞锥加 COLREGs 约束选避让速度；Eriksen 等（Front. Robot. AI 2020）
# 用 DCPA/TCPA 门槛决定会遇何时开始、何时结束，直航船在紧迫危险前保向保速，机动一次做明显。
"""Velocity-obstacle local planner with a CPA-gated encounter state machine.

Per planning cycle:

1. Encounter entry: a target is risky when the own vessel's intended motion
   (the route at planned speed, or the current motion while manoeuvring)
   brings it within ``encounter_dcpa_factor`` times the desired distance at
   a CPA no later than ``encounter_tcpa`` seconds, or the predicted nominal
   rollout enters the desired distance. Entry fixes the COLREGs situation;
   the encounter is released once the target is past and opening.
2. Candidates are constant velocities held over the horizon: course
   ``route course - vo_v1_course_offsets_deg`` (0 = parallel to the route) at
   ``vo_v1_speed_factors`` of the planned speed, slowing down along the route,
   the nominal route, the current manoeuvre, and a return leg to the route.
3. Velocity obstacle: a candidate whose velocity brings it within the
   required distance of a target (stand-on targets: the collision distance)
   within the horizon, under constant velocities, is inadmissible in the
   first tier. COLREGs flags come from rules.evaluate_rules on the rollouts.
4. Predictive dynamic window: every candidate is rolled out with the own
   vessel's yaw-rate and acceleration limits (the same as LOS) and scored
   against the multi-mode target predictions (probabilistic clearance cost),
   plus course/speed change, port and progress costs.
5. Selection: with no give-way obligation and no stand-on emergency the
   vessel keeps to its route (stand-on vessels keep course and speed). An
   avoidance velocity, once chosen (readily apparent: at least
   apparent_course_deg + margin or half speed), is held until the route back
   is safe and lawful; on the way it may only step down to parallel. Then
   the vessel returns to the route at rejoin_angle_deg and LOS takes over.
"""
from dataclasses import replace
import math
import time as _time
from types import SimpleNamespace

import numpy as np

from .encounters import GIVE_WAY, update_encounters
from .geometry import Polyline, simplify
from .prediction import predict_modes
from .risk import SAFE, update_risks
from .rules import STAND_ON_MANEUVER, STEERING, describe, evaluate_rules
from .tactical import (KEEP, NEW, NOMINAL, Decision, Execution, Maneuver, Memory, _Candidates, _active_mask,
                       _clearances, _clearly_free, _execution, _hull_clearance, _reachability, _requirements,
                       _risk_levels, _rollout, _route_course, advance)
from .targets import cpa, select_targets
from .velocity_obstacle import in_velocity_obstacle

# 候选的类别。
_NOMINAL, _KEEP, _HOLD, _SLOW, _RETURN = "nominal", "keep", "hold", "slow", "return"
# 船已偏离航线超过这么多（米）时，回航线走一段回归段，而不是直接交给 LOS（LOS 会几乎垂直地切回去）。
_RETURN_OFFSET = 5.0


# 一组候选：_Candidates（推演用）加每个候选的类别、绝对航向（弧度，沿航线的为 nan）和执行折线用的远点。
def _build(path, position, heading, speed, course, maneuver, now, config, limit):
    rows = []

    def add(tag, kind, offset, factor, legs, a, b, sb, phase, slow, course_abs=math.nan):
        rows.append(dict(tag=tag, kind=kind, offset=offset, factor=factor, legs=legs, a=a, b=b, sb=sb, phase=phase,
                         slow=slow, course=course_abs))

    horizon = config.horizon
    add(_NOMINAL, NOMINAL, 0.0, 1.0, False, position, position, 0.0, 2, 0.0)

    def hold_points(direction, factor):
        reach = max(speed * factor, 0.5) * horizon * 1.5
        a = (position[0] + reach * math.cos(direction), position[1] + reach * math.sin(direction))
        b = (a[0] + reach * math.cos(direction), a[1] + reach * math.sin(direction))
        return a, b

    held = None
    if maneuver is not None:
        if maneuver.mode == _HOLD:
            a, b = hold_points(maneuver.course, maneuver.speed_factor)
            add(_KEEP, KEEP, maneuver.offset_deg, maneuver.speed_factor, True, a, b, path.length, 0, 0.0,
                maneuver.course)
            held = (round(maneuver.offset_deg, 6), round(maneuver.speed_factor, 6))
        elif maneuver.mode == _SLOW:
            add(_KEEP, KEEP, 0.0, maneuver.speed_factor, False, position, position, 0.0, 2, horizon)
            held = ("slow", round(maneuver.speed_factor, 6))
        elif maneuver.mode == _RETURN:
            sb = min(path.project(maneuver.rejoin)[0], limit)
            add(_KEEP, KEEP, 0.0, 1.0, True, position, tuple(path.point_at(sb)), sb, 1, 0.0)
    # 回到航线：船偏离航线较多时，从船位以 rejoin_angle_deg 驶向航线前方的回归点。
    if len(path.points) > 2 and (maneuver is None or maneuver.mode != _RETURN):
        route = Polyline(path.points[1:])
        s_route, lateral = route.project(position)
        if lateral > _RETURN_OFFSET:
            ahead = s_route + max(lateral / math.tan(math.radians(config.rejoin_angle_deg)), config.min_leg_length)
            point = route.point_at(min(ahead, route.length))
            sb = min(path.project(point)[0], limit)
            add(_RETURN, NEW, 0.0, 1.0, True, position, tuple(path.point_at(sb)), sb, 1, 0.0)
    for offset in config.vo_v1_course_offsets_deg:
        direction = course - math.radians(offset)
        for factor in config.vo_v1_speed_factors:
            if held == (round(offset, 6), round(factor, 6)):
                continue
            a, b = hold_points(direction, factor)
            add(_HOLD, NEW, offset, factor, True, a, b, path.length, 0, 0.0, direction)
    for factor in config.speed_factors:
        if factor < 1.0 and held != ("slow", round(factor, 6)):
            add(_SLOW, NEW, 0.0, factor, False, position, position, 0.0, 2, horizon)
    column = lambda key, dtype=float: np.array([row[key] for row in rows], dtype=dtype)  # noqa: E731
    candidates = _Candidates(
        kind=[row["kind"] for row in rows], offset=column("offset"), factor=column("factor"),
        hold=np.full(len(rows), horizon), legs=column("legs", bool),
        ax=np.array([row["a"][0] for row in rows]), ay=np.array([row["a"][1] for row in rows]),
        bx=np.array([row["b"][0] for row in rows]), by=np.array([row["b"][1] for row in rows]),
        sb=column("sb"), phase=column("phase", int), slow_until=column("slow"),
        arc_rate=np.full(len(rows), np.nan), turn_time=np.zeros(len(rows)))
    return candidates, [row["tag"] for row in rows], column("course")


# 各候选此刻的速度（VO 用）：保持航向的取该航向；沿航线的取航线方向；回归段取指向回归点的方向。
def _velocities(candidates, tags, courses, position, course, speed):
    direction = np.where(np.isnan(courses), course, courses)
    back = np.array([tag == _RETURN or (tag == _KEEP and candidates.phase[i] == 1) for i, tag in enumerate(tags)])
    direction = np.where(back, np.arctan2(candidates.by - position[1], candidates.bx - position[0]), direction)
    magnitude = speed * candidates.factor
    return np.column_stack((magnitude * np.cos(direction), magnitude * np.sin(direction))), direction


# 会遇进入（报告 4.7.2 的风险判断；Eriksen 等 2020 的 DCPA/TCPA 门槛）：按本船打算的运动直线外推，
# DCPA < 期望距离 × encounter_dcpa_factor 且 0 ≤ TCPA ≤ encounter_tcpa，或此刻已在期望距离内且仍在接近。
def _cpa_risky(selected, position, velocity, now, config, own_radius):
    risky, detail = set(), {}
    for target in selected:
        tx, ty = target.position_at(now)
        tcpa, dcpa = cpa(position, velocity, (tx, ty), (target.vx, target.vy))
        safe = config.safe_radius(own_radius, target.radius)
        distance = math.hypot(tx - position[0], ty - position[1])
        detail[target.id] = (tcpa, dcpa, distance)
        if (dcpa < safe * config.encounter_dcpa_factor and 0.0 <= tcpa <= config.encounter_tcpa) \
                or (distance < safe and tcpa > 0.0):
            risky.add(target.id)
    return risky, detail


# 一拍避碰决定（local_planner: vo_v1），参数与返回值同 tactical.decide。
def decide_vo(position, heading, start_speed, now, nominal_path, speed, targets, memory, config, *, own_radius,
              kinematics, static_ok=None, rejoin_limit=math.inf, gate=None, dynamics=None, body_velocity=None,
              terminal=False):
    begun = _time.perf_counter()
    config = config.scaled(speed)
    position = (float(position[0]), float(position[1]))
    memory = memory or Memory()
    path = Polyline(simplify(np.asarray(nominal_path, dtype=float)[:, :2]))
    maneuver = memory.maneuver
    if maneuver is not None and maneuver.mode not in (_HOLD, _SLOW, _RETURN):
        maneuver = None     # 别的局部规划方法留下的机动（切换参数后）不接着执行
    if maneuver is not None and maneuver.mode == _RETURN:
        maneuver = advance(maneuver, position, now, kinematics.switch_distance)
    selected = select_targets(tuple(targets) + tuple(memory.tracks), position, now, timeout=config.target_timeout,
                              consider_range=config.consider_range, limit=config.max_targets)
    tracks = selected
    diagnostics = dict(targets=len(selected), decision="clear", active=False, planner=config.local_planner,
                       safety_distance=round(config.safety_distance, 2))
    gates = {}
    limit = min(path.length, rejoin_limit)

    def safe_radius(target):
        return config.safe_radius(own_radius, target.radius)

    def finish(decision, encounters, risks, maneuver_out=None, execution=None, gated=None, **extra):
        diagnostics.update(decision=decision, encounters=[e.as_dict() for e in encounters],
                           risk_levels={r.target_id: r.level for r in risks}, **extra)
        side, side_targets = memory.side, memory.side_targets
        if maneuver_out is not None and maneuver_out.started == now and maneuver_out.offset_deg != 0.0:
            side = math.copysign(1.0, maneuver_out.offset_deg)
            side_targets = tuple(sorted(diagnostics.get("risky") or [e.target_id for e in encounters]))
        # 改向的舷别保留到它针对的目标都不再被跟踪为止（会遇解除后再次进入仍算同一次避让，规则 8）。
        if not set(side_targets) & ({e.target_id for e in encounters} | {t.id for t in tracks}):
            side, side_targets = 0.0, ()
        if maneuver_out is not None:
            diagnostics.update(active=True, maneuver=maneuver_out.as_dict())
        if gated is not None:
            diagnostics["review"] = dict(passed=bool(gated.ok), failures=list(gated.failures),
                                         clearance=None if gated.clearance is None else round(gated.clearance, 2))
        diagnostics["elapsed_ms"] = round((_time.perf_counter() - begun) * 1000.0, 2)
        return Decision(Memory(maneuver_out, encounters, tracks, risks, side, side_targets), execution, diagnostics,
                        gated)

    course = _route_course(path, position, speed, heading)
    if not selected or path.length < 1e-3 or speed <= 0:
        encounters = update_encounters(memory.encounters, selected, set(), position, heading, start_speed, now,
                                       config, safe_radius)
        risks = update_risks(memory.risks, {t.id: SAFE for t in selected}, now, config)
        return _without_targets(maneuver, path, position, course, now, config, limit, gate, encounters, risks,
                                finish)
    relative = np.arange(int(math.ceil(config.horizon / config.rollout_step)) + 1) * config.rollout_step
    prediction = predict_modes(selected, now + relative, config)
    if maneuver is None and _clearly_free(path, start_speed, speed, prediction, relative, config, own_radius,
                                          config.trigger_factor,
                                          kinematics.goal_tolerance + 1.0 if terminal else None):
        encounters = update_encounters(memory.encounters, selected, set(), position, heading, start_speed, now,
                                       config, safe_radius)
        risks = update_risks(memory.risks, {t.id: SAFE for t in selected}, now, config)
        if gate is None or _gate_cached(gates, 0, gate, None).ok:
            return finish("clear", encounters, risks)
    candidates, tags, courses = _build(path, position, heading, speed, course, maneuver, now, config, limit)
    xs, ys, ps, us = _rollout(candidates, path, position, heading, speed, start_speed, config, kinematics)
    active = _active_mask(xs, ys, us, path, kinematics) if terminal else None
    clearance = _clearances(xs, ys, prediction, relative, config, own_radius, active)
    # 会遇进入：按打算的运动（没有机动时为原航线方向与计划航速，机动中为此刻艏向与航速）直线外推，或原航线推演进入期望距离。
    # 局面按两船位置和此刻的艏向定，航速取打算的航速。
    intended = ((course, max(start_speed, speed)) if maneuver is None or maneuver.mode == _RETURN
                else (heading, start_speed))
    velocity = (intended[1] * math.cos(intended[0]), intended[1] * math.sin(intended[0]))
    risky, cpa_detail = _cpa_risky(selected, position, velocity, now, config, own_radius)
    trigger = clearance["safe"][np.arange(len(selected)), clearance["closest"][0]] * config.trigger_factor
    risky |= {t.id for t, value, bound in zip(selected, clearance["minimum"][0], trigger) if value < bound}
    encounters = update_encounters(memory.encounters, selected, risky, position, heading, start_speed, now, config,
                                   safe_radius, planned_speed=intended[1])
    risks = update_risks(memory.risks, _risk_levels(selected, clearance, relative, config), now, config)
    roles = {e.target_id: e.role for e in encounters}
    # 回航线的前提（与会遇进入同一判据，免得回到航线又立刻进入会遇）：按原航线方向与计划航速直线外推，
    # 没有让路对象（或静止物）仍满足进入门槛，也就是都已驶过、在远离或会从足够远处通过。
    route_speed = max(start_speed, speed)
    pending_cpa, _ = _cpa_risky(selected, position, (route_speed * math.cos(course), route_speed * math.sin(course)),
                                now, config, own_radius)
    pending = {t for t in pending_cpa if roles.get(t) in (GIVE_WAY, "NONE")}
    keep_index = tags.index(_KEEP) if _KEEP in tags else None
    new = np.array([kind == NEW for kind in candidates.kind])
    alteration = np.where(np.isnan(courses), 0.0,
                          np.degrees(np.abs((np.nan_to_num(courses) - heading + math.pi) % (2.0 * math.pi) - math.pi)))
    covered = set(maneuver.targets) if maneuver is not None else set()
    first_action = any(roles.get(t) == GIVE_WAY and t not in covered for t in risky)
    side = memory.side if set(memory.side_targets) & {e.target_id for e in encounters} else 0.0
    rules = evaluate_rules(candidates.offset, candidates.factor, new, encounters, selected, xs, ys, ps, clearance,
                           relative, config, side, intended, 0 if keep_index is None else keep_index,
                           alteration if first_action else None, apparent=first_action or maneuver is None,
                           side_targets=memory.side_targets if side else ())
    requirement = _requirements(selected, encounters, config, own_radius)
    # 速度障碍：按此刻速度直线外推，horizon 秒内进入要求距离（直航对象为碰撞距离）的速度不可取。
    velocities, _ = _velocities(candidates, tags, courses, position, course, speed)
    targets_xy = np.array([t.position_at(now) for t in selected])
    targets_v = np.array([(t.vx, t.vy) for t in selected])
    radius = requirement + 0.5 * config.tracking_margin
    vo = in_velocity_obstacle(position, velocities, np.full(len(candidates), config.horizon), targets_xy, targets_v,
                              radius)
    near = relative <= config.risk_emergency_time
    distance = clearance["distance"]
    imminent = (distance[..., near] < requirement[None, :, None]).reshape(len(candidates), -1).any(axis=1)
    intrudes = (clearance["minimum"] < requirement[None, :]).any(axis=1)
    collided = clearance["collided"].reshape(len(candidates), -1).any(axis=1)
    flags = rules.flags
    blocked = (flags & STAND_ON_MANEUVER) != 0
    steering = (flags & STEERING) != 0
    obliged = bool(rules.obliged) or any(roles.get(t) in (GIVE_WAY, "NONE") for t in risky)
    # 不计偏航与航程：保持航向的候选只保持到能平行或回航线为止，按“一直保持”推演的偏航不代表实际执行；
    # 速度障碍法的取舍就是离期望速度（原航线方向、原航速）多远，由改向与降速代价表示。
    total = clearance["cost"] + rules.cost + _change_costs(candidates, tags, encounters, config)
    nominal_clearance = _hull_clearance(clearance["minimum"][0], selected, own_radius)
    diagnostics.update(risky=sorted(risky), candidates=len(candidates), vo_pruned=int(vo.sum()),
                       emergencies=rules.emergencies, nominal_clearance=nominal_clearance,
                       targets_detail=[dict(id=t.id, range=round(cpa_detail[t.id][2], 2),
                                            tcpa=round(cpa_detail[t.id][0], 2), dcpa=round(cpa_detail[t.id][1], 2),
                                            speed=round(t.speed, 2)) for t in selected])
    context = SimpleNamespace(candidates=candidates, clearance=clearance, config=config, path=path, position=position,
                              heading=heading, speed=speed, start_speed=start_speed, kinematics=kinematics,
                              prediction=prediction, relative=relative, own_radius=own_radius, dynamics=dynamics,
                              body_velocity=body_velocity, terminal=terminal)
    reach_cache, static_cache, checks = {}, {}, dict(static=0, review=0, reachability=0)

    def execution_of(k):
        return _execution_for(tags[k], candidates, k, courses, position, speed, config, path, limit, maneuver)

    def feasible(k, order=()):
        if tags[k] != _NOMINAL and static_ok is not None and tags[k] in (_HOLD, _RETURN, _KEEP):
            if k not in static_cache:
                if checks["static"] >= config.max_static_checks:
                    return False
                checks["static"] += 1
                points = execution_of(k).points
                static_cache[k] = True if points is None else bool(static_ok(np.asarray(points)[:3]))
            if not static_cache[k]:
                return False
        if dynamics is not None and config.reachability_enabled and k != 0:
            if k not in reach_cache:
                batch = [k] + [j for j in order if j != k and j not in reach_cache][:config.reachability_candidates - 1]
                checks["reachability"] += len(batch)
                reach_cache.update(_reachability(context, batch))
            if not reach_cache[k]:
                return False
        if gate is None:
            return True
        if k not in gates and checks["review"] >= config.max_review_checks:
            return False
        if k not in gates:
            checks["review"] += 1
        return _gate_cached(gates, k, gate, None if k == 0 else execution_of(k)).ok

    def resumable(k):
        # 回到航线（或继续回归）：合规、近期不侵入，且在期望距离放大 (1 + resume_margin) 倍后仍不冲突。
        clear = not np.any(distance[k] < clearance["domain"][k] * (1.0 + config.resume_margin))
        return clear and not steering[k] and not blocked[k] and not imminent[k] and not collided[k]

    def admissible(k, tier):
        if blocked[k] or collided[k]:
            return False
        if tier == 0:
            return not steering[k] and not vo[k] and not imminent[k] and not intrudes[k]
        if tier == 1:
            return not steering[k] and not imminent[k] and not intrudes[k]
        if tier == 2:
            return not imminent[k]
        return True

    def done(kind, k, **extra):
        info = dict(static_checks=checks["static"], review_checks=checks["review"],
                    reachability_checks=checks["reachability"], cost=round(float(total[k]), 4),
                    selected_clearance=_hull_clearance(clearance["minimum"][k], selected, own_radius), **extra)
        if steering[k]:
            info["rule_departure"] = describe(flags[k])
        out = _maneuver_for(tags[k], candidates, k, courses, position, speed, config, now, maneuver, risky)
        execution = None if out is None else _execution_for(tags[k], candidates, k, courses, position, speed, config,
                                                            path, limit, maneuver)
        return finish(kind, encounters, risks, out, execution, gates.get(k) if gate is not None else None, **info)

    order = [int(k) for k in np.argsort(total, kind="stable")]
    holding = maneuver is not None and maneuver.mode in (_HOLD, _SLOW)
    returning = maneuver is not None and maneuver.mode == _RETURN
    back = tags.index(_RETURN) if _RETURN in tags else None
    # 1) 正在回航线、回归段仍合规且不侵入要求距离：继续回（开始回航线时已核对过放大净距，这里放宽，免得来回切换）。
    if returning and keep_index is not None and admissible(keep_index, 1) and feasible(keep_index, order):
        return done("return", keep_index)
    # 没有让路义务、也没有直航船紧迫危险：沿原航线（直航船保向保速）。
    if not obliged and not holding:
        if back is not None and maneuver is None and not pending and resumable(back) and feasible(back, order):
            return done("return", back)
        if not steering[0] and not blocked[0] and feasible(0, order):
            return done("clear" if maneuver is None else "resume", 0)
    # 2) 正在避让：回航线安全且合规就回去；否则只能降一级到平行航线；当前避让仍安全就保持；都不行才重选。
    if holding:
        committed = now - maneuver.started < config.commit_time
        candidates_back = [k for k in (back, 0) if k is not None]
        if not committed and not pending:
            for k in candidates_back:
                if resumable(k) and feasible(k, order):
                    return done("return" if k == back else "resume", k)
        if not committed:
            parallel = [k for k in order if tags[k] == _HOLD and candidates.offset[k] == 0.0
                        and candidates.factor[k] == maneuver.speed_factor and maneuver.offset_deg != 0.0]
            for k in parallel:
                if admissible(k, 0) and _resumable_parallel(distance[k], clearance["domain"][k], config) \
                        and feasible(k, order):
                    return done("parallel", k)
        if keep_index is not None and admissible(keep_index, 1) and feasible(keep_index, order):
            return done("commit" if committed else "keep", keep_index)
    # 3) 选新的避让速度：四层依次放宽（速度障碍外且合规 → 合规 → 近期不侵入（声明规则背离）→ 只要可执行）。
    pool = [k for k in order if k != keep_index]
    for tier in range(4):
        for k in pool:
            if admissible(k, tier) and feasible(k, order):
                extra = {}
                if tier >= 2:
                    extra["rules_relaxed" if tier == 3 else "intrusion_unavoidable"] = True
                if tags[k] == _NOMINAL:
                    return done("resume" if maneuver is not None else "nominal", k, **extra)
                return done("new", k, **extra)
    # 4) 都不通过：复核净距最大的已生成轨迹作最小风险参考，请求人工接管。
    reviewed = [(k, result) for k, result in gates.items() if result.trajectory is not None]
    if reviewed:
        k, _ = max(reviewed, key=lambda item: (-math.inf if item[1].clearance is None else item[1].clearance,
                                               -total[item[0]]))
        return done("emergency", k, emergency=True, takeover_request=True)
    return done("fallback", 0, emergency=True, takeover_request=True)


# 平行航线要比保持当前避让航向更“松”：它自己的推演在期望距离放大 (1 + resume_margin) 倍后也不冲突。
def _resumable_parallel(distance, domain, config):
    return not np.any(distance < domain * (1.0 + config.resume_margin))


# 门禁结果缓存（每拍每个候选最多复核一次）。
def _gate_cached(gates, k, gate, execution):
    if k not in gates:
        gates[k] = gate(execution)
    return gates[k]


# 没有目标时：正在避让或回航线的，偏离航线较多就走回归段，否则沿原航线。
def _without_targets(maneuver, path, position, course, now, config, limit, gate, encounters, risks, finish):
    if maneuver is not None and maneuver.mode == _RETURN:
        return finish("return", encounters, risks, maneuver, _execution(maneuver, path, position, limit))
    if len(path.points) > 2:
        route = Polyline(path.points[1:])
        s_route, lateral = route.project(position)
        if lateral > _RETURN_OFFSET:
            ahead = s_route + max(lateral / math.tan(math.radians(config.rejoin_angle_deg)), config.min_leg_length)
            point = tuple(route.point_at(min(ahead, route.length)))
            out = Maneuver(0.0, 1.0, 0.0, position, position, point, now, phase=1, mode=_RETURN)
            return finish("return", encounters, risks, out, _execution(out, path, position, limit))
    return finish("resume" if maneuver is not None else "clear", encounters, risks)


# 机动本身的代价：改向越大、降速越多越贵；有会遇局面时左转另加 weight_port。
def _change_costs(candidates, tags, encounters, config):
    cost = config.weight_course * (np.abs(candidates.offset) / 90.0) ** 2 + config.weight_speed * (1.0 - candidates.factor)
    if config.colregs_enabled and {e.role for e in encounters} - {"NONE"}:
        cost = cost + config.weight_port * (candidates.offset < 0)
    cost[0] = 0.0
    return cost


# 选中候选对应的机动：原航线为 None；继续当前机动保留原对象（保持航向的远点随船位更新）；其余从此刻开始。
def _maneuver_for(tag, candidates, k, courses, position, speed, config, now, maneuver, risky):
    targets = tuple(sorted(set(maneuver.targets if maneuver is not None else ()) | set(risky)))
    if tag == _NOMINAL:
        return None
    if tag == _KEEP:
        if maneuver.mode == _HOLD:
            far = _far_point(position, maneuver.course, speed * maneuver.speed_factor, config)
            return replace(maneuver, waypoint=far, rejoin=far, targets=targets)
        return replace(maneuver, targets=targets)
    factor = float(candidates.factor[k])
    if tag == _SLOW:
        return Maneuver(0.0, factor, 0.0, position, position, position, now, until=math.inf, mode=_SLOW,
                        targets=targets)
    if tag == _RETURN:
        rejoin = (float(candidates.bx[k]), float(candidates.by[k]))
        return Maneuver(0.0, 1.0, 0.0, position, position, rejoin, now, phase=1, mode=_RETURN, targets=targets)
    far = _far_point(position, float(courses[k]), speed * factor, config)
    return Maneuver(float(candidates.offset[k]), factor, 0.0, position, far, far, now, mode=_HOLD,
                    course=float(courses[k]), targets=targets)


# 保持航向的执行远点：一个推演时长的航程以外，LOS 在本拍生成的轨迹里不会到达它、也不会为它减速。
def _far_point(position, course, velocity, config):
    reach = max(velocity, 0.5) * config.horizon
    return (position[0] + reach * math.cos(course), position[1] + reach * math.sin(course))


# 候选的执行方式：保持航向为 [船位, 远点]，回归段为 [船位, 回归点, 其后的原航线]，降速沿原航线，原航线为 None。
def _execution_for(tag, candidates, k, courses, position, speed, config, path, limit, maneuver):
    if tag == _NOMINAL:
        return None
    if tag == _SLOW or (tag == _KEEP and maneuver.mode == _SLOW):
        return Execution(None, float(candidates.factor[k]))
    if tag == _RETURN or (tag == _KEEP and maneuver.mode == _RETURN):
        rejoin = (float(candidates.bx[k]), float(candidates.by[k]))
        out = Maneuver(0.0, 1.0, 0.0, position, position, rejoin, 0.0, phase=1, mode=_RETURN)
        return _execution(out, path, position, limit)
    course = maneuver.course if tag == _KEEP else float(courses[k])
    factor = float(candidates.factor[k])
    far = _far_point(position, course, speed * factor, config)
    return Execution(np.array([position, far], dtype=float), factor)
