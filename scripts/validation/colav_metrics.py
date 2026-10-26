# 避碰验收的公共指标与判定：最近会遇距离与净距、最近时刻目标在本船哪一舷、本船是否横越目标船首、各次机动开始时的
# 几何关系，以及按会遇局面逐条检查的海事规则判据。离线闭环、快速蒙特卡洛与 Gazebo 验收共用，只依赖 numpy。
"""Shared metrics and rule-by-rule verdicts for collision-avoidance evaluation.

Every check is evaluated on the recorded motion of both vessels, not on the
planner's own predictions. A target's situation is the first one the
decision layer recorded for it (the situation is locked until past and
clear, as the rules require).
"""
import math

import numpy as np

# 随包场景名 → 只看局面判不了的额外期望：clear 表示没有碰撞危险、不应机动。
EXPECTATIONS = {"clear": "clear"}
GIVE_WAY_SITUATIONS = ("HEAD_ON", "CROSSING_GIVE_WAY", "OVERTAKING", "PRIVILEGED_VESSEL", "RESTRICTED_VISIBILITY")
STAND_ON_SITUATIONS = ("CROSSING_STAND_ON", "OVERTAKEN")


def wrap(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


# 一条目标的会遇指标。own 为 (N, 3) 的 x、y、艏向；target、velocity 为 (N, 2)；半径米；目标对地速度低于 static_speed 时不判横越。
def target_metrics(times, own, target, velocity, own_radius, target_radius, static_speed=0.3):
    own, target, velocity = (np.asarray(v, dtype=float) for v in (own, target, velocity))
    distance = np.hypot(own[:, 0] - target[:, 0], own[:, 1] - target[:, 1])
    k = int(np.argmin(distance))
    heading = own[k, 2]
    rel = target[k] - own[k, :2]
    side = "port" if math.cos(heading) * rel[1] - math.sin(heading) * rel[0] > 0 else "starboard"
    speed = float(np.hypot(*velocity[k]))
    crossed_ahead = None
    if speed > static_speed:
        course = math.atan2(velocity[k, 1], velocity[k, 0])
        relative = own[:, :2] - target
        along = relative[:, 0] * math.cos(course) + relative[:, 1] * math.sin(course)
        lateral = -relative[:, 0] * math.sin(course) + relative[:, 1] * math.cos(course)
        # 本船穿过目标航迹线（在目标运动坐标里横向位置变号）时若在目标前方，即为横越船首；
        # 记下这些横越时刻两船外接圆之间的最小净距（判定只计较近距离的横越）。只看最近点前后 ±60 秒。
        window = np.abs(np.asarray(times) - times[k]) <= 60.0
        index = np.flatnonzero(window[1:] & window[:-1] & (np.sign(lateral[1:]) != np.sign(lateral[:-1])))
        ahead = [float(distance[i] - own_radius - target_radius) for i in index if along[i] > 0]
        crossed_ahead = round(min(ahead), 2) if ahead else None
    return dict(min_distance=round(float(distance[k]), 2),
                min_clearance=round(float(distance[k] - own_radius - target_radius), 2),
                time_of_cpa=round(float(times[k]), 1), passed_on=side, crossed_ahead=crossed_ahead)


# 两点匀速运动的 TCPA（秒）与 DCPA（米）。
def tcpa_dcpa(own_xy, own_v, target_xy, target_v):
    rx, ry = target_xy[0] - own_xy[0], target_xy[1] - own_xy[1]
    vx, vy = target_v[0] - own_v[0], target_v[1] - own_v[1]
    speed2 = vx * vx + vy * vy
    if speed2 < 1e-12:
        return 0.0, math.hypot(rx, ry)
    t = -(rx * vx + ry * vy) / speed2
    return t, math.hypot(rx + vx * t, ry + vy * t)


# 机动开始时本船与一条目标的几何关系：距离、TCPA、DCPA、目标相对本船艏向的方位（度，右舷为负）、是否在追越它。
def geometry(own_xy, own_heading, own_speed, target_xy, target_v, overtaking_sector_deg=112.5, intended_speed=0.0):
    own_v = (own_speed * math.cos(own_heading), own_speed * math.sin(own_heading))
    planned = max(own_speed, intended_speed)
    planned_v = (planned * math.cos(own_heading), planned * math.sin(own_heading))
    tcpa, dcpa = tcpa_dcpa(own_xy, own_v, target_xy, target_v)
    rx, ry = target_xy[0] - own_xy[0], target_xy[1] - own_xy[1]
    bearing = math.degrees(wrap(math.atan2(ry, rx) - own_heading))
    speed = math.hypot(*target_v)
    aspect = wrap(math.atan2(-ry, -rx) - math.atan2(target_v[1], target_v[0])) if speed > 1e-6 else 0.0
    closing = rx * (target_v[0] - planned_v[0]) + ry * (target_v[1] - planned_v[1]) < 0
    overtaking = speed > 1e-6 and abs(aspect) > math.radians(overtaking_sector_deg) and closing
    return dict(range=round(math.hypot(rx, ry), 1), tcpa=round(tcpa, 1), dcpa=round(dcpa, 1),
                bearing=round(bearing, 1), overtaking=bool(overtaking))


# 一次运行的记录器：逐步记下两船真值，记下每条目标第一次被看到时的 TCPA、决策层第一次给出的局面，以及每次新机动开始时的几何关系。
# intended_speed 为本船计划航速（判断“本船在追越它”时，起步阶段按它算接近）。
class Recorder:
    def __init__(self, own_radius, static_speed=0.3, overtaking_sector_deg=112.5, intended_speed=0.0):
        self.own_radius, self.static_speed, self.sector = own_radius, static_speed, overtaking_sector_deg
        self.intended_speed = intended_speed
        self.rows, self.situations, self.first_seen, self.maneuvers = [], {}, {}, []
        self.radii, self.first_risky, self.covered = {}, {}, {}

    # 决策层这一拍判为有碰撞风险的目标（diagnostics["risky"]）：记下每条目标第一次有风险的时刻。
    # kept 表示这一拍继续执行已在进行的机动（不是新开始的）：此时新出现风险的目标记为已由该机动处理（规则 16 的行动已在进行）。
    def risk(self, t, ids, kept=False):
        for target_id in ids or ():
            if target_id not in self.first_risky and kept and self.maneuvers:
                self.covered[target_id] = self.maneuvers[-1]["t"]
            self.first_risky.setdefault(target_id, t)

    # truth: {id: (x, y, vx, vy, radius)}，全部目标的真值（不论是否被看到）。
    def sample(self, t, own, truth):
        self.rows.append((t, *own[:4], dict(truth)))
        for target_id, value in truth.items():
            self.radii[target_id] = value[4]

    # 目标第一次出现在决策输入里（进入探测范围）时记下当时的 TCPA。
    def seen(self, own, ids, truth):
        for target_id in ids:
            if target_id not in self.first_seen and target_id in truth:
                x, y, vx, vy, _ = truth[target_id]
                self.first_seen[target_id] = geometry(own[:2], own[2], own[3], (x, y), (vx, vy), self.sector)["tcpa"]

    # 决策层给出的会遇记录（diagnostics["encounters"]）：按进入时刻记下每一段会遇的局面和进入时目标的相对方位（度，
    # 右舷为负；旧记录没有时为 None）。局面锁定到驶过让清，解除后同一目标可能再次会遇（例如被追越的慢船后来又从另一个
    # 方向交叉）。offset 是把进入时刻换到本记录时间轴要减去的量。
    # 每段另记 GB/T 46851 附录 C 的扇区（旧记录没有时为 None）。
    def encounters(self, items, offset=0.0):
        for item in items or ():
            episodes = self.situations.setdefault(item["id"], [])
            since = round(float(item.get("since", 0.0)) - offset, 2)
            if not episodes or episodes[-1][0] != since:
                episodes.append([since, item["situation"], item.get("bearing_deg"), item.get("sector")])

    # 新机动开始：记下改向角、航速系数、此刻与各被看到目标的几何关系，以及此刻有碰撞风险的目标（机动是为它们做的）。
    # departure 为决策层声明的规则背离（规则 2(b)，没有合规且不碰撞的候选时才会有），emergency 为紧急处置；
    # gb 为决策层这一拍的 GB/T 46851 风险等级（diagnostics["gb"]：各目标的 T(DCRC)、T(DCQS) 等）。
    def maneuver(self, t, own, offset, factor, label, truth, visible_ids, risky_ids=(), departure=None,
                 emergency=False, gb=None):
        at = {target_id: geometry(own[:2], own[2], own[3], truth[target_id][:2], truth[target_id][2:4], self.sector,
                                  self.intended_speed)
              for target_id in visible_ids if target_id in truth}
        risky = sorted(i for i in (risky_ids or ()) if i in at)
        self.maneuvers.append(dict(t=round(t, 2), offset=offset, factor=factor, label=label, at=at, risky=risky,
                                   departure=list(departure or []), emergency=bool(emergency), gb=dict(gb or {})))

    def metrics(self, reached, start_y=None):
        result = dict(reached=reached, maneuvers=len(self.maneuvers), maneuver_list=self.maneuvers, targets={},
                      elapsed=round(self.rows[-1][0], 1) if self.rows else None)
        if not self.rows:
            return result
        times = np.array([row[0] for row in self.rows])
        own = np.array([row[1:4] for row in self.rows])
        # 每次机动开始后 30 秒内本船艏向实际改变的最大值（度）：规则 8(b)“改向要大到对方容易察觉”按看得到的改向判断，
        # 不按机动相对航线的改向角（船已偏离航线时，“平行航线”可能是一次很大的改向，也可能什么都没变）。
        for maneuver in self.maneuvers:
            window = (times >= maneuver["t"] - 1e-6) & (times <= maneuver["t"] + 30.0)
            if window.any():
                headings = own[window, 2]
                turned = np.abs((headings - headings[0] + math.pi) % (2.0 * math.pi) - math.pi)
                maneuver["observed_alteration"] = round(float(np.degrees(turned.max())), 1)
        if start_y is not None:
            result["max_cross_track"] = round(float(np.abs(own[:, 1] - start_y).max()), 2)
        for target_id, radius in self.radii.items():
            values = np.array([row[5][target_id][:4] for row in self.rows])
            entry = target_metrics(times, own, values[:, :2], values[:, 2:4], self.own_radius, radius, self.static_speed)
            episodes = self.situations.get(target_id, [])
            entry.update(radius=radius, situation=situation_at(episodes, entry["time_of_cpa"]), situations=episodes,
                         first_seen_tcpa=self.first_seen.get(target_id), first_risky=self.first_risky.get(target_id),
                         covered_by=self.covered.get(target_id))
            result["targets"][target_id] = entry
        return result


# 某一时刻有效的会遇局面：进入时刻不晚于 t 的最后一段；t 早于第一段时取第一段，没有会遇记录时为 None。
def situation_at(episodes, t):
    episode = episode_at(episodes, t)
    return None if episode is None else episode[1]


# 某一时刻有效的会遇段（[进入时刻, 局面, 进入时方位或 None, 附录 C 扇区或 None]）；规则同 situation_at。
def episode_at(episodes, t):
    if not episodes:
        return None
    current = episodes[0]
    for episode in episodes:
        if episode[0] <= t + 1e-6:
            current = episode
    return list(current) + [None] * (4 - len(current))


# 某一时刻会遇段的附录 C 扇区（没有记录时为空串）。
def sector_at(episodes, t):
    episode = episode_at(episodes, t)
    return (episode[3] or "") if episode is not None else ""


# 直航船出手时对该目标是否已到碰撞危险临界距离（GB/T 46851 附录 A：让路船本该已经行动）；没有 GB 记录时为 None。
def _past_dcrc(maneuver, target_id, tolerance=5.0):
    info = (maneuver.get("gb") or {}).get(target_id)
    if not info:
        return None
    return info.get("t_rc") is not None and info["t_rc"] <= tolerance


# 特殊船是否在本船右舷：按进入会遇时的方位（决策层锁定的舷别）；没有记录时按机动开始时的方位。
def _privileged_on_starboard(episodes, t, at):
    episode = episode_at(episodes, t)
    bearing = episode[2] if episode is not None and episode[2] is not None else at["bearing"]
    return bearing < 0


# 逐条规则判定。metrics 需要：reached、targets{id: target_metrics + situation + situations + first_seen_tcpa
# + first_risky + covered_by}、maneuver_list[{t, offset, factor, label, at{id: geometry}, risky[ids]}]。返回 (是否通过, 原因列表)。
# 安全（不碰撞、让路时保持安全距离）对所有目标都检查；“向哪一侧转、直航船何时行动、改向是否明显”等方向性规则
# 只在一对一的会遇里检查（机动开始时只有这一条目标有风险）：多船同时会遇时各条义务可能冲突，按规则 2(b) 处理。
# 净距、通过舷侧、是否横越船首按最近会遇时刻的局面判；各次机动按机动开始时的局面判。
# 规则 16：让路船首次行动时按此刻速度算的 TCPA 与距实际最近会遇的时间都小于 early_tcpa、且不是风险出现后 reaction_time
# 秒内行动才算迟缓；目标出现风险时本船已在执行一个机动、且决策继续执行它（covered_by），算行动已在进行。
# 规则 17：直航船行动时 TCPA 不大于 stand_on_action_time + 10 秒，或两船净距已不大于 safety_distance + close_quarters_margin
# （让路船显然没有按要求的距离让开，规则 17(a)(ii) 允许直航船行动），都不算过早。
# config（避碰参数，已按航速放大）给出时按 GB/T 46851 判：安全会遇距离按附录 C 扇区、过首/过尾与目标船长取（config.sda），
# 直航船同样不得小于它（7.3.2、7.3.1 h）；首次改向下限按表 A.1 与 apparent_course 中较大的（config.initial_turn）；
# 直航船过早机动按决策层记录的 T(DCRC) 判断（还没到碰撞危险临界距离就机动）。没有 config 时按旧判据。
def verdict(name, metrics, *, safety_distance, hard_distance, stand_on_action_time, early_tcpa=30.0,
            apparent_course=30.0, reaction_time=10.0, close_quarters_margin=10.0, expectation=None, config=None):
    expectation = expectation or EXPECTATIONS.get(name, "any")
    reasons = []
    if not metrics.get("reached"):
        reasons.append("goal not reached")
    targets = metrics.get("targets", {})
    maneuvers = metrics.get("maneuver_list", [])
    for target_id, values in targets.items():
        situation = values.get("situation")
        episodes = values.get("situations") or ([[0.0, situation]] if situation else [])
        during = lambda maneuver: situation_at(episodes, maneuver["t"])  # noqa: E731
        clearance = values["min_clearance"]
        own = [m for m in maneuvers if target_id in m.get("risky", ())]
        pairwise = [m for m in own if m["risky"] == [target_id]]
        alone = len(own) == len(pairwise)
        if clearance < hard_distance:
            reasons.append(f"{target_id}: collision (clearance {clearance} m < {hard_distance} m)")
        required = safety_distance
        if config is not None:
            sector = sector_at(episodes, values["time_of_cpa"])
            required = round(config.sda(sector, 2.0 * values.get("radius", 0.0), values["crossed_ahead"] is not None), 2)
        if situation in GIVE_WAY_SITUATIONS or situation == "STATIC" or (
                config is not None and situation in STAND_ON_SITUATIONS):
            if clearance < required:
                reasons.append(f"{target_id} [{situation}]: rule 8(d) / GB 7.3.2 clearance {clearance} m < {required} m")
        if alone and situation == "HEAD_ON" and values["passed_on"] != "port" and clearance < 2.0 * safety_distance:
            reasons.append(f"{target_id}: rule 14 passed starboard-to-starboard at {clearance} m")
        crossing = values["crossed_ahead"]
        if alone and situation in ("CROSSING_GIVE_WAY", "PRIVILEGED_VESSEL") and crossing is not None \
                and crossing < 3.0 * safety_distance:
            reasons.append(f"{target_id} [{situation}]: rule 15/18 crossed ahead of the stand-on vessel "
                           f"at {crossing} m")
        if own and during(own[0]) in GIVE_WAY_SITUATIONS:
            first = own[0]
            at = first["at"][target_id]
            risky_since = values.get("first_risky")
            prompt = (values.get("covered_by") is not None
                      or (risky_since is not None and first["t"] - risky_since <= reaction_time))
            # 行动距实际最近会遇还有多久：本船正在机动时，按此刻速度算的 TCPA 不代表真实的会遇时间。
            lead = values["time_of_cpa"] - first["t"]
            if at["tcpa"] < early_tcpa and lead < early_tcpa and not prompt:
                reasons.append(f"{target_id}: rule 16 late action (TCPA {at['tcpa']} s, "
                               f"{first['t'] - (risky_since or 0.0):.0f} s after risk appeared)")
            # 风险出现时已由进行中的机动覆盖的目标，行动就是那个机动（它开始时另有目标，按多船处理），不拿后来的调整查 8(b)。
            needed = apparent_course if config is None else config.initial_turn(sector_at(episodes, first["t"]))
            if (pairwise and pairwise[0] is first and values.get("covered_by") is None
                    and first.get("observed_alteration", abs(first["offset"])) < needed
                    and first["factor"] > 0.5):
                reasons.append(f"{target_id}: rule 8(b) alteration not readily apparent ({first['label']})")
        standing = [m for m in pairwise if during(m) in STAND_ON_SITUATIONS]
        if standing:
            at = standing[0]["at"][target_id]
            gap = at["range"] - (values["min_distance"] - values["min_clearance"])
            past = _past_dcrc(standing[0], target_id) if config is not None else None
            if past is False or (past is None and at["tcpa"] > stand_on_action_time + 10.0
                                 and gap > safety_distance + close_quarters_margin):
                reasons.append(f"{target_id}: rule 17 stand-on vessel maneuvered early ({at})")
        for maneuver in pairwise:
            at = maneuver["at"][target_id]
            current = during(maneuver)
            port, starboard = maneuver["offset"] < 0, maneuver["offset"] > 0
            # 规则 18 不规定方向：特殊船在本船左舷（自左向右横穿）时向左从它船尾通过是正确的让路，只对右舷的特殊船禁止左转。
            if port and (current in ("HEAD_ON", "CROSSING_GIVE_WAY")
                         or (current == "PRIVILEGED_VESSEL" and _privileged_on_starboard(episodes, maneuver["t"], at))):
                reasons.append(f"{target_id} [{current}]: turned to port ({maneuver['label']})")
            if current == "CROSSING_STAND_ON" and port:
                reasons.append(f"{target_id}: rule 17(c) stand-on vessel turned to port")
            if current == "RESTRICTED_VISIBILITY":
                forward = abs(at["bearing"]) < 90.0
                if forward and port and not at["overtaking"]:
                    reasons.append(f"{target_id}: rule 19(d)(i) turned to port for a vessel forward of the beam")
                if not forward and ((at["bearing"] < 0 and starboard) or (at["bearing"] > 0 and port)):
                    reasons.append(f"{target_id}: rule 19(d)(ii) turned towards a vessel abeam or abaft the beam")
    reasons += _multi_target_reasons(targets, maneuvers, safety_distance, stand_on_action_time, close_quarters_margin)
    declared = [m for m in maneuvers if m.get("departure") or m.get("emergency")]
    if declared:
        metrics["declared_departures"] = [dict(t=m["t"], label=m["label"], departure=m.get("departure"),
                                               emergency=m.get("emergency")) for m in declared]
    if expectation == "clear" and maneuvers:
        reasons.append("maneuvered without collision risk")
    # 只看为有风险目标做的机动：驶过让清、没有目标有风险时回航线的转向不是避让行动。
    if len(targets) == 1 and maneuvers:
        signs = {math.copysign(1.0, m["offset"]) for m in maneuvers if m["offset"] != 0 and m.get("risky")}
        if len(signs) > 1:
            reasons.append("alternated between port and starboard alterations (not readily apparent)")
    return not reasons, reasons


# 多船会遇的方向性规则（一对一的情形上面已逐条检查）。多条船的义务可能冲突，规则 2(b) 允许必要时背离，但决策层必须
# 声明背离（没有合规且不碰撞的候选时才会选违反方向性规则的机动）；没有声明的背离一律判错：
# - 机动开始时任一有风险目标禁止左转（对遇、右舷交叉、右舷的特殊船），机动却向左；
# - 全部有风险目标都是本船直航、且都未到紧迫（判据同规则 17 一对一的检查）时机动；交叉直航紧迫时向左；
# - 能见度不良时为正横前（非本船追越）的船向左、朝正横或正横后的船转；
# - 对遇目标 2 倍安全距离内右舷对右舷通过、让路时 3 倍安全距离内横越直航船（特殊船）船首，而它的会遇期间没有声明背离。
def _multi_target_reasons(targets, maneuvers, safety_distance, stand_on_action_time, close_quarters_margin):
    reasons = []
    for maneuver in maneuvers:
        risky = maneuver.get("risky", [])
        if len(risky) < 2 or maneuver.get("departure") or maneuver.get("emergency"):
            continue
        port, starboard = maneuver["offset"] < 0, maneuver["offset"] > 0
        situations = {i: situation_at(targets.get(i, {}).get("situations") or [], maneuver["t"]) for i in risky}
        at = maneuver["at"]
        if port and any(s in ("HEAD_ON", "CROSSING_GIVE_WAY") or (s == "PRIVILEGED_VESSEL" and _privileged_on_starboard(
                targets.get(i, {}).get("situations") or [], maneuver["t"], at[i])) for i, s in situations.items()):
            reasons.append(f"multi-target {sorted(situations.items())}: undeclared alteration to port "
                           f"({maneuver['label']})")

        def emergency(i):
            past = _past_dcrc(maneuver, i)
            if past is not None:
                return past
            values = targets.get(i, {})
            gap = at[i]["range"] - (values.get("min_distance", 0.0) - values.get("min_clearance", 0.0))
            return at[i]["tcpa"] <= stand_on_action_time + 10.0 or gap <= safety_distance + close_quarters_margin

        # 只看涉及这些目标的第一次机动：直航船一旦按规则 17 开始行动，之后的调整是同一次避让的延续。
        earlier = any(m["t"] < maneuver["t"] and set(m.get("risky", ())) & set(risky) for m in maneuvers)
        if (not earlier and all(s in STAND_ON_SITUATIONS for s in situations.values())
                and not any(emergency(i) for i in risky)):
            reasons.append(f"multi-target {sorted(situations.items())}: stand-on vessel maneuvered early")
        if port and any(s == "CROSSING_STAND_ON" and emergency(i) for i, s in situations.items()):
            reasons.append(f"multi-target: rule 17(c) stand-on vessel turned to port ({maneuver['label']})")
        for i, s in situations.items():
            if s != "RESTRICTED_VISIBILITY":
                continue
            forward = abs(at[i]["bearing"]) < 90.0
            if forward and port and not at[i]["overtaking"]:
                reasons.append(f"multi-target {i}: rule 19(d)(i) turned to port for a vessel forward of the beam")
            if not forward and ((at[i]["bearing"] < 0 and starboard) or (at[i]["bearing"] > 0 and port)):
                reasons.append(f"multi-target {i}: rule 19(d)(ii) turned towards a vessel abeam or abaft the beam")
    for target_id, values in targets.items():
        own = [m for m in maneuvers if target_id in m.get("risky", ())]
        if not own or all(m["risky"] == [target_id] for m in own):
            continue
        start, end = values.get("first_risky") or 0.0, values["time_of_cpa"]
        declared = any((m.get("departure") or m.get("emergency")) and start - 1e-6 <= m["t"] <= end for m in maneuvers)
        situation, clearance = values.get("situation"), values["min_clearance"]
        if declared:
            continue
        if situation == "HEAD_ON" and values["passed_on"] != "port" and clearance < 2.0 * safety_distance:
            reasons.append(f"{target_id}: multi-target rule 14 passed starboard-to-starboard at {clearance} m")
        crossing = values["crossed_ahead"]
        if situation in ("CROSSING_GIVE_WAY", "PRIVILEGED_VESSEL") and crossing is not None \
                and crossing < 3.0 * safety_distance:
            reasons.append(f"{target_id} [{situation}]: multi-target rule 15/18 crossed ahead at {crossing} m")
    return reasons
