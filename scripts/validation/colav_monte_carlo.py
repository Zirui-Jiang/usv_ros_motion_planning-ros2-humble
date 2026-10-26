#!/usr/bin/env python3
# 快速蒙特卡洛：直接调用战术避碰层（collision_avoidance.decide），本船按推演用的同一运动模型理想跟踪执行折线，
# 目标船不配合（匀速直航、不让路）。用于在大量随机会遇下逐条检查避碰与海事规则，不需要 ROS。
"""Fast closed-loop Monte Carlo of the tactical collision-avoidance layer.

Own vessel: yaw-rate and acceleration limited pure pursuit of the executed
polyline (the same model the tactical layer rolls out), decisions every
``--decision-period`` seconds. Targets: non-cooperative constant-velocity
vessels from ``random_encounter`` within the stated envelope (target speed
<= ``--speed-ratio`` x own speed, detection range, 1-3 targets, optional
privileged vessel categories and restricted visibility). Each run is judged
rule by rule by ``colav_metrics.verdict`` on the recorded motion.
"""
import argparse
import json
import math
from multiprocessing import Pool
from pathlib import Path
import random
import sys
import time

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
for relative in ("src/core/shared/common", "src/core/decision_module/collision_avoidance", "src/sim_env"):
    sys.path.insert(0, str(ROOT / relative))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from collision_avoidance import AvoidanceConfig, Kinematics, Memory, PlanarModel, Polyline, Target, decide  # noqa: E402
from common.models import USVModel  # noqa: E402
from sim_env.target_scenario import TargetPlan  # noqa: E402
from colav_metrics import Recorder, verdict  # noqa: E402

START, GOAL = (23.0, -10.0, 0.0), (323.0, -10.0)
DYNAMICS = ROOT / "src/core/shared/usv_navigation/config/robots"
PRIVILEGED = ("not_under_command", "restricted", "constrained", "fishing", "sailing")


# 随机会遇（在适用范围内）：1~max_targets 条不配合的目标，各自从随机方位以随机速度（不超过本船 speed_ratio 倍）
# 驶向本船航线上 40~120 秒后的会遇点，会遇点横向偏移 ±dcpa 米；以 privileged 的概率是规则 18 的特殊船。
# traffic > 0 时改为连续航行：航线长 route_length 米，traffic 条目标的会遇时刻在整段航程上均匀随机。
# 开始时离本船不到 min_range 米的目标重抽（与本船航向接近、速度相近的目标会生成在本船旁边，那是一开始就处在
# 近距离的局面，不属于“会遇从远处形成”的适用范围）。
# maneuvering > 0 时每条目标以这个概率在途中改向一次（范围外的压力测试）：在开出后 20 秒到会遇前 10 秒之间的随机时刻
# 向随机一侧转 30～90 度，之后直航。
# max_target_speed 为目标对地航速上限（米/秒）；高速时“本船的 1.5 倍”会超过实际交通的航速。
def random_encounter(seed, *, speed=2.0, speed_ratio=1.5, max_targets=3, dcpa=15.0, privileged=0.15,
                     traffic=0, route_length=300.0, min_range=100.0, maneuvering=0.0, max_target_speed=math.inf):
    rng = random.Random(seed)
    count = traffic if traffic > 0 else rng.randint(1, max_targets)
    last_meet = 120.0 if traffic <= 0 else max(60.0, route_length / speed - 20.0)
    plans = []
    for index in range(count):
        for _ in range(1000):
            meet = rng.uniform(40.0, last_meet)
            own_x = START[0] + speed * (meet - 3.0)
            heading = math.radians(rng.uniform(-180.0, 180.0))
            target_speed = rng.uniform(0.5, min(speed_ratio * speed, max_target_speed))
            offset = rng.uniform(-dcpa, dcpa)
            meet_x, meet_y = own_x - offset * math.sin(heading), START[1] + offset * math.cos(heading)
            x = meet_x - target_speed * meet * math.cos(heading)
            y = meet_y - target_speed * meet * math.sin(heading)
            if math.hypot(x - START[0], y - START[1]) >= min_range:
                break
        category = rng.choice(PRIVILEGED) if rng.random() < privileged else ""
        waypoints = ()
        if maneuvering > 0.0 and rng.random() < maneuvering and meet > 30.0:
            turn_at = rng.uniform(20.0, meet - 10.0)
            turn_x, turn_y = x + target_speed * turn_at * math.cos(heading), y + target_speed * turn_at * math.sin(heading)
            new_heading = heading + math.radians(rng.choice((-1.0, 1.0)) * rng.uniform(30.0, 90.0))
            waypoints = ((turn_x, turn_y), (turn_x + 5000.0 * math.cos(new_heading),
                                            turn_y + 5000.0 * math.sin(new_heading)))
        plans.append(TargetPlan(f"t{index}", x, y, heading, target_speed, rng.uniform(4.0, 12.0),
                                rng.uniform(2.0, 4.0), waypoints=waypoints, category=category))
    return tuple(plans)


# 本船沿折线纯追踪一步：返回新的 (x, y, psi, u)。
def _step(state, line, speed, config, kinematics, dt, goal_tolerance):
    x, y, psi, u = state
    arc, _ = line.project((x, y))
    ahead = line.point_at(min(line.length, arc + max(5.0, 2.5 * u)))
    error = math.atan2(ahead[1] - y, ahead[0] - x) - psi
    error = (error + math.pi) % (2 * math.pi) - math.pi
    rate = max(-kinematics.yaw_rate_max, min(kinematics.yaw_rate_max, kinematics.kp_yaw * error))
    # 剩余航程取沿线剩余与到终点直线距离中较大的一个；离终点不远时按艏向误差减速（像 LOS 那样先转正再走），
    # 否则偏在终点一侧时会以转弯半径大于剩余距离的速度绕着终点打圈。
    end = line.points[-1]
    remaining = max(line.length - arc, math.hypot(end[0] - x, end[1] - y))
    command = min(speed, math.sqrt(2.0 * config.deceleration * max(remaining - goal_tolerance, 0.0)))
    if remaining < 10.0 * max(speed, 1.0):
        command *= max(0.1, math.cos(error))
    u = u + max(-config.deceleration * dt, min(config.acceleration * dt, command - u))
    middle = psi + 0.5 * rate * dt
    return x + u * math.cos(middle) * dt, y + u * math.sin(middle) * dt, psi + rate * dt, u


# 跑一次：返回 (metrics, 逐次决定耗时毫秒)。dropout 为每次决定时每条目标漏检的概率，noise 为位置噪声标准差（米）。
def run(plans, config, *, speed=2.0, detection=300.0, horizon=None, decision_period=1.0, dt=0.25,
        own_radius=1.25, kinematics=Kinematics(), route_length=300.0, dropout=0.0, noise=0.0, seed=0, dynamics=None):
    goal = (START[0] + route_length, START[1])
    horizon = horizon if horizon is not None else route_length / speed + 300.0
    rng = random.Random(seed * 7919 + 1)
    state = (START[0], START[1], START[2], 0.0)
    route = Polyline([START[:2], goal])
    memory, follow, factor = Memory(), route, 1.0
    recorder = Recorder(own_radius, config.static_speed, config.overtaking_sector_deg, speed)
    t, next_decision, next_sample, reached, timings = 0.0, 0.0, 0.0, False, []
    while t <= horizon:
        truth = {}
        for plan in plans:
            px, py, _, vx, vy = plan.state(t)
            truth[plan.id] = (px, py, vx, vy, plan.radius)
        if t >= next_decision - 1e-9:
            next_decision += decision_period
            x, y = state[:2]
            visible = [p for p in plans if math.hypot(truth[p.id][0] - x, truth[p.id][1] - y) <= detection]
            recorder.seen(state, [p.id for p in visible], truth)
            # 故障注入：漏检（这一帧没有这条目标）与位置噪声。
            detected = [p for p in visible if rng.random() >= dropout]
            targets = [Target(p.id, truth[p.id][0] + rng.gauss(0.0, noise) if noise else truth[p.id][0],
                              truth[p.id][1] + rng.gauss(0.0, noise) if noise else truth[p.id][1],
                              *truth[p.id][2:4], p.radius, t, "mc", p.category) for p in detected]
            # 与规划进程一样：原航线 = 船位接回航线前方的点，再到终点。
            arc, _ = route.project((x, y))
            path = [(x, y)]
            if route.length - arc > 6.0:
                path.append(tuple(route.point_at(arc + 5.0)))
            path.append(goal)
            begun = time.perf_counter()
            decision = decide((x, y), state[2], state[3], t, np.array(path), speed, targets, memory, config,
                              own_radius=own_radius, kinematics=kinematics, dynamics=dynamics,
                              body_velocity=(state[3], 0.0, 0.0), terminal=True)
            timings.append((time.perf_counter() - begun) * 1000.0)
            recorder.encounters(decision.diagnostics.get("encounters"))
            before, memory = memory.maneuver, decision.memory
            maneuver = memory.maneuver
            kept = maneuver is not None and before is not None and maneuver.started == before.started
            recorder.risk(t, decision.diagnostics.get("risky"), kept)
            if maneuver is not None and not kept:
                recorder.maneuver(t, state, maneuver.offset_deg, maneuver.speed_factor, maneuver.label(), truth,
                                  [p.id for p in visible], decision.diagnostics.get("risky"),
                                  decision.diagnostics.get("rule_departure"), decision.diagnostics.get("emergency"),
                                  decision.diagnostics.get("gb"))
            execution = decision.execution
            points = path if execution is None or execution.points is None else execution.points
            follow, factor = Polyline(points), (1.0 if execution is None else execution.speed_factor)
        if abs(round(t / 0.5) * 0.5 - t) < 1e-9:
            recorder.sample(t, state, truth)
        if math.hypot(state[0] - goal[0], state[1] - goal[1]) < 3.0:
            reached = True
            break
        state = _step(state, follow, speed * factor, config, kinematics, dt, 1.0)
        t = round(t + dt, 6)
    return recorder.metrics(reached, START[1]), timings


# 第二层可达性校核用的三自由度模型（取船模 YAML 的 dynamics 段）；none 时不做这一层。
def planar_model(robot, config):
    if robot == "none":
        return None
    values = yaml.safe_load((DYNAMICS / robot / f"dynamics_{robot}.yaml").read_text(encoding="utf-8"))["dynamics"]
    return PlanarModel.from_model(USVModel.from_mapping(values), config.reachability_thrust_limit)


# 船体外接圆半径（米）：船模 YAML 的 navigation.footprint_*，没有时用 Otter 的 2.2 × 1.2 米。
def hull_radius(robot):
    document = yaml.safe_load((DYNAMICS / robot / f"dynamics_{robot}.yaml").read_text(encoding="utf-8"))
    footprint = document.get("navigation") or {}
    return 0.5 * math.hypot(footprint.get("footprint_length", 2.2), footprint.get("footprint_width", 1.2))


def _job(job):
    seed, overrides, options = job
    config = AvoidanceConfig.from_mapping(overrides)
    plans = random_encounter(seed, speed=options["speed"], speed_ratio=options["speed_ratio"],
                             max_targets=options["max_targets"], dcpa=options["dcpa"],
                             privileged=options["privileged"], traffic=options["traffic"],
                             route_length=options["route_length"], min_range=options.get("min_range", 100.0),
                             maneuvering=options.get("maneuvering", 0.0),
                             max_target_speed=options.get("max_target_speed", math.inf))
    robot = options.get("robot", "otter")
    dynamics = options.get("dynamics", "auto")
    metrics, timings = run(plans, config, speed=options["speed"], detection=options["detection"],
                           decision_period=options["decision_period"], route_length=options["route_length"],
                           dropout=options["dropout"], noise=options["noise"], seed=seed, own_radius=hull_radius(robot),
                           dynamics=planar_model(robot if dynamics == "auto" else dynamics, config))
    # 判据的要求净距与决策层一致：按本船计划航速放大。
    passed, reasons = verdict(f"seed{seed}", metrics, config=config.scaled(options["speed"]),
                              safety_distance=config.scaled(options["speed"]).safety_distance,
                              hard_distance=config.hard_distance, stand_on_action_time=config.stand_on_action_time,
                              apparent_course=config.apparent_course_deg)
    return dict(seed=seed, passed=passed, reasons=reasons, metrics=metrics,
                plans=[dict(id=p.id, x=round(p.x, 2), y=round(p.y, 2), heading_deg=round(math.degrees(p.heading), 2),
                            speed=round(p.speed, 3), length=round(p.length, 2), width=round(p.width, 2),
                            category=p.category) for p in plans],
                decide_ms_p50=float(np.percentile(timings, 50)), decide_ms_max=float(np.max(timings)))


# 命令行覆盖值：按 JSON 解析（数、布尔、列表），不是合法 JSON 时当字符串（例如 local_planner=dwa）。
def parse_value(text):
    try:
        return json.loads(text)
    except json.JSONDecodeError:
        return text


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs", type=int, default=200)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--speed", type=float, default=2.0)
    parser.add_argument("--speed-ratio", type=float, default=1.5)
    parser.add_argument("--max-targets", type=int, default=3)
    parser.add_argument("--dcpa", type=float, default=15.0)
    parser.add_argument("--privileged", type=float, default=0.15)
    parser.add_argument("--detection", type=float, default=300.0)
    parser.add_argument("--decision-period", type=float, default=1.0)
    parser.add_argument("--restricted-visibility", action="store_true")
    parser.add_argument("--traffic", type=int, default=0, help="continuous voyage with this many targets")
    parser.add_argument("--route-length", type=float, default=300.0)
    parser.add_argument("--dropout", type=float, default=0.0, help="per-decision missed-detection probability")
    parser.add_argument("--noise", type=float, default=0.0, help="target position noise std (m)")
    parser.add_argument("--min-range", type=float, default=100.0, help="minimum initial target range (m)")
    parser.add_argument("--maneuvering", type=float, default=0.0,
                        help="probability that a target alters course once on the way (out-of-envelope stress)")
    parser.add_argument("--set", action="append", default=[], help="avoidance parameter override key=value (JSON)")
    parser.add_argument("--robot", default="otter", choices=["otter", "wamv"],
                        help="own vessel: hull radius and the default three-DOF model")
    parser.add_argument("--dynamics", default="auto", choices=["auto", "otter", "wamv", "none"],
                        help="hull model of the three-DOF reachability check (auto = --robot, none disables it)")
    parser.add_argument("--max-target-speed", type=float, default=math.inf, help="target speed cap (m/s)")
    parser.add_argument("--jobs", type=int, default=3)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    overrides = {key: parse_value(value) for key, value in (item.split("=", 1) for item in args.set)}
    if args.restricted_visibility:
        overrides["restricted_visibility"] = True
    options = dict(speed=args.speed, speed_ratio=args.speed_ratio, max_targets=args.max_targets, dcpa=args.dcpa,
                   privileged=args.privileged, detection=args.detection, decision_period=args.decision_period,
                   traffic=args.traffic, route_length=args.route_length, dropout=args.dropout, noise=args.noise,
                   min_range=args.min_range, dynamics=args.dynamics, maneuvering=args.maneuvering, robot=args.robot,
                   max_target_speed=args.max_target_speed)
    args.output.mkdir(parents=True, exist_ok=False)
    jobs = [(args.seed + i, overrides, options) for i in range(args.runs)]
    begun = time.perf_counter()
    with Pool(max(1, args.jobs)) as pool:
        results = pool.map(_job, jobs, chunksize=1)
    failures = [r for r in results if not r["passed"]]
    for item in failures:
        (args.output / f"seed{item['seed']}.json").write_text(json.dumps(item, indent=1), encoding="utf-8")
    situations = {}
    clearances = []
    for item in results:
        for values in item["metrics"]["targets"].values():
            situations[values["situation"]] = situations.get(values["situation"], 0) + 1
            clearances.append(values["min_clearance"])
    # 声明了规则背离（规则 2(b)）或紧急处置的运行：不判错，但逐条列出供人工复核。
    declared = [dict(seed=r["seed"], items=r["metrics"]["declared_departures"]) for r in results
                if r["metrics"].get("declared_departures")]
    summary = dict(runs=len(results), passed=len(results) - len(failures), options=options, overrides=overrides,
                   declared_departures=declared,
                   situations=situations, min_clearance=min(clearances) if clearances else None,
                   clearance_p05=float(np.percentile(clearances, 5)) if clearances else None,
                   decide_ms_p50=float(np.median([r["decide_ms_p50"] for r in results])),
                   decide_ms_max=float(max(r["decide_ms_max"] for r in results)),
                   slowest=[dict(seed=r["seed"], decide_ms_max=round(r["decide_ms_max"], 1))
                            for r in sorted(results, key=lambda r: -r["decide_ms_max"])[:5]],
                   wall_s=round(time.perf_counter() - begun, 1),
                   failures=[dict(seed=r["seed"], reasons=r["reasons"]) for r in failures])
    (args.output / "summary.json").write_text(json.dumps(summary, indent=1), encoding="utf-8")
    print(json.dumps({k: v for k, v in summary.items() if k != "failures"}, indent=1))
    for item in failures[:40]:
        print(f"FAIL seed{item['seed']}: {'; '.join(item['reasons'])}")


if __name__ == "__main__":
    main()
