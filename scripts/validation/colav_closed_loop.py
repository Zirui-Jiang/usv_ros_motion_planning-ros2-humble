#!/usr/bin/env python3
# 离线闭环避碰仿真：真实的规划进程函数（plan_navigation，含避碰层）+ 真实的航控算法（默认 ADRC）+ 三自由度动力学，
# 目标船按场景文件或随机会遇匀速运动、不让路。用来在 Gazebo 之前批量逐条检查净距、到达和海事规则。
"""Offline closed-loop evaluation of dynamic collision avoidance.

The planner runs synchronously (no worker latency) on an open-water rolling
costmap; the controller and the planar dynamics are the project's own pure
Python implementations, so the decision logic, LOS generation and tracking
are the same code as in ROS. Targets farther than ``--detection`` metres are
not passed to the planner, like a radar's range. Results are rough
performance evidence, not a substitute for the Gazebo acceptance in
``colav_gazebo.py``.
"""
import argparse
from dataclasses import replace
import json
import math
from multiprocessing import Pool
from pathlib import Path
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
for relative in ("src/core/shared/common", "src/core/decision_module/path_planner",
                 "src/core/decision_module/path_processor", "src/core/decision_module/collision_avoidance",
                 "src/core/decision_module/trajectory_planner", "src/core/control_module/controller",
                 "src/core/shared/usv_navigation", "src/core/decision_module/usv_decision", "src/sim_env"):
    sys.path.insert(0, str(ROOT / relative))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from collision_avoidance import Memory, Target  # noqa: E402
from common.dynamics import step_dynamics  # noqa: E402
from common.models import AlgorithmStatus, ControlCommand, GridSnapshot, USVModel, VesselState  # noqa: E402
from controller.controller_factory import create_controller  # noqa: E402
from trajectory_planner.trajectory import restart_trajectory_clock  # noqa: E402
from usv_decision.avoidance import AvoidanceInput, avoidance_config, own_radius  # noqa: E402
from usv_decision.runtime import PlanningRequest, plan_navigation  # noqa: E402
from usv_navigation.configuration import C, T, load_project_parameters, resolve_parameters, section  # noqa: E402
from usv_navigation.protocol import route_window  # noqa: E402
from sim_env.target_scenario import load_scenario, scenario_goal  # noqa: E402
from colav_metrics import Recorder, verdict as shared_verdict  # noqa: E402
from colav_monte_carlo import random_encounter  # noqa: E402

CONFIG = ROOT / "src/core/shared/usv_navigation/config"
SCENARIOS = ROOT / "src/sim_env/config/targets"
START, GOAL = (23.0, -10.0, 0.0), (323.0, -10.0, 0.0)


# 按项目 YAML 得到有效参数（与 launch 相同的四份文件），可覆盖若干键。
def parameters(robot="otter", controller=None, overrides=None):
    values = load_project_parameters(
        CONFIG / f"robots/{robot}/dynamics_{robot}.yaml", CONFIG / f"robots/{robot}/controller_params_{robot}.yaml",
        CONFIG / "trajectory_planner/trajectory_planner_params.yaml", CONFIG / "path_planner/common_planner_params.yaml")
    changes = dict(overrides or {})
    if controller:
        changes[C + "controller_name"] = controller
    if changes:
        values = resolve_parameters({**values, **changes})
    return values


# 以船为中心滚动的开阔水面代价地图（与 Nav2 滚动窗口一样随船移动，原点按分辨率取整）。
def rolling_grid(x, y, stamp, size=400.0, resolution=0.5, frame="otter/map"):
    cells = int(size / resolution)
    origin_x = math.floor((x - size / 2) / resolution) * resolution
    origin_y = math.floor((y - size / 2) / resolution) * resolution
    return GridSnapshot(np.zeros((cells, cells), np.uint8), resolution, origin_x, origin_y, stamp, frame)


# 目标在时刻 t 的真值 {id: (x, y, vx, vy, radius)}。
def truth_at(plans, t):
    result = {}
    for plan in plans:
        x, y, _, vx, vy = plan.state(t)
        result[plan.id] = (x, y, vx, vy, plan.radius)
    return result


# 跑一个场景：返回指标与计时。
def run_scenario(plans, *, cfg, speed=2.0, start=START, goal=GOAL, horizon=500.0, detection=300.0,
                 planning_period=0.2, control_period=0.1):
    model = USVModel.from_mapping(section(cfg, "dynamics."))
    controller_name = cfg[C + "controller_name"]
    controller = create_controller(controller_name, model, section(cfg, C + controller_name + "_controller."),
                                   section(cfg, C + "lateral_controller."))
    config = avoidance_config(cfg)
    recorder = Recorder(own_radius(cfg), config.static_speed, config.overtaking_sector_deg, speed)
    categories = {plan.id: plan.category for plan in plans}
    state = VesselState(*start, 0.0, 0.0, 0.0, 0.0, "otter/map")
    route, trajectory, memory = np.empty((0, 3)), None, Memory()
    t, next_plan, reached = 0.0, 0.0, False
    events, planning_ms = [], []
    while t < horizon:
        truth = truth_at(plans, t)
        own = (state.x, state.y, state.psi, math.hypot(state.u, state.v))
        if t >= next_plan - 1e-9:
            next_plan += planning_period
            visible = [i for i, v in truth.items() if math.hypot(v[0] - state.x, v[1] - state.y) <= detection]
            recorder.seen(own, visible, truth)
            targets = tuple(Target(i, *truth[i][:4], truth[i][4], t, "offline", categories[i]) for i in visible)
            request = PlanningRequest(1, goal, state, rolling_grid(state.x, state.y, t), route, cfg, speed,
                                      avoidance=AvoidanceInput(targets, memory))
            begun = time.perf_counter()
            result = plan_navigation(request)
            planning_ms.append((time.perf_counter() - begun) * 1000.0)
            if result.avoidance is not None:
                recorder.encounters(result.avoidance.diagnostics.get("encounters"))
                if "error" in result.avoidance.diagnostics:
                    events.append(dict(t=round(t, 2), error=result.avoidance.diagnostics["error"]))
                before, memory = memory.maneuver, result.avoidance.memory
                maneuver = memory.maneuver
                kept = maneuver is not None and before is not None and maneuver.started == before.started
                recorder.risk(t, result.avoidance.diagnostics.get("risky"), kept)
                if maneuver is not None and not kept:
                    recorder.maneuver(t, own, maneuver.offset_deg, maneuver.speed_factor, maneuver.label(), truth,
                                      visible, result.avoidance.diagnostics.get("risky"),
                                      result.avoidance.diagnostics.get("rule_departure"),
                                      result.avoidance.diagnostics.get("emergency"),
                                      result.avoidance.diagnostics.get("gb"))
            if result.status in (AlgorithmStatus.SUCCESS, AlgorithmStatus.GOAL_REACHED):
                route, trajectory = result.route, restart_trajectory_clock(result.trajectory, t)
                # 与决策节点一样随轨迹附上艇附近的一段航线（机动期间是机动折线），供横向环使用。
                polyline = result.avoidance.polyline if result.avoidance is not None else None
                lateral = route if polyline is None else polyline
                if len(lateral) and not trajectory.empty():
                    trajectory = trajectory.with_route(route_window(
                        lateral, trajectory.points[0, 2:4],
                        ahead=float(trajectory.points[-1, 1]) + cfg[T + "los.switch_dist"],
                        behind=cfg["navigation.footprint_length"]))
            else:
                events.append(dict(t=round(t, 2), status=result.status.value, message=result.message))
                route, trajectory = result.route, None
        if abs(round(t / 0.5) * 0.5 - t) < 1e-6:
            recorder.sample(t, own, truth)
        if trajectory is not None:
            command = controller.compute(state, trajectory, control_period)
            if command.status == AlgorithmStatus.GOAL_REACHED:
                reached = True
                break
            if command.status not in (AlgorithmStatus.SUCCESS, AlgorithmStatus.SETTLING) or not command.is_valid():
                command = ControlCommand()
        else:
            controller.on_control_hold()
            command = ControlCommand()
        state = step_dynamics(state, command, model, control_period)
        t = round(t + control_period, 6)
    metrics = recorder.metrics(reached, start[1])
    metrics.update(events=events[:20], failures=len(events),
                   planning_ms_p50=float(np.percentile(planning_ms, 50)), planning_ms_max=float(np.max(planning_ms)))
    return metrics


# 场景判定（见 colav_metrics.verdict），阈值取当前避碰参数；要求净距按本船航速放大（与决策层一致）。
def verdict(name, metrics, cfg, speed=2.0):
    config = avoidance_config(cfg)
    return shared_verdict(name, metrics, config=config.scaled(speed), safety_distance=config.scaled(speed).safety_distance,
                          hard_distance=config.hard_distance, stand_on_action_time=config.stand_on_action_time,
                          apparent_course=config.apparent_course_deg)


# 随包场景是按本船 2 米/秒设计的。换航速时把目标起点（相对本船起点）、航点和航速同乘 factor，终点距离也乘 factor：
# 会遇的时间与角度不变，只是距离按比例放大。
def scale_plans(plans, goal, factor):
    if factor == 1.0:
        return plans, goal
    scale = lambda x, y: (START[0] + (x - START[0]) * factor, START[1] + (y - START[1]) * factor)  # noqa: E731
    scaled = tuple(replace(p, x=scale(p.x, p.y)[0], y=scale(p.x, p.y)[1], speed=p.speed * factor,
                           waypoints=tuple(scale(*w) for w in p.waypoints)) for p in plans)
    return scaled, (*scale(goal[0], goal[1]), 0.0)


def _job(job):
    kind, name, payload, options = job
    cfg = parameters(robot=options["robot"], controller=options["controller"], overrides=options["overrides"])
    route_goal = (START[0] + options["route_length"], START[1], 0.0)
    if kind == "scenario":
        plans = load_scenario(payload)
        goal = (*scenario_goal(payload, GOAL[:2]), 0.0)
        plans, goal = scale_plans(plans, goal, options["scale"])
    else:
        plans = random_encounter(payload, speed=options["speed"], speed_ratio=options["speed_ratio"],
                                 max_targets=options["max_targets"], privileged=options["privileged"],
                                 route_length=options["route_length"], min_range=options["min_range"],
                                 max_target_speed=options["max_target_speed"])
        goal = route_goal
    begun = time.perf_counter()
    distance = math.hypot(goal[0] - START[0], goal[1] - START[1])
    metrics = run_scenario(plans, cfg=cfg, speed=options["speed"], detection=options["detection"],
                           planning_period=options["planning_period"], goal=goal,
                           horizon=distance / options["speed"] + 300.0)
    passed, reasons = verdict(name, metrics, cfg, options["speed"])
    return dict(name=name, kind=kind, passed=passed, reasons=reasons, wall_s=round(time.perf_counter() - begun, 1),
                metrics=metrics)


# 命令行覆盖值：按 JSON 解析（数、布尔、列表），不是合法 JSON 时当字符串（例如 local_planner=dwa）。
def parse_value(text):
    try:
        return json.loads(text)
    except json.JSONDecodeError:
        return text


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", action="append", default=[], help="scenario name in src/sim_env/config/targets")
    parser.add_argument("--random", type=int, default=0, help="number of random encounters (colav_monte_carlo envelope)")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--robot", default="otter", choices=["otter", "wamv"])
    parser.add_argument("--controller", default=None)
    parser.add_argument("--speed", type=float, default=2.0)
    parser.add_argument("--speed-ratio", type=float, default=1.5)
    parser.add_argument("--max-targets", type=int, default=3)
    parser.add_argument("--privileged", type=float, default=0.15)
    parser.add_argument("--detection", type=float, default=300.0)
    parser.add_argument("--planning-period", type=float, default=0.2)
    parser.add_argument("--route-length", type=float, default=300.0, help="random encounters: route length (m)")
    parser.add_argument("--min-range", type=float, default=100.0, help="random encounters: minimum initial range (m)")
    parser.add_argument("--max-target-speed", type=float, default=math.inf, help="random encounters: speed cap (m/s)")
    parser.add_argument("--scale", default="1", help="scenario scale factor, or 'auto' = speed / 2 m/s")
    parser.add_argument("--jobs", type=int, default=3)
    parser.add_argument("--set", action="append", default=[], help="parameter override key=value (JSON value)")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    options = dict(robot=args.robot, controller=args.controller, speed=args.speed, speed_ratio=args.speed_ratio,
                   max_targets=args.max_targets, privileged=args.privileged, detection=args.detection,
                   planning_period=args.planning_period, route_length=args.route_length, min_range=args.min_range,
                   max_target_speed=args.max_target_speed,
                   scale=args.speed / 2.0 if args.scale == "auto" else float(args.scale),
                   overrides={key: parse_value(value) for key, value in (item.split("=", 1) for item in args.set)})
    names = args.scenario or ([] if args.random else sorted(p.stem for p in SCENARIOS.glob("*.yaml")))
    jobs = [("scenario", name, str(SCENARIOS / f"{name}.yaml"), options) for name in names]
    jobs += [("random", f"random_{args.seed + i}", args.seed + i, options) for i in range(args.random)]
    args.output.mkdir(parents=True, exist_ok=False)
    with Pool(max(1, args.jobs)) as pool:
        results = pool.map(_job, jobs, chunksize=1)
    summary = []
    for item in results:
        (args.output / f"{item['name']}.json").write_text(json.dumps(item, indent=1), encoding="utf-8")
        metrics = item["metrics"]
        clearance = min((v["min_clearance"] for v in metrics["targets"].values()), default=None)
        situations = sorted({str(v["situation"]) for v in metrics["targets"].values()})
        labels = [m["label"] for m in metrics["maneuver_list"]]
        summary.append(dict(name=item["name"], passed=item["passed"], reasons=item["reasons"],
                            reached=metrics["reached"], elapsed=metrics["elapsed"], min_clearance=clearance,
                            situations=situations, maneuvers=labels, failures=metrics["failures"],
                            planning_ms_p50=round(metrics["planning_ms_p50"], 1),
                            planning_ms_max=round(metrics["planning_ms_max"], 1), wall_s=item["wall_s"]))
        print(f"{'PASS' if item['passed'] else 'FAIL'} {item['name']:20s} {','.join(situations):40s} "
              f"reached={metrics['reached']} t={metrics['elapsed']} clearance={clearance} "
              f"maneuvers={labels[:3]} {'; '.join(item['reasons'])}", flush=True)
    (args.output / "summary.json").write_text(json.dumps(summary, indent=1), encoding="utf-8")
    print(f"{sum(item['passed'] for item in summary)}/{len(summary)} passed")


if __name__ == "__main__":
    main()
