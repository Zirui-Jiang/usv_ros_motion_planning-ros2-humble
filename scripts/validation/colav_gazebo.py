#!/usr/bin/env python3
# Gazebo 避碰验收：每个场景单独起一套无界面仿真（隔离 ROS 域、独立 Gazebo 端口）和仿真目标船，下发导航目标，
# 记录本船真值航迹、目标真值和决策状态，按会遇局面判定；只结束本脚本自己启动的进程组，并删掉自己端口的 Gazebo 日志。
"""Gazebo acceptance of dynamic collision avoidance.

Run in WSL after building the workspace and sourcing ROS 2 Humble; the
workspace's ``install/setup.bash`` is sourced for the launched processes.
Each scenario: start ``main.launch.py`` (ocean world, the selected vessel at
(23, -10), headless) and ``target_vessels.launch.py`` (targets wait for a
trigger), call ``navigation/navigate_to`` to the scenario goal and then
``targets/start``. Scenarios are written for 2 m/s; with ``--scale`` the
target positions, waypoints, speeds and the goal distance are multiplied by
the factor (encounter timing and angles unchanged). The target truth is
reconstructed from the (scaled) scenario and the start time returned by the
trigger, exactly as the target node moves the models.
"""
import argparse
import json
import math
import os
from pathlib import Path
import shutil
import signal
import socket
import subprocess
import sys
import time
import uuid

import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(ROOT / "src/core/decision_module/collision_avoidance"))
from colav_metrics import Recorder, verdict  # noqa: E402

START = (23.0, -10.0, 0.0)
GOAL = (323.0, -10.0)
# 船体外接圆半径（米）：船模 YAML 的 navigation.footprint_*（Otter 用默认 2.2 × 1.2 米）。
HULLS = {"otter": (2.2, 1.2), "wamv": (5.7, 2.5)}


# 按比例缩放场景文件：目标起点（相对本船起点）、航点、航速与终点距离同乘 factor，写到 path。
def write_scaled_scenario(source, path, factor):
    document = yaml.safe_load(Path(source).read_text(encoding="utf-8"))
    scale = lambda x, y: [START[0] + (x - START[0]) * factor, START[1] + (y - START[1]) * factor]  # noqa: E731
    for target in document.get("targets", []):
        target["x"], target["y"] = scale(float(target["x"]), float(target["y"]))
        target["speed"] = float(target.get("speed", 0.0)) * factor
        if target.get("waypoints"):
            target["waypoints"] = [scale(float(p[0]), float(p[1])) for p in target["waypoints"]]
    if document.get("goal"):
        document["goal"] = scale(float(document["goal"][0]), float(document["goal"][1]))
    path.write_text(yaml.safe_dump(document, allow_unicode=True), encoding="utf-8")
    return path


def free_port():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


# 本脚本启动的一个进程组：先 source 工作区安装区再 exec；结束时先发 SIGINT 给 launch 主进程，再对整组 TERM/KILL。
class Owned:
    def __init__(self, workspace, command, logfile, environment):
        setup = workspace / "install" / "setup.bash"
        if not setup.is_file():
            raise RuntimeError(f"workspace is not built: {setup}")
        self.log = logfile.open("w", encoding="utf-8")
        self.process = subprocess.Popen(["bash", "-c", 'source "$1"; shift; exec "$@"', "colav", str(setup), *command],
                                        cwd=workspace, env=environment, start_new_session=True,
                                        stdout=self.log, stderr=subprocess.STDOUT)

    def alive(self):
        return self.process.poll() is None

    def close(self):
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
            try:
                self.process.wait(timeout=20)
            except subprocess.TimeoutExpired:
                pass
        for sig, timeout in ((signal.SIGTERM, 5), (signal.SIGKILL, 3)):
            try:
                os.killpg(self.process.pid, sig)
            except ProcessLookupError:
                break
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                try:
                    os.killpg(self.process.pid, 0)
                except ProcessLookupError:
                    break
                time.sleep(0.1)
        self.log.close()


# 观测节点：本船里程计、导航状态、目标话题；导航与目标触发两个服务客户端。
def make_probe(namespace):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from usv_navigation_interfaces.msg import TrackedTargetArray
    from usv_navigation_interfaces.srv import NavigateTo

    class Probe(Node):
        def __init__(self):
            super().__init__("colav_probe_" + uuid.uuid4().hex[:8])
            self.odom = self.status = None
            self.target_messages = 0
            self.visible = set()
            self.create_subscription(Odometry, f"/{namespace}/odom", self._odom,
                                     QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
            self.create_subscription(String, f"/{namespace}/navigation_status", self._status, 10)
            self.create_subscription(TrackedTargetArray, f"/{namespace}/perception/targets", self._targets,
                                     QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
            self.navigate = self.create_client(NavigateTo, f"/{namespace}/navigation/navigate_to")
            self.start = self.create_client(Trigger, f"/{namespace}/targets/start")
            self.types = dict(NavigateTo=NavigateTo, Trigger=Trigger)

        def _odom(self, message):
            stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
            q = message.pose.pose.orientation
            psi = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            twist = message.twist.twist.linear
            self.odom = (stamp, message.pose.pose.position.x, message.pose.pose.position.y, psi,
                         math.hypot(twist.x, twist.y))

        def _status(self, message):
            try:
                self.status = json.loads(message.data)
            except ValueError:
                pass

        def _targets(self, message):
            self.target_messages += 1
            self.visible = {item.id for item in message.targets}

    return rclpy, Probe()


def spin_until(rclpy, probe, condition, timeout, processes=()):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(probe, timeout_sec=0.05)
        if condition():
            return True
        if any(not p.alive() for p in processes):
            return False
    return False


def call(rclpy, probe, client, request, timeout=10.0):
    if not client.wait_for_service(timeout_sec=timeout):
        raise RuntimeError(f"service {client.srv_name} unavailable")
    future = client.call_async(request)
    if not spin_until(rclpy, probe, future.done, timeout):
        raise RuntimeError(f"service {client.srv_name} timed out")
    return future.result()


# 跑一个场景，返回结果字典（含逐 0.1 秒记录）。
def run_trial(args, rclpy, probe, name, scenario_path, directory):
    from geometry_msgs.msg import PoseStamped
    sys.path.insert(0, str(args.workspace / "src/sim_env"))
    from sim_env.target_scenario import load_scenario, scenario_goal
    if args.scale_factor != 1.0:
        scenario_path = write_scaled_scenario(scenario_path, directory / "scenario.yaml", args.scale_factor)
    plans = load_scenario(scenario_path)
    default_goal = (START[0] + (GOAL[0] - START[0]) * args.scale_factor, GOAL[1])
    own_goal = scenario_goal(scenario_path, default_goal)
    sim_timeout = max(args.sim_timeout, math.hypot(own_goal[0] - START[0], own_goal[1] - START[1]) / args.speed + 200.0)
    port = free_port()
    environment = dict(os.environ, ROS_DOMAIN_ID=str(args.domain_id), ROS_LOCALHOST_ONLY="1",
                       GAZEBO_MASTER_URI=f"http://127.0.0.1:{port}", ROS_LOG_DIR=str(directory / "ros_log"))
    processes = []
    result = dict(name=name, scenario=str(scenario_path), gazebo_port=port, passed=False, reasons=[])
    try:
        processes.append(Owned(args.workspace, [
            "ros2", "launch", "sim_env", "main.launch.py", "world:=ocean", "headless:=true", f"robot_type:={args.robot}",
            f"robot_namespace:={args.robot}", f"robot_x:={START[0]}", f"robot_y:={START[1]}", f"robot_yaw:={START[2]}",
            f"controller_name:={args.controller}"], directory / "launch.log", environment))
        ready = lambda: (probe.odom is not None and probe.status is not None
                         and all(probe.status.get("modules", {}).get(k) for k in ("control", "perception"))
                         and probe.navigate.service_is_ready())
        if not spin_until(rclpy, probe, ready, args.startup_timeout, processes):
            raise RuntimeError("simulation did not become ready (see launch.log)")
        processes.append(Owned(args.workspace, [
            "ros2", "launch", "sim_env", "target_vessels.launch.py", f"scenario:={scenario_path}",
            f"robot_namespace:={args.robot}", "autostart_speed:=-1.0", f"detection_range:={args.detection_range}"],
            directory / "targets.log", environment))
        if not spin_until(rclpy, probe, probe.start.service_is_ready, args.startup_timeout, processes):
            raise RuntimeError("target vessel node did not start (see targets.log)")
        spin_until(rclpy, probe, lambda: False, 6.0)  # 等模型生成、代价地图刷新
        request = probe.types["NavigateTo"].Request()
        request.request_id = "colav-" + uuid.uuid4().hex[:8]
        goal = PoseStamped()
        goal.header.frame_id = f"{args.robot}/map"
        goal.pose.position.x, goal.pose.position.y = own_goal
        goal.pose.orientation.w = 1.0
        request.goal, request.desired_speed_mps = goal, args.speed
        response = call(rclpy, probe, probe.navigate, request)
        if not response.accepted:
            raise RuntimeError("navigation rejected: " + response.reason)
        started = call(rclpy, probe, probe.start, probe.types["Trigger"].Request())
        start_time = float(started.message.split()[-1])
        recorder = Recorder(0.5 * math.hypot(*HULLS[args.robot]), intended_speed=args.speed)
        rows, states, previous = [], {}, None
        wall_deadline = time.monotonic() + max(args.wall_timeout, 3.0 * sim_timeout)
        next_sample = 0.0
        reached = False
        while time.monotonic() < wall_deadline:
            rclpy.spin_once(probe, timeout_sec=0.02)
            if any(not p.alive() for p in processes):
                raise RuntimeError("an owned process exited during the trial")
            if probe.odom is None or probe.status is None:
                continue
            t, x, y, psi, speed = probe.odom
            elapsed = t - start_time
            own = (x, y, psi, speed)
            truth = {plan.id: (*plan.state(max(0.0, elapsed))[:2], *plan.state(max(0.0, elapsed))[3:5], plan.radius)
                     for plan in plans}
            recorder.seen(own, probe.visible, truth)
            avoidance = probe.status.get("avoidance") or {}
            recorder.encounters(avoidance.get("encounters"), start_time)
            states[probe.status.get("state")] = states.get(probe.status.get("state"), 0) + 1
            detail = avoidance.get("maneuver_detail")
            started_at = None if detail is None else detail["started"]
            recorder.risk(elapsed, avoidance.get("risky"), started_at is not None and started_at == previous)
            if started_at is not None and started_at != previous:
                recorder.maneuver(elapsed, own, detail["offset_deg"], detail["speed_factor"], avoidance.get("maneuver"),
                                  truth, probe.visible, avoidance.get("risky"), avoidance.get("rule_departure"),
                                  avoidance.get("emergency"), avoidance.get("gb"))
            previous = started_at
            if t >= next_sample:
                next_sample = t + 0.1
                recorder.sample(round(elapsed, 3), own, truth)
                rows.append(dict(t=round(elapsed, 3), x=x, y=y, psi=psi, u=speed, state=probe.status.get("state"),
                                 maneuver=avoidance.get("maneuver"), decision=avoidance.get("decision"),
                                 trajectory_clearance=avoidance.get("trajectory_clearance"),
                                 error=avoidance.get("error")))
            if probe.status.get("state") == "GOAL_REACHED":
                reached = True
                break
            if elapsed > sim_timeout:
                break
        metrics = recorder.metrics(reached, START[1])
        clearances = [r["trajectory_clearance"] for r in rows if r["trajectory_clearance"] is not None]
        metrics.update(states=states, avoidance_errors=sum(1 for r in rows if r["error"]),
                       min_predicted_trajectory_clearance=min(clearances) if clearances else None,
                       final_metrics=(probe.status or {}).get("metrics", {}),
                       final_counters=(probe.status or {}).get("counters", {}))
        result.update(rows=rows, final_status=probe.status, start_time=start_time, metrics=metrics)
        passed, reasons = verdict(name, metrics, safety_distance=args.safety_distance, hard_distance=args.hard_distance,
                                  stand_on_action_time=args.stand_on_action_time,
                                  config=AvoidanceConfig.from_mapping({}).scaled(args.speed))
        if metrics["avoidance_errors"]:
            passed, reasons = False, reasons + [f"{metrics['avoidance_errors']} samples with avoidance errors"]
        result.update(passed=passed, reasons=reasons)
    except RuntimeError as error:
        result["reasons"] = [f"blocked: {error}"]
    finally:
        for process in reversed(processes):
            process.close()
        probe.odom = probe.status = None
        shutil.rmtree(Path.home() / ".gazebo" / f"server-{port}", ignore_errors=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workspace", type=Path, default=ROOT)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--scenario", action="append", default=[])
    parser.add_argument("--controller", default="adrc")
    parser.add_argument("--robot", default="otter", choices=sorted(HULLS))
    parser.add_argument("--speed", type=float, default=2.0)
    parser.add_argument("--scale", default="1", help="scenario scale factor, or 'auto' = speed / 2 m/s")
    parser.add_argument("--domain-id", type=int, default=63)
    parser.add_argument("--detection-range", type=float, default=300.0)
    parser.add_argument("--safety-distance", type=float, default=None,
                        help="required clearance; default: the avoidance configuration scaled to --speed")
    parser.add_argument("--hard-distance", type=float, default=5.0)
    parser.add_argument("--stand-on-action-time", type=float, default=30.0)
    parser.add_argument("--startup-timeout", type=float, default=180.0)
    parser.add_argument("--sim-timeout", type=float, default=400.0)
    parser.add_argument("--wall-timeout", type=float, default=1500.0)
    args = parser.parse_args()
    args.workspace = args.workspace.resolve()
    args.scale_factor = args.speed / 2.0 if args.scale == "auto" else float(args.scale)
    if args.safety_distance is None:
        from collision_avoidance.config import AvoidanceConfig
        args.safety_distance = AvoidanceConfig.from_mapping({}).scaled(args.speed).safety_distance
    args.sim_timeout = max(args.sim_timeout, 300.0 * args.scale_factor / args.speed + 250.0)
    args.output.mkdir(parents=True, exist_ok=False)
    os.environ.update(ROS_DOMAIN_ID=str(args.domain_id), ROS_LOCALHOST_ONLY="1")
    rclpy, probe = None, None
    import rclpy as ros
    ros.init()
    rclpy, probe = make_probe(args.robot)
    names = args.scenario or sorted(p.stem for p in (args.workspace / "src/sim_env/config/targets").glob("*.yaml"))
    summary = []
    try:
        spin_until(rclpy, probe, lambda: False, 2.0)
        if probe.odom is not None:
            raise SystemExit(f"/{args.robot}/odom already published in ROS domain {args.domain_id}; refusing to run")
        for name in names:
            scenario = args.workspace / "src/sim_env/config/targets" / f"{name}.yaml"
            directory = args.output / name
            directory.mkdir()
            begun = time.monotonic()
            result = run_trial(args, rclpy, probe, name, scenario, directory)
            result["wall_s"] = round(time.monotonic() - begun, 1)
            (directory / "result.json").write_text(json.dumps(result, indent=1), encoding="utf-8")
            metrics = result.get("metrics", {})
            clearance = min((v["min_clearance"] for v in metrics.get("targets", {}).values()), default=None)
            summary.append(dict(name=name, passed=result["passed"], reasons=result["reasons"],
                                reached=metrics.get("reached"), elapsed=metrics.get("elapsed"),
                                min_clearance=clearance, maneuvers=[m["label"] for m in metrics.get("maneuver_list", [])],
                                wall_s=result["wall_s"]))
            print(f"{'PASS' if result['passed'] else 'FAIL'} {name:22s} reached={metrics.get('reached')} "
                  f"t={metrics.get('elapsed')} clearance={clearance} maneuvers={summary[-1]['maneuvers']} "
                  f"{'; '.join(result['reasons'])}", flush=True)
    finally:
        (args.output / "summary.json").write_text(json.dumps(summary, indent=1), encoding="utf-8")
        probe.destroy_node()
        ros.shutdown()
    print(f"{sum(s['passed'] for s in summary)}/{len(summary)} passed")


if __name__ == "__main__":
    main()
