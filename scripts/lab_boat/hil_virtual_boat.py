#!/usr/bin/env python3
"""闭环仿真：虚拟船（实船动力学参数）→ 合成 RMC/TRA（指定频率）→ 伪串口 → gnss_fake 节点 → 现有决策/航控 → 推力命令回到虚拟船。

在运行中的 usv-navigation 容器里执行（电调保持 dry_run）。用法：hil_virtual_boat.py GNSS_HZ CSV_PATH
依次下发三个目标：正北直行 40 m、右转 90° 东行 30 m、掉头回起点；按段统计横向偏差、艏向摆动、用时。
"""
import csv
import json
import math
import os
import random
import sys
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Float32, String

from common.dynamics import step_dynamics
from common.geodesy import GeoReference
from common.models import ControlCommand, USVModel, VesselState
from usv_gnss.node import GnssOdometryNode
from usv_navigation.configuration import load_project_parameters, resolve_parameters, section

GNSS_HZ = float(sys.argv[1]) if len(sys.argv) > 1 else 1.0
OUT = sys.argv[2] if len(sys.argv) > 2 else "/tmp/hil.csv"
GOALS = [(0.0, 40.0), (30.0, 40.0), (0.0, 0.0)]
LEG_TIMEOUT, WARMUP, PHYSICS_DT = 120.0, 10.0, 0.02
ORIGIN = GeoReference(30.5453, 114.392931)
KNOT = 1852.0 / 3600.0
rng = random.Random(1)

config = os.path.join(get_package_share_directory("usv_navigation"), "config")
values = resolve_parameters(load_project_parameters(
    os.path.join(config, "robots/otter/dynamics_otter_real.yaml"),
    os.path.join(config, "robots/otter/controller_params_otter_real.yaml"),
    os.path.join(config, "trajectory_planner/trajectory_planner_params.yaml"),
    os.path.join(config, "path_planner/common_planner_params.yaml")))
model = USVModel.from_mapping(section(values, "dynamics."))


def nmea(body):
    checksum = 0
    for character in body:
        checksum ^= ord(character)
    return f"${body}*{checksum:02X}\r\n".encode()


def ddmm(value, digits):
    degrees = int(abs(value))
    return f"{degrees:0{digits}d}{(abs(value) - degrees) * 60.0:08.5f}"


# 订阅航控左右推力命令（0.5 s 无命令视为 0），发布目标，接收导航状态。
class Boat(Node):
    def __init__(self):
        super().__init__("virtual_boat", namespace="otter")
        self.command = {"left": (0.0, -1e9), "right": (0.0, -1e9)}
        for side in ("left", "right"):
            self.create_subscription(Float32, f"thrusters/{side}_thrust_cmd",
                                     lambda message, side=side: self._command(side, message), 10)
        self.goal_pub = self.create_publisher(PoseStamped, "goal", 1)
        self.status = {}
        self.create_subscription(String, "navigation_status", self._status, 10)

    def _command(self, side, message):
        self.command[side] = (float(message.data), time.monotonic())

    def _status(self, message):
        try:
            self.status = json.loads(message.data)
        except ValueError:
            pass

    def thrust(self, now):
        return [max(-1.0, min(1.0, value)) if now - at < 0.5 else 0.0
                for value, at in (self.command["left"], self.command["right"])]

    def send_goal(self, x, y):
        message = PoseStamped()
        message.header.frame_id = "otter/map"
        message.header.stamp = self.get_clock().now().to_msg()
        message.pose.position.x, message.pose.position.y = x, y
        message.pose.orientation.w = 1.0
        self.goal_pub.publish(message)


def main():
    master, slave = os.openpty()
    rclpy.init()
    gnss = GnssOdometryNode(namespace="otter", cli_args=["--ros-args", "-r", "__node:=gnss_fake"],
                            parameter_overrides=[Parameter("port", value=os.ttyname(slave)),
                                                 Parameter("origin_latitude", value=ORIGIN.latitude),
                                                 Parameter("origin_longitude", value=ORIGIN.longitude)])
    boat = Boat()
    executor = SingleThreadedExecutor()
    executor.add_node(gnss)
    executor.add_node(boat)
    state = VesselState(0.0, 0.0, math.pi / 2, 0.0, 0.0, 0.0, 0.0)
    start = last_physics = next_fix = next_log = time.monotonic()
    rows, legs, leg, leg_start, seen_active, origin_xy = [], [], -1, 0.0, False, (0.0, 0.0)
    thrust = [0.0, 0.0]
    print(f"virtual boat: mass {model.mass} kg, max_force {model.max_force} N, cruising {model.cruising_speed} m/s, "
          f"GNSS {GNSS_HZ:g} Hz", flush=True)
    try:
        while True:
            now = time.monotonic()
            while last_physics + PHYSICS_DT <= now:
                thrust = boat.thrust(last_physics)
                state = step_dynamics(state, ControlCommand(*thrust), model, PHYSICS_DT)
                last_physics += PHYSICS_DT
            if now >= next_fix:
                c, s = math.cos(state.psi), math.sin(state.psi)
                east, north = c * state.u - s * state.v, s * state.u + c * state.v
                lat, lon, _ = ORIGIN.to_geographic(float(state.x) + rng.gauss(0, 0.02),
                                                   float(state.y) + rng.gauss(0, 0.02))
                speed = max(0.0, math.hypot(east, north) + rng.gauss(0, 0.02))
                course = math.degrees(math.atan2(east, north)) % 360.0
                heading = (90.0 - math.degrees(state.psi) + rng.gauss(0, 0.15)) % 360.0
                utc = time.strftime("%H%M%S.00", time.gmtime())
                os.write(master, nmea(f"GNRMC,{utc},A,{ddmm(lat, 2)},N,{ddmm(lon, 3)},E,{speed / KNOT:.3f},"
                                      f"{course:.2f},181126,,,R,V"))
                os.write(master, nmea(f"GPTRA,{utc},{heading:.2f},0.00,0.00,4,20,1.00,0000"))
                next_fix += 1.0 / GNSS_HZ
            executor.spin_once(timeout_sec=0.002)
            phase = boat.status.get("state", "")
            if now >= next_log:
                rows.append([round(now - start, 2), leg, phase, round(state.x, 3), round(state.y, 3),
                             round((90.0 - math.degrees(state.psi)) % 360.0, 2), round(state.u, 3),
                             round(state.v, 3), round(state.r, 4), round(thrust[0], 3), round(thrust[1], 3)])
                next_log += 0.1
            if leg == -1:
                if now - start > WARMUP and boat.goal_pub.get_subscription_count() > 0:
                    leg, leg_start, seen_active, origin_xy = 0, now, False, (state.x, state.y)
                    boat.send_goal(*GOALS[0])
                continue
            seen_active = seen_active or phase not in ("GOAL_REACHED", "IDLE", "")
            elapsed = now - leg_start
            if (seen_active and phase in ("GOAL_REACHED", "NO_PATH", "FAILED", "IDLE") and elapsed > 2.0) \
                    or elapsed > LEG_TIMEOUT:
                legs.append(summarize(rows, leg, origin_xy, GOALS[leg], elapsed, phase if elapsed <= LEG_TIMEOUT else "TIMEOUT",
                                      boat.status.get("reason", "")))
                print(json.dumps(legs[-1], ensure_ascii=False), flush=True)
                leg += 1
                if leg >= len(GOALS):
                    break
                leg_start, seen_active, origin_xy = now, False, (state.x, state.y)
                boat.send_goal(*GOALS[leg])
    finally:
        with open(OUT, "w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(["t", "leg", "status", "x", "y", "heading_deg", "u", "v", "r", "left", "right"])
            writer.writerows(rows)
        os.close(master)
        executor.shutdown()
        boat.destroy_node()
        gnss.destroy_node()
        rclpy.shutdown()


# 按段统计：相对“发目标时船位 → 目标”直线的最大横向偏差、终点距离、最大角速度、角速度换向次数、平均航速、最大推力。
def summarize(rows, leg, start, goal, elapsed, outcome, reason):
    samples = [row for row in rows if row[1] == leg]
    dx, dy = goal[0] - start[0], goal[1] - start[1]
    length = math.hypot(dx, dy) or 1.0
    cross = [abs((row[3] - start[0]) * dy - (row[4] - start[1]) * dx) / length for row in samples]
    rates = [row[8] for row in samples]
    flips = sum(1 for a, b in zip(rates, rates[1:]) if a * b < 0 and max(abs(a), abs(b)) > 0.05)
    last = samples[-1] if samples else None
    return {
        "leg": leg, "goal": goal, "outcome": outcome, "reason": reason, "time_s": round(elapsed, 1),
        "max_cross_track_m": round(max(cross, default=0.0), 2),
        "final_distance_m": round(math.hypot(last[3] - goal[0], last[4] - goal[1]), 2) if last else None,
        "max_yaw_rate_dps": round(math.degrees(max((abs(r) for r in rates), default=0.0)), 1),
        "yaw_rate_flips": flips,
        "mean_speed_mps": round(sum(row[6] for row in samples) / len(samples), 2) if samples else None,
        "max_thrust": round(max((max(abs(row[9]), abs(row[10])) for row in samples), default=0.0), 2),
    }


if __name__ == "__main__":
    main()
