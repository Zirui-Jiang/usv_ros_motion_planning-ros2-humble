#!/usr/bin/env python3
# 实船脉宽—航速标定：两桨给同一脉宽、分档往返直航，测每档的稳态对地航速，用来重定电调死区和命令→脉宽换算；
# 顺带测每档的中位滑行（阻力、停船距离）、掉头转艏率和一段 Z 字操纵（艏向环调参），测完沿原直线开回下水点（岸边起跑时先直行 --offshore 米离岸）。
"""PWM-to-speed calibration for the lab boat. Run inside the navigation container.

Both ESCs get the same pulse width L per level. All legs run on one test line
through the start point: out on heading H until ``--track`` metres along it,
back on H + 180 deg until the start point, so wind and current cancel in the
mean and leeway does not accumulate (line-of-sight back onto the line). Levels
that do not move the boat skip the return leg. Turns use one propeller at
``--turn-us`` and the other at neutral (no reversing).

Extra measurements on the way: after each out leg both ESCs go to neutral and
the boat glides (``--glide`` s at most) -- the speed decay gives drag and
stopping distance; every turn logs its yaw rate; after the levels one zigzag
run (``--zigzag-us`` +/- ``--zigzag-diff``, rudder reversed at
+/- ``--zigzag-deg``) gives the yaw response for heading-loop tuning. A normal
finish drives back towards the launch point.

Launching from a shore with obstacles: ``--offshore D`` first runs straight
out D metres on the test heading; the test line starts there, so nothing
manoeuvres behind the launch point, and the final return comes back along the
same cleared line, stopping ``--home-margin`` metres short of the launch point.

Steering is a symmetric PI differential (left = L + d, right = L - d), so the
mean pulse stays L; its integral trims out the two propellers' inherent
mismatch, which the summary reports as "left minus right". Steering is off
below 0.2 m/s, and the boat is let stop after an alignment turn, so a level
below the start-up threshold is not lifted over it by steering.

The thruster node must be in dry_run (``~/usv-deployment/tools/thrust off``):
this script drives the PCA9685 itself and refuses to start otherwise. Every
exit path -- Ctrl+C, SIGTERM, SIGHUP from a dropped SSH session, GNSS loss,
geofence, exceptions -- writes neutral to both channels and leaves it there.

Headings are compass degrees (north 0, clockwise); odom yaw is ENU. Speeds are
over ground from the GNSS odometry (RMC speed, 1 Hz, extrapolated to 10 Hz).
At 50 Hz one PCA9685 tick is about 4.88 us, so nearby levels may share a tick;
the plan prints the pulse the chip will actually emit.

``--simulate`` runs the whole sequence against a crude built-in boat model
(no ROS, no I2C) to check the procedure before going on the water.
"""
import argparse
import csv
import json
import math
import os
import re
import signal
import sys
import time
from collections import namedtuple
from datetime import datetime, timedelta, timezone

LEVELS = (1670, 1675, 1680, 1685, 1690, 1700, 1720, 1750, 1775, 1800)
DEPLOY_YAML = "/deployment/thruster_pwm.yaml"
# 部署 YAML 读不到时的默认值，与 12-01 之后的实船配置一致（左桨通道 0、右桨通道 2、中位 1610、上限 1800）。
ESC_DEFAULTS = {"i2c_bus": 7, "i2c_address": 0x41, "pwm_frequency": 50.0, "oscillator_hz": 25e6,
                "left_channel": 0, "right_channel": 2, "neutral_us": 1610.0, "forward_max_us": 1800.0}
RATE = 20.0              # Hz, same as the thruster node's output rate
MAX_STEP_US = 50.0       # per tick, same ramp as the thruster node / 9.py; neutral is reached in one tick
ARM_TIME = 3.0           # s of neutral before the first level, as the thruster node does
ODOM_STALE = 2.0         # s without odometry aborts the run
HOLD_MIN_SPEED = 0.2     # m/s; below this the heading hold adds no differential
TURN_DONE_DEG = 25.0     # a turn hands over to the heading hold inside this error
SPIN_ABORT_DEG = 90.0    # heading error that, held for SPIN_ABORT_TIME while moving, aborts the run
SPIN_ABORT_TIME = 8.0
LOOKAHEAD = 8.0          # m, line-of-sight distance for holding the test line
TRACK_STEER_MAX = 25.0   # deg, largest heading offset used to rejoin the test line
SHORT_SAMPLE = 4.0       # s; a leg sampled for less than this is flagged in the summary
ALIGN_SETTLE = 15.0      # s; longest neutral wait after an alignment turn for the boat to stop
RETURN_SLACK = 3.0       # m; a return leg ending farther than this from the start is followed by a transit
GLIDE_END_SPEED = 0.15   # m/s; a glide ends below this
OFFSHORE_SETTLE = 30.0   # s; longest neutral wait after the run out, so the first (dead) level starts from rest
HOME_SETTLE = 20.0       # s; longest neutral wait for the boat to stop at the end
ZIG_RUNUP = 5.0          # m along the test line to pick up speed before the zigzag
ZIG_STALL = 20.0         # s without a rudder reversal ends the zigzag
ZIG_GIVE_UP_DEG = 45.0   # heading error that ends the zigzag
CST = timezone(timedelta(hours=8))

Pose = namedtuple("Pose", "received x y heading u v sog r_cw")


class Abort(Exception):
    """Stop the sequence, go to neutral and print what was measured."""


# ENU 偏航角（弧度）→ 罗经航向（度，北 0、顺时针）。
def compass(yaw):
    return (90.0 - math.degrees(yaw)) % 360.0


# 角度差折到 [-180, 180)；正为目标在右舷。
def wrap(angle):
    return (angle + 180.0) % 360.0 - 180.0


# 北京时间字符串（容器里默认 UTC）。
def beijing(fmt="%H:%M:%S", stamp=None):
    return datetime.fromtimestamp(time.time() if stamp is None else stamp, CST).strftime(fmt)


# 从部署层 thruster_pwm.yaml 读通道、中位、上限等（与电调节点读的是同一份）；读不到用默认值。
def load_esc_config(path):
    config = dict(ESC_DEFAULTS)
    try:
        with open(path, encoding="utf-8") as handle:
            text = handle.read()
    except OSError:
        return config, False
    for key, default in ESC_DEFAULTS.items():
        match = re.search(rf"^\s*{key}:\s*([-+0-9.eE]+)\s*(#.*)?$", text, re.M)
        if match:
            value = float(match.group(1))
            config[key] = int(value) if isinstance(default, int) else value
    return config, True


# PCA9685 实际能发出的脉宽（按预分频和 4096 计数取整），与驱动 pca9685.py 的算法相同。
def emitted_us(pulse_us, esc):
    prescale = max(3, min(255, int(round(esc["oscillator_hz"] / (4096 * esc["pwm_frequency"]))) - 1))
    period = 1e6 * 4096 * (prescale + 1) / esc["oscillator_hz"]
    return round(pulse_us / period * 4096) * period / 4096


# 在导航容器里：订阅 GNSS 里程计与电调节点状态，直接写 PCA9685（--no-i2c 时只打印不写）。
class RosIo:
    """ROS side: odometry in, PCA9685 out. The thruster node must be in dry_run."""

    def __init__(self, namespace, esc, no_i2c):
        import rclpy
        from nav_msgs.msg import Odometry
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from std_msgs.msg import String
        try:
            from rclpy.signals import SignalHandlerOptions
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        except ImportError:
            rclpy.init()
        self.rclpy, self.esc, self.no_i2c = rclpy, esc, no_i2c
        self.node = Node("pwm_speed_cal", namespace=namespace)
        self.pose_now, self.status, self.status_at, self.driver = None, None, None, None
        self.node.create_subscription(Odometry, "odom", self._on_odom, qos_profile_sensor_data)
        self.node.create_subscription(String, "thrusters/pwm_status", self._on_status, 10)

    # 里程计 → Pose：位置（米）、罗经艏向、船体系对地速度、转艏率（度/秒，右转为正）。
    def _on_odom(self, message):
        q = message.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        u, v = message.twist.twist.linear.x, message.twist.twist.linear.y
        self.pose_now = Pose(time.monotonic(), message.pose.pose.position.x, message.pose.pose.position.y,
                             compass(yaw), u, v, math.hypot(u, v), -math.degrees(message.twist.twist.angular.z))

    # 记下电调节点发布的状态 JSON（含 dry_run）。
    def _on_status(self, message):
        try:
            self.status, self.status_at = json.loads(message.data), time.monotonic()
        except ValueError:
            pass

    def now(self):
        return time.monotonic()

    # 处理回调直到 deadline（单调时钟）。
    def wait_until(self, deadline):
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return
            self.rclpy.spin_once(self.node, timeout_sec=min(remaining, 0.05))

    def pose(self):
        return self.pose_now

    # 电调节点在真实输出时两边会同时写芯片：开跑前和运行中都检查；--no-i2c 时不检查。
    def check_conflict(self):
        if self.no_i2c or self.status is None:
            return
        if self.status.get("dry_run") is False:
            raise Abort("电调节点在真实输出（dry_run: false），和本脚本同时写电调。先 ~/usv-deployment/tools/thrust off")

    # 开跑前确认电调节点处于 dry_run；5 秒内没收到它的状态就拒绝。
    def preflight(self):
        if self.no_i2c:
            return "（--no-i2c：只打印脉宽，不写电调）"
        deadline = time.monotonic() + 5.0
        while self.status is None and time.monotonic() < deadline:
            self.wait_until(time.monotonic() + 0.1)
        if self.status is None:
            raise Abort("5 秒内没收到 /otter/thrusters/pwm_status：电调节点没在运行，无法确认它不写电调")
        self.check_conflict()
        return "电调节点 dry_run: true（只计算不输出），由本脚本直接驱动 PCA9685"

    # 打开 PCA9685（按部署 YAML 的总线、地址、频率初始化）。
    def open_driver(self):
        if self.no_i2c:
            return
        from usv_thruster_pwm.pca9685 import PCA9685, LinuxI2CDevice
        self.driver = PCA9685(LinuxI2CDevice(self.esc["i2c_bus"], self.esc["i2c_address"]),
                              self.esc["pwm_frequency"], self.esc["oscillator_hz"])

    # 两路一起写；--no-i2c 时不写。
    def write(self, left, right):
        if self.driver is not None:
            self.driver.set_pulse_us(self.esc["left_channel"], left)
            self.driver.set_pulse_us(self.esc["right_channel"], right)

    def driver_open(self):
        return self.driver is not None or self.no_i2c

    def close(self):
        if self.driver is not None:
            self.driver.close()
        self.node.destroy_node()
        self.rclpy.try_shutdown()


# 离线演练用的简化双桨船：桨在 1677 us 以下不出力，1680 约 4.5 N，右桨比左桨强 8%；带风力矩和水流。只检查流程，数值不代表实船。
class SimIo:
    """Crude twin-propeller surge/yaw model (60 kg boat) for dry runs of the sequence."""

    MASS, IZ, ARM = 63.0, 34.9, 0.395

    def __init__(self, wind_moment=-0.25, current=(0.05, 0.03), heading=30.0, right_gain=1.08):
        self.t, self.x, self.y = 0.0, 0.0, 0.0
        self.psi, self.u, self.r = math.radians(90.0 - heading), 0.0, 0.0
        self.wind, self.current, self.right_gain = wind_moment, current, right_gain
        self.left = self.right = 1610.0

    @staticmethod
    def thrust(us):
        return 0.0 if us < 1677.0 else 4.5 + 0.25 * (us - 1680.0)

    def now(self):
        return self.t

    def wait_until(self, deadline):
        dt = 0.01
        while self.t < deadline - 1e-9:
            tl, tr = self.thrust(self.left), self.right_gain * self.thrust(self.right)
            self.u += dt * (tl + tr - 7.06 * self.u - 4.15 * self.u * abs(self.u)) / self.MASS
            self.r += dt * ((tr - tl) * self.ARM - 5.83 * self.r - 69.98 * self.r * abs(self.r) + self.wind) / self.IZ
            self.psi += dt * self.r
            self.x += dt * (self.u * math.cos(self.psi) + self.current[0])
            self.y += dt * (self.u * math.sin(self.psi) + self.current[1])
            self.t += dt

    def pose(self):
        ve = self.u * math.cos(self.psi) + self.current[0]
        vn = self.u * math.sin(self.psi) + self.current[1]
        u = ve * math.cos(self.psi) + vn * math.sin(self.psi)
        v = -ve * math.sin(self.psi) + vn * math.cos(self.psi)
        return Pose(self.t, self.x, self.y, compass(self.psi), u, v, math.hypot(u, v), -math.degrees(self.r))

    def check_conflict(self):
        pass

    def preflight(self):
        return "（--simulate：内置简化船模，不连 ROS、不写电调）"

    def open_driver(self):
        pass

    def write(self, left, right):
        self.left, self.right = left, right

    def driver_open(self):
        return True

    def close(self):
        pass


# 标定流程：解锁 → 各档（去程 → 掉头 → 回程 → 掉头）→ 中位；逐拍记 CSV，每秒打印一行。
class Calibration:
    """Runs the level sequence; every tick checks stop signals, GNSS age, geofence and ESC conflicts."""

    def __init__(self, io, args, esc, say, writer):
        self.io, self.args, self.esc, self.say, self.writer = io, args, esc, say, writer
        self.neutral, self.upper = esc["neutral_us"], esc["forward_max_us"]
        self.pulses = [self.neutral, self.neutral]
        self.stop_reason = None
        self.origin, self.started, self.next_tick, self.last_print = None, None, None, -1e9
        self.results, self.turns, self.zig, self.home = [], [], None, None
        self.launch, self.leg_reached_end = None, False

    # 每拍：检查停止条件、按爬坡限制写两路脉宽、记一行 CSV、等到下一拍；返回最新 Pose。
    def tick(self, phase, level, target, left, right):
        if self.stop_reason:
            raise Abort(f"收到{self.stop_reason}，停止")
        pose = self.io.pose()
        now = self.io.now()
        if pose is None or now - pose.received > ODOM_STALE:
            raise Abort(f"GNSS 里程计超过 {ODOM_STALE:.0f} 秒没有更新")
        distance = math.hypot(pose.x - self.origin[0], pose.y - self.origin[1])
        if distance > self.args.max_radius:
            raise Abort(f"离测线起点 {distance:.1f} 米，超过 --max-radius {self.args.max_radius:.0f} 米")
        self.io.check_conflict()
        for i, target_us in enumerate((left, right)):
            target_us = min(max(target_us, self.neutral), self.upper)
            if target_us == self.neutral:
                self.pulses[i] = self.neutral
            else:
                step = target_us - self.pulses[i]
                self.pulses[i] += max(-MAX_STEP_US, min(MAX_STEP_US, step))
        self.io.write(*self.pulses)
        elapsed = now - self.started
        self.writer.writerow([f"{time.time():.2f}", f"{elapsed:.2f}", phase, level,
                              "" if target is None else f"{target:.1f}", f"{self.pulses[0]:.1f}",
                              f"{self.pulses[1]:.1f}", f"{pose.x:.2f}", f"{pose.y:.2f}", f"{pose.heading:.1f}",
                              f"{pose.u:.3f}", f"{pose.v:.3f}", f"{pose.sog:.3f}", f"{pose.r_cw:.2f}",
                              f"{now - pose.received:.2f}", f"{distance:.1f}"])
        if now - self.last_print >= 1.0:
            self.last_print = now
            aim = "" if target is None else f"（目标 {target:5.1f}°）"
            self.say(f"[{phase} {level}] 左 {self.pulses[0]:.0f} 右 {self.pulses[1]:.0f} us  艏向 {pose.heading:5.1f}°{aim}"
                     f"  航速 {pose.sog:.2f} m/s（纵向 {pose.u:+.2f}）  离测线起点 {distance:4.1f} m")
        # A late tick restarts the schedule instead of bursting to catch up.
        self.next_tick = max(self.next_tick + 1.0 / RATE, self.io.now())
        self.io.wait_until(self.next_tick)
        return self.io.pose()

    # 两路中位保持 seconds 秒（解锁、收尾）。
    def hold_neutral(self, seconds, phase):
        end = self.io.now() + seconds
        while self.io.now() < end:
            self.tick(phase, int(self.neutral), None, self.neutral, self.neutral)

    # 船在测线上沿 course 方向离测线起点多少米。
    def along(self, course):
        pose, rad = self.io.pose(), math.radians(course)
        return (pose.x - self.origin[0]) * math.sin(rad) + (pose.y - self.origin[1]) * math.cos(rad)

    # 一个直航段：沿过起点、方向 course 的测线走，到测线上 end 米处（沿 course 量）结束；前 settle 秒稳定，之后逐拍取样。
    # 保向用对称差速（左 = level + d、右 = level - d，两路平均仍是 level），PI 积分把两桨的固有差别配平；
    # 纵向对地速度低于 HOLD_MIN_SPEED 时不加差速，免得把起转点以下的档位抬过起转点。
    # 船不动（取样 6 秒平均纵向速度低于 min_speed）或超过 leg_timeout 也结束；record=False 时只走不取样（回测线起点、出港、回下水点用）。
    # steady（度）给定时，到 end 后还要等艏向误差不超过它、转艏率不超过 3°/s 才结束（最多再走 10 米），Z 字起步前用。
    def leg(self, level, course, end, label, record=True, steady=None, timeout=None):
        args = self.args
        timeout = args.leg_timeout if timeout is None else timeout
        start = self.io.now()
        samples, off_since, reason, integral = [], None, "到测线端点", 0.0
        pose = self.io.pose()
        rad = math.radians(course)
        limit = args.diff_max / args.ki if args.ki > 0 else 0.0
        while True:
            elapsed = self.io.now() - start
            dx, dy = pose.x - self.origin[0], pose.y - self.origin[1]
            along = dx * math.sin(rad) + dy * math.cos(rad)
            cross = dx * math.cos(rad) - dy * math.sin(rad)   # metres to starboard of the line
            # Line-of-sight back onto the test line so crosswind leeway does not accumulate over the run.
            target = (course - max(-TRACK_STEER_MAX, min(TRACK_STEER_MAX,
                                                          math.degrees(math.atan2(cross, LOOKAHEAD))))) % 360.0
            error = wrap(target - pose.heading)
            if along >= end and (steady is None or along >= end + 10.0
                                 or (abs(error) <= steady and abs(pose.r_cw) <= 3.0)):
                break
            if elapsed >= timeout:
                reason = f"超过 {timeout:.0f} 秒"
                break
            if (record and elapsed >= args.settle + 6.0 and samples
                    and sum(s[1].u for s in samples) / len(samples) < args.min_speed):
                reason = "船基本不动"
                break
            d = 0.0
            if pose.u > HOLD_MIN_SPEED:
                integral = max(-limit, min(limit, integral + error / RATE))
                d = max(-args.diff_max, min(args.diff_max,
                                            args.kp * error + args.ki * integral - args.kd * pose.r_cw))
            left, right = level + d, level - d
            excess = max(left, right) - self.upper
            if excess > 0:   # keep the difference, give up a little of the mean at the top level
                left, right = left - excess, right - excess
            if abs(error) > SPIN_ABORT_DEG and pose.sog > HOLD_MIN_SPEED:
                off_since = self.io.now() if off_since is None else off_since
                if self.io.now() - off_since > SPIN_ABORT_TIME:
                    raise Abort(f"船头偏离目标超过 {SPIN_ABORT_DEG:.0f}° 持续 {SPIN_ABORT_TIME:.0f} 秒（风太大、缠桨或一侧不转？）")
            else:
                off_since = None
            measuring = record and elapsed >= args.settle
            phase = label if not record else f"{label}{'测' if measuring else '稳'}"
            pose = self.tick(phase, level, target, left, right)
            if measuring:
                samples.append((self.io.now(), pose, error, self.pulses[0], self.pulses[1]))
        self.leg_reached_end = reason == "到测线端点"
        if not record:
            return None
        stats = self.leg_stats(samples, course)
        if stats is not None:
            stats["end"] = reason
        return stats

    # 取样窗内的平均：纵向对地速度、对地航速、沿测线的位移速度、两路平均脉宽、左减右（配平量）、
    # 平均差速绝对值、艏向误差均方根、取样秒数。
    @staticmethod
    def leg_stats(samples, course):
        if len(samples) < 2:
            return None
        n = len(samples)
        first, last = samples[0], samples[-1]
        rad = math.radians(course)
        along = (last[1].x - first[1].x) * math.sin(rad) + (last[1].y - first[1].y) * math.cos(rad)
        return {
            "u": sum(s[1].u for s in samples) / n,
            "sog": sum(s[1].sog for s in samples) / n,
            "disp": along / max(1e-6, last[0] - first[0]),
            "left": sum(s[3] for s in samples) / n,
            "right": sum(s[4] for s in samples) / n,
            "trim": sum(s[3] - s[4] for s in samples) / n,
            "diff": sum(abs(s[3] - s[4]) for s in samples) / n,
            "herr": math.sqrt(sum(s[2] ** 2 for s in samples) / n),
            "seconds": last[0] - first[0],
        }

    # 转到 target：外侧桨 --turn-us、内侧中位，直到艏向误差小于 TURN_DONE_DEG；超时则中止。
    # side 为 None 时走近的一侧（开段前对准），掉头则按 --turn-side 每次同向，船回到测线上。
    # 每次转向记下用时、平均和最大转艏率、起始纵向速度（汇总里报掉头转艏率）。
    def turn(self, target, label, side=None):
        args = self.args
        start = self.io.now()
        pose = self.io.pose()
        u0, rates = pose.u, []
        side = side or ("right" if wrap(target - pose.heading) > 0 else "left")
        outer, inner = args.turn_us, self.neutral
        left, right = (outer, inner) if side == "right" else (inner, outer)
        while abs(wrap(target - pose.heading)) > TURN_DONE_DEG:
            if self.io.now() - start > args.turn_timeout:
                raise Abort(f"转向 {args.turn_timeout:.0f} 秒没转到 {target:.0f}°（风太大？换 --turn-side 或加大 --turn-us）")
            pose = self.tick(label, int(outer), target, left, right)
            rates.append(abs(pose.r_cw))
        if rates:
            self.turns.append({"label": label, "side": side, "seconds": self.io.now() - start, "u0": u0,
                               "rate": sum(rates) / len(rates), "peak": max(rates)})

    # 两路中位等船停稳（对地航速 < 0.1 m/s），最多 seconds 秒。
    def settle(self, course, seconds=ALIGN_SETTLE):
        end = self.io.now() + seconds
        while self.io.now() < end and self.io.pose().sog > 0.1:
            self.tick("停稳", int(self.neutral), course, self.neutral, self.neutral)

    # 开段前对准：船头偏离 course 超过 TURN_DONE_DEG 就转过去，再等船停稳（转向的余速会把起转点以下的档位推起来）。
    def align(self, course):
        if abs(wrap(course - self.io.pose().heading)) > TURN_DONE_DEG:
            self.turn(course, "对准")
            self.settle(course)

    # 中位滑行：记录航速衰减（推阻力曲线、停船距离），降到 GLIDE_END_SPEED、到 --glide 秒或沿 course 到 stop_along 米为止。
    def glide(self, course, label, stop_along):
        args = self.args
        if args.glide <= 0:
            return None
        start = self.io.now()
        first = pose = self.io.pose()
        reason = f"到 {args.glide:.0f} 秒"
        while True:
            if self.io.now() - start >= args.glide:
                break
            if pose.u < GLIDE_END_SPEED:
                reason = f"降到 {GLIDE_END_SPEED} m/s"
                break
            if self.along(course) >= stop_along:
                reason = "到滑行余量"
                break
            pose = self.tick(label, int(self.neutral), None, self.neutral, self.neutral)
        seconds = self.io.now() - start
        rad = math.radians(course)
        distance = (pose.x - first.x) * math.sin(rad) + (pose.y - first.y) * math.cos(rad)
        stats = {"v0": first.u, "v1": pose.u, "seconds": seconds, "distance": distance, "end": reason,
                 "decel": (first.u - pose.u) / seconds if seconds >= 1.0 else float("nan")}
        self.say(f"   滑行：{stats['v0']:.2f} → {stats['v1']:.2f} m/s，{seconds:.0f} 秒 {distance:.1f} 米，"
                 f"平均减速度 {stats['decel']:.3f} m/s²（{reason}）")
        return stats

    # 回到测线起点、船头朝测线方向：船已在测线起点外 RETURN_SLACK 米以上（低档蠕动、滑行、对准转向都会把船往前带）时，
    # 掉头、沿测线开回测线起点、再掉头；from_rest 时再中位等船停稳（起转点以下的档位要从静止开始判）。
    def to_line_start(self, heading, from_rest=False):
        args = self.args
        back = (heading + 180.0) % 360.0
        if self.along(heading) > RETURN_SLACK:
            self.say(f"   船已在测线 {self.along(heading):.0f} 米处，先开回测线起点")
            pose = self.io.pose()
            if abs(wrap(back - pose.heading)) > TURN_DONE_DEG:
                aligned = abs(wrap(heading - pose.heading)) <= TURN_DONE_DEG
                self.turn(back, "掉头", args.turn_side if aligned else None)
            self.leg(args.transit_us, back, 0.0, "回测线起点", record=False)
            self.turn(heading, "掉头", args.turn_side)
        self.align(heading)
        if from_rest:
            self.settle(heading, OFFSHORE_SETTLE)

    # Z 字操纵（10°/10° 式）：测线上两路 --zigzag-us 加对称差速 ±--zigzag-diff，船头偏过 ±--zigzag-deg 就反向；
    # 去程、回程各做一段（风的影响一正一反），量超越角、过零转艏率、换向间隔（艏向环调参用）。回程做完就在起点附近。
    def zigzag(self, heading):
        args = self.args
        level = args.zigzag_us
        back = (heading + 180.0) % 360.0
        self.say(f"== Z 字操纵：两路 {level:.0f} us、差速 ±{args.zigzag_diff:.0f} us，船头偏过 ±{args.zigzag_deg:.0f}° 换向，"
                 f"去程 {heading:.0f}°、回程 {back:.0f}° 各一段")
        self.zig = []
        self.to_line_start(heading)
        for course, runup, end, label in ((heading, ZIG_RUNUP, args.track, "Z去"),
                                          (back, ZIG_RUNUP - args.track, 0.0, "Z回")):
            # Pick up speed on the line and wait for a steady bow, so the first reversal is a real one.
            self.leg(level, course, runup, label + "加速", record=False, steady=5.0)
            run = self.zig_run(level, course, end, label)
            self.zig.append(run)
            self.say("   " + self.describe_zig(run))
            if course == heading:
                run["glide"] = self.glide(heading, "Z滑行", args.track + args.glide_room)
                self.turn(back, "掉头", args.turn_side)

    # 一段 Z 字：首舵朝测线方向打（跑完加速段船头还偏着时不算一次换向），到测线上 end 米、换够次数、
    # ZIG_STALL 秒没换向或船头偏出 ZIG_GIVE_UP_DEG 为止。
    def zig_run(self, level, course, end, label):
        args = self.args
        diff, limit_deg = args.zigzag_diff, args.zigzag_deg
        start = last_switch = self.io.now()
        pose = self.io.pose()
        sign = -1.0 if wrap(pose.heading - course) > 0 else 1.0
        samples, switches, reason = [], [], "到测线端点"
        while True:
            now = self.io.now()
            error = wrap(pose.heading - course)   # positive: bow to starboard of the line
            if self.along(course) >= end:
                break
            if len(switches) >= args.zigzag_switches:
                reason = f"换向 {len(switches)} 次"
                break
            if now - last_switch > ZIG_STALL:
                reason = f"{ZIG_STALL:.0f} 秒没偏到 ±{limit_deg:.0f}°（差速推不动船头？）"
                break
            if abs(error) > ZIG_GIVE_UP_DEG:
                reason = f"船头偏出 {ZIG_GIVE_UP_DEG:.0f}°"
                break
            if (sign > 0 and error >= limit_deg) or (sign < 0 and error <= -limit_deg):
                sign, last_switch = -sign, now
                switches.append((now, error))
            left, right = level + sign * diff, level - sign * diff
            excess = max(left, right) - self.upper
            if excess > 0:
                left, right = left - excess, right - excess
            pose = self.tick(label, int(level), (course + sign * limit_deg) % 360.0, left, right)
            samples.append((self.io.now(), wrap(pose.heading - course), pose.r_cw, sign, pose.u))
        stats = self.zig_stats(samples, switches, start, reason, level, diff, limit_deg)
        stats["course"], stats["label"] = course, label
        return stats

    # Z 字统计：每次换向后的超越角（船头冲过换向角多少度）、船头过测线方向时的转艏率、换向间隔、平均纵向速度。
    @staticmethod
    def zig_stats(samples, switches, start, reason, level, diff, limit_deg):
        overshoots = []
        for i, (t_switch, e_switch) in enumerate(switches):
            t_next = switches[i + 1][0] if i + 1 < len(switches) else float("inf")
            side = 1.0 if e_switch > 0 else -1.0
            window = [s[1] * side for s in samples if t_switch <= s[0] < t_next]
            # The last reversal counts only if the bow has already started coming back.
            if window and (t_next < float("inf") or window[-1] < max(window) - 1.0):
                overshoots.append(max(window) - abs(e_switch))
        crossings = [abs(b[2]) for a, b in zip(samples, samples[1:])
                     if switches and b[0] > switches[0][0] and a[1] * b[1] < 0]
        intervals = [b[0] - a[0] for a, b in zip(switches, switches[1:])]
        first = switches[0][0] - start if switches else float("nan")
        mean = lambda values: sum(values) / len(values) if values else float("nan")
        return {"level": level, "diff": diff, "limit": limit_deg, "switches": len(switches), "first": first,
                "overshoots": overshoots, "crossings": crossings, "intervals": intervals,
                "u": mean([s[4] for s in samples]), "seconds": samples[-1][0] - start if samples else 0.0,
                "rate": mean(crossings), "end": reason}

    # Z 字结果写成一句话。
    @staticmethod
    def describe_zig(zig):
        join = lambda values, fmt: "/".join(fmt.format(v) for v in values) or "—"
        gain = zig["rate"] / (2 * zig["diff"]) if zig["crossings"] else float("nan")
        return (f"{zig['label']}（航向 {zig['course']:.0f}°）{zig['level']:.0f}±{zig['diff']:.0f} us、±{zig['limit']:.0f}°："
                f"换向 {zig['switches']} 次"
                f"（首次 {zig['first']:.1f} 秒），超越角 {join(zig['overshoots'], '{:.1f}')}°，"
                f"过零转艏率 {join(zig['crossings'], '{:.1f}')}°/s（每 us 差速约 {gain:.2f}°/s），"
                f"换向间隔 {join(zig['intervals'], '{:.1f}')} 秒，平均纵向 {zig['u']:.2f} m/s；{zig['end']}")

    # 测完回下水点：船头转向岸（回程方向），用最低能动的档位沿出来时那条直线开回去，
    # 在离"下水点外 --home-margin 米处"还有该档实测滑行距离（至少 --home-lead 米）时松油门滑过去，不在岸边掉头。
    def go_home(self, heading):
        args = self.args
        back = (heading + 180.0) % 360.0
        moving = [r for r in self.results if r["out"] and r["out"]["u"] >= args.min_speed]
        level = moving[0]["level"] if moving else args.transit_us
        glide = moving[0]["glide"] if moving else None
        lead = args.home_lead
        if glide and glide["distance"] > lead:
            lead = min(glide["distance"], 15.0)
        stop_at = args.offshore - args.home_margin   # metres from the line start towards the launch point
        pose = self.io.pose()
        self.say(f"回下水点：离下水点 {self.from_launch():.1f} 米；用 {level:.0f} us 沿出来时的直线开回去，"
                 f"停在下水点外约 {args.home_margin:.0f} 米（提前 {lead:.1f} 米松油门）")
        if abs(wrap(back - pose.heading)) > TURN_DONE_DEG:
            aligned = abs(wrap(heading - pose.heading)) <= TURN_DONE_DEG
            self.turn(back, "回程掉头", args.turn_side if aligned else None)
        self.leg(level, back, stop_at - lead, "回下水点", record=False,
                 timeout=args.leg_timeout + (args.offshore + args.track) / 0.3)
        self.settle(back, HOME_SETTLE)
        pose = self.io.pose()
        self.home = (self.from_launch(), pose.heading, args.home_margin)
        self.say(f"回来了：离下水点 {self.home[0]:.1f} 米（目标 {args.home_margin:.0f} 米），艏向 {pose.heading:.0f}°，"
                 f"航速 {pose.sog:.2f} m/s")

    # 离下水点（开跑时的船位）多少米。
    def from_launch(self):
        pose = self.io.pose()
        return math.hypot(pose.x - self.launch[0], pose.y - self.launch[1])

    # 一段的结果写成一句话。
    @staticmethod
    def describe(stats):
        return (f"纵向对地 {stats['u']:.2f} m/s（两路平均 {stats['left']:.0f}/{stats['right']:.0f} us，"
                f"左减右 {stats['trim']:+.0f}；取样 {stats['seconds']:.0f} 秒，{stats['end']}）")

    # 整个流程：解锁 → 出港 → 各档（对准 → 去程 → 滑行 → 掉头 → 回程 → 掉头）→ Z 字 → 回下水点；
    # 结果逐档追加到 self.results，便于中止时也能输出已测部分。
    def run(self, heading):
        args = self.args
        self.started = self.next_tick = self.io.now()
        pose = self.io.pose()
        rad = math.radians(heading)
        self.launch = (pose.x, pose.y)
        # The test line starts --offshore metres out on the test heading; along() and the geofence count from there.
        self.origin = (pose.x + args.offshore * math.sin(rad), pose.y + args.offshore * math.cos(rad))
        back = (heading + 180.0) % 360.0
        self.say(f"电调中位 {self.neutral:.0f} us 保持 {ARM_TIME:.0f} 秒解锁")
        self.hold_neutral(ARM_TIME, "解锁")
        if args.offshore > 0:
            self.say(f"== 出港：用 {args.transit_us:.0f} us 沿 {heading:.0f}° 直行 {args.offshore:.0f} 米到测线起点，再停稳")
            # Throttle off well before the line start: the glide covers the rest.
            self.leg(args.transit_us, heading, -min(10.0, args.offshore / 2), "出港", record=False,
                     timeout=args.leg_timeout + args.offshore / 0.3)
        for index, level in enumerate(args.levels):
            self.say(f"== 第 {index + 1}/{len(args.levels)} 档 {level} us：去程，航向 {heading:.0f}°")
            record = {"level": level, "out": None, "back": None, "glide": None, "note": ""}
            self.results.append(record)
            # Creeping dead levels, glides and alignment turns move the boat out along the line; start each level
            # near the line start, and from rest until a level has moved the boat.
            live = any(r["out"] and r["out"]["u"] >= args.min_speed for r in self.results)
            self.to_line_start(heading, from_rest=not live)
            out = record["out"] = self.leg(level, heading, args.track, "去")
            if out is None and self.leg_reached_end:
                record["note"] = "去程没稳定就到了测线端点，没取到样（加长 --track 或减小 --settle）"
                self.say(f"   {level} us：{record['note']}")
            elif out is None or out["u"] < args.min_speed:
                record["note"] = "船基本不动，不测回程"
                self.say(f"   {level} us：纵向对地 {0 if out is None else out['u']:+.2f} m/s，船基本不动，跳过回程")
                continue
            if out:
                self.say(f"   去程 {level} us：{self.describe(out)}")
            record["glide"] = self.glide(heading, "滑行", args.track + args.glide_room)
            self.turn(back, "掉头", args.turn_side)
            self.say(f"   {level} us：回程，航向 {back:.0f}°")
            record["back"] = self.leg(level, back, 0.0, "回")
            if record["back"]:
                self.say(f"   回程 {level} us：{self.describe(record['back'])}")
            if index + 1 == len(args.levels) and not args.zigzag_us:
                break   # go_home takes it from here
            # A slow level may end its return leg short of the start; get back there before the next level.
            if self.along(heading) > RETURN_SLACK:
                self.say(f"   离测线起点还有 {self.along(heading):.0f} 米，用 {args.transit_us:.0f} us 走回去")
                self.leg(args.transit_us, back, 0.0, "回测线起点", record=False)
            self.turn(heading, "掉头", args.turn_side)
        self.say("全部档位测完")
        if args.zigzag_us:
            self.zigzag(heading)
        self.go_home(heading)


# 汇总：每档去程/回程/往返平均纵向对地速度、两路平均脉宽、左减右配平量、取样秒数；滑行表；掉头、Z 字、回下水点各一行；
# 每档数值写 summary CSV（逐拍原始数据在 .csv）。
def summarize(cal, esc, say, path):
    results = cal.results
    if not results:
        say("没有测完的档位")
    else:
        summarize_levels(results, esc, say, path)
    glides = [(r["level"], r["glide"]) for r in results if r.get("glide")]
    for run in cal.zig or []:
        if run.get("glide"):
            glides.append((f"Z字 {run['level']:.0f}", run["glide"]))
    if glides:
        say("")
        say("滑行（两路中位） | 起速 m/s | 末速 m/s | 秒 | 米 | 平均减速度 m/s² | 结束")
        for level, g in glides:
            say(f"{str(level):>16} | {g['v0']:8.2f} | {g['v1']:8.2f} | {g['seconds']:3.0f} | {g['distance']:4.1f} | "
                f"{g['decel']:15.3f} | {g['end']}")
    turns = [t for t in cal.turns if t["label"] == "掉头"]
    if turns:
        say("")
        say(f"掉头（外侧 {cal.args.turn_us:.0f} us、内侧中位，{len(turns)} 次）：平均用时 "
            f"{sum(t['seconds'] for t in turns) / len(turns):.1f} 秒，平均转艏率 "
            f"{sum(t['rate'] for t in turns) / len(turns):.1f}°/s，最大 {max(t['peak'] for t in turns):.1f}°/s"
            f"（起始纵向速度 {min(t['u0'] for t in turns):.2f}–{max(t['u0'] for t in turns):.2f} m/s）")
    for run in cal.zig or []:
        say(cal.describe_zig(run))
    if cal.home:
        say(f"结束位置：离下水点 {cal.home[0]:.1f} 米（目标 {cal.home[2]:.0f} 米），艏向 {cal.home[1]:.0f}°")


# 分档表与 summary CSV。
def summarize_levels(results, esc, say, path):
    rows = []
    say("")
    say("档位 us | 实发 us | 去程 m/s | 回程 m/s | 往返平均 | 左/右平均 us | 左减右 us | 取样秒 | 备注")
    for record in results:
        out, back = record["out"], record["back"]
        legs = [leg for leg in (out, back) if leg]
        mean = lambda key: sum(leg[key] for leg in legs) / len(legs) if legs else float("nan")
        notes = [record["note"]] if record["note"] else []
        if not legs and not record["note"]:
            notes.append("中止时这一档还没测完")
        if out and not back and not record["note"]:
            notes.append("只有去程，风流未抵消")
        if any(leg["seconds"] < SHORT_SAMPLE for leg in legs):
            notes.append(f"取样不足 {SHORT_SAMPLE:.0f} 秒（加长 --track）")
        if legs and not record["note"] and max(leg["herr"] for leg in legs) > 10.0:
            notes.append("航向没稳住（艏向误差均方根 >10°）")
        if legs and abs((mean("left") + mean("right")) / 2 - record["level"]) > 2.0:
            notes.append("保向差速顶到上限，两路平均低于档位")
        note = "；".join(notes)
        seconds = "—" if not legs else "/".join(f"{leg['seconds']:.0f}" for leg in legs)
        lr = "—" if not legs else f"{mean('left'):.0f}/{mean('right'):.0f}"
        trim = "—" if not legs else f"{mean('trim'):+.1f}"
        cell = lambda leg: "—" if not leg else f"{leg['u']:.2f}"
        average = "—" if not legs else f"{mean('u'):.2f}"
        say(f"{record['level']:7d} | {emitted_us(record['level'], esc):7.1f} | {cell(out):>8} | {cell(back):>8} | "
            f"{average:>8} | {lr:>12} | {trim:>9} | {seconds:>6} | {note}")
        values = lambda leg: ["" if not leg else f"{leg[k]:.3f}"
                              for k in ("u", "sog", "disp", "left", "right", "trim", "herr", "seconds")]
        glide = record.get("glide")
        rows.append([record["level"], f"{emitted_us(record['level'], esc):.1f}", *values(out), *values(back),
                     "" if not legs else f"{mean('u'):.3f}", "" if not legs else f"{mean('disp'):.3f}",
                     "" if not legs else f"{mean('trim'):.1f}",
                     *(["" if not glide else f"{glide[k]:.3f}" for k in ("v0", "v1", "seconds", "distance", "decel")]),
                     note])
    with open(path, "w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        legs = [f"{side}_{k}" for side in ("out", "back")
                for k in ("u", "sog", "disp", "left_us", "right_us", "trim_us", "heading_err_rms_deg", "seconds")]
        writer.writerow(["level_us", "emitted_us", *legs, "mean_u", "mean_disp", "mean_trim_us",
                         "glide_v0", "glide_v1", "glide_s", "glide_m", "glide_decel", "note"])
        writer.writerows(rows)
    moving = [r for r in results if r["out"] and r["out"]["u"] >= 0.1]
    if moving:
        say(f"最低能推动船的档位（去程纵向对地 ≥ 0.1 m/s）：{moving[0]['level']} us")
    say("左减右 = 走直线需要左桨比右桨多给的脉宽（两桨推力的固有差别加上风），正数表示左桨要多给")
    say(f"汇总已写入 {path}")


def parse_args(argv):
    parser = argparse.ArgumentParser(description="实船脉宽—航速标定（在导航容器里运行，电调节点须为 dry_run）")
    parser.add_argument("--levels", default=",".join(map(str, LEVELS)),
                        help="脉宽档位（us，逗号分隔，按顺序执行），默认 %(default)s")
    parser.add_argument("--track", type=float, default=30.0,
                        help="测线长度（米）：去程从测线起点往外走到这一端、回程走回测线起点，默认 %(default)s")
    parser.add_argument("--settle", type=float, default=12.0, help="每段先稳定的秒数，之后到段尾都取样，默认 %(default)s")
    parser.add_argument("--leg-timeout", type=float, default=60.0, help="单段最长秒数（低速档走不完测线时），默认 %(default)s")
    parser.add_argument("--heading", type=float, default=None, help="去程罗经航向（度）；默认取开跑时的艏向")
    parser.add_argument("--turn-us", type=float, default=1720.0, help="掉头时外侧桨脉宽，默认 %(default)s")
    parser.add_argument("--turn-side", choices=("right", "left"), default="right",
                        help="掉头方向（每次同向，船回到原航线上），默认 %(default)s")
    parser.add_argument("--turn-timeout", type=float, default=40.0, help="转向超时秒数，默认 %(default)s")
    parser.add_argument("--transit-us", type=float, default=1700.0,
                        help="出港用这个脉宽；慢档回程没回到测线起点时也用它走回去，默认 %(default)s")
    parser.add_argument("--min-speed", type=float, default=0.15,
                        help="去程纵向对地速度低于它就认为船不动、不测回程，默认 %(default)s m/s")
    parser.add_argument("--glide", type=float, default=10.0,
                        help="每档去程后两路中位滑行的最长秒数（测阻力和停船距离），0 不滑行，默认 %(default)s")
    parser.add_argument("--glide-room", type=float, default=8.0,
                        help="滑行最多冲出测线端点多少米，默认 %(default)s")
    parser.add_argument("--zigzag-us", type=float, default=1700.0,
                        help="各档测完后 Z 字操纵的两路脉宽，0 不做，默认 %(default)s")
    parser.add_argument("--zigzag-diff", type=float, default=20.0, help="Z 字差速（每侧 us），默认 %(default)s")
    parser.add_argument("--zigzag-deg", type=float, default=10.0, help="Z 字换向角（度），默认 %(default)s")
    parser.add_argument("--zigzag-switches", type=int, default=6, help="Z 字最多换向次数，默认 %(default)s")
    parser.add_argument("--offshore", type=float, required=True,
                        help="必填：开跑先沿测线航向直行多少米离岸（避开岸边障碍），测线从那里开始；在开阔水域起跑写 0")
    parser.add_argument("--home-margin", type=float, default=5.0,
                        help="测完沿原直线开回来，停在下水点外多少米，默认 %(default)s")
    parser.add_argument("--home-lead", type=float, default=3.0,
                        help="出港和回程时提前多少米松油门（回程会换成实测滑行距离），默认 %(default)s")
    parser.add_argument("--max-radius", type=float, default=50.0,
                        help="离测线起点超过此距离（米）立即停，默认 %(default)s")
    parser.add_argument("--kp", type=float, default=1.5, help="保向比例 us/度（每侧），默认 %(default)s")
    parser.add_argument("--ki", type=float, default=0.5, help="保向积分 us/(度·秒)，配平两桨固有差别，默认 %(default)s")
    parser.add_argument("--kd", type=float, default=1.0, help="保向阻尼 us/(度/秒)，默认 %(default)s")
    parser.add_argument("--diff-max", type=float, default=30.0, help="保向差速上限 us（每侧），默认 %(default)s")
    parser.add_argument("--config", default=DEPLOY_YAML, help="电调配置（读通道、中位、上限），默认 %(default)s")
    parser.add_argument("--namespace", default="/otter")
    parser.add_argument("--out", default="/workspace/cal", help="记录目录，默认 %(default)s")
    parser.add_argument("--tag", default=None, help="文件名时间标签，默认当前北京时间")
    parser.add_argument("--yes", action="store_true", help="不等回车确认直接开始")
    parser.add_argument("--no-i2c", action="store_true", help="不写电调，只打印（联调流程用）")
    parser.add_argument("--simulate", action="store_true", help="用内置简化船模演练流程（不连 ROS、不写电调）")
    args = parser.parse_args(argv)
    try:
        args.levels = [int(round(float(v))) for v in args.levels.split(",") if v.strip()]
    except ValueError:
        parser.error("--levels 要写成逗号分隔的数字，例如 1680,1690,1700")
    if not args.levels:
        parser.error("--levels 不能为空")
    if args.max_radius < args.track + args.glide_room + 5:
        parser.error("--max-radius 至少要比 --track 加 --glide-room 大 5 米（滑行后掉头还会冲出几米）")
    if args.max_radius < args.offshore + 10:
        parser.error("--max-radius 至少要比 --offshore 大 10 米（围栏以测线起点为圆心，下水点也要在圈里）")
    for key in ("track", "settle", "leg_timeout", "turn_timeout", "max_radius", "diff_max", "zigzag_diff",
                "zigzag_deg", "zigzag_switches"):
        if not getattr(args, key) > 0:
            parser.error(f"--{key.replace('_', '-')} 必须为正")
    for key in ("glide", "glide_room", "home_lead", "home_margin", "offshore", "zigzag_us"):
        if getattr(args, key) < 0:
            parser.error(f"--{key.replace('_', '-')} 不能为负")
    return args


def main(argv=None):
    args = parse_args(sys.argv[1:] if argv is None else argv)
    esc, found = load_esc_config(args.config)
    neutral, upper = esc["neutral_us"], esc["forward_max_us"]
    for level in args.levels + [args.turn_us, args.transit_us] + ([args.zigzag_us] if args.zigzag_us else []):
        if not neutral < level <= upper:
            print(f"脉宽 {level} 不在 ({neutral:.0f}, {upper:.0f}] us 内（中位与前进上限取自 {args.config}）", file=sys.stderr)
            return 2
    tag = args.tag or beijing("%Y%m%d_%H%M%S")
    os.makedirs(args.out, exist_ok=True)
    base = os.path.join(args.out, f"pwm_cal_{tag}")
    log_file = open(base + ".log", "w", encoding="utf-8")

    # 同时打印到终端和 .log 文件，行首北京时间（演练模式用船模时间）。
    def say(text):
        stamp = f"t+{io.now():6.1f}s" if args.simulate else beijing()
        line = f"{stamp} {text}" if text else ""
        print(line, flush=True)
        log_file.write(line + "\n")
        log_file.flush()

    io = SimIo() if args.simulate else RosIo(args.namespace, esc, args.no_i2c)
    csv_file = open(base + ".csv", "w", newline="", encoding="utf-8")
    writer = csv.writer(csv_file)
    writer.writerow(["wall_time", "t", "phase", "level_us", "target_deg", "left_us", "right_us", "x", "y",
                     "heading_deg", "u", "v", "sog", "yaw_rate_cw_dps", "odom_age_s", "dist_from_line_start"])
    cal = Calibration(io, args, esc, say, writer)

    # 停止信号只置标志，由每拍检查后统一回中位退出；SSH 断开（SIGHUP）也一样。
    def on_signal(signum, _frame):
        names = {signal.SIGINT: "Ctrl+C", signal.SIGTERM: "SIGTERM"}
        if hasattr(signal, "SIGHUP"):
            names[signal.SIGHUP] = "SIGHUP（终端断开）"
        cal.stop_reason = names.get(signum, str(signum))

    if hasattr(signal, "SIGHUP"):   # not on Windows (--simulate only)
        signal.signal(signal.SIGHUP, on_signal)
    status = 0
    try:
        say(f"电调配置：{'读自 ' + args.config if found else '没找到 ' + args.config + '，用默认值'}；"
            f"左桨通道 {esc['left_channel']}、右桨通道 {esc['right_channel']}、中位 {neutral:.0f}、上限 {upper:.0f} us")
        deadline = io.now() + 60.0
        while io.pose() is None or io.now() - io.pose().received > ODOM_STALE:
            if io.now() > deadline:
                raise Abort("60 秒内没有 GNSS 里程计（/otter/odom）：GNSS 没固定解或导航容器没起来")
            io.wait_until(io.now() + 0.5)
        say(io.preflight())
        pose = io.pose()
        heading = pose.heading if args.heading is None else args.heading % 360.0
        leg_time = min(args.leg_timeout, args.settle + args.track / 0.8)
        estimate = (len(args.levels) * (2 * leg_time + 35 + args.glide) + (150 if args.zigzag_us else 0)
                    + 2 * args.offshore / 0.8 + OFFSHORE_SETTLE + 40)
        side = "右" if args.turn_side == "right" else "左"
        say(f"下水点 ({pose.x:.1f}, {pose.y:.1f})，艏向 {pose.heading:.0f}°，航速 {pose.sog:.2f} m/s")
        if args.offshore > 0:
            say(f"出港：先用 {args.transit_us:.0f} us 沿 {heading:.0f}° 直行 {args.offshore:.0f} 米，到测线起点停稳"
                f"（这条直线要先看清没有障碍）")
        say(f"测线：从测线起点沿 {heading:.0f}° 往外 {args.track:.0f} 米，每档去程 + 回程，两端掉头都向{side}；"
            f"每段前 {args.settle:.0f} 秒稳定，之后到段尾取样")
        say("档位 us（芯片实发）：" + "、".join(f"{v}（{emitted_us(v, esc):.1f}）" for v in args.levels))
        extras = [f"每档去程后中位滑行（最长 {args.glide:.0f} 秒）" if args.glide > 0 else "",
                  f"最后 Z 字 {args.zigzag_us:.0f}±{args.zigzag_diff:.0f} us、±{args.zigzag_deg:.0f}°" if args.zigzag_us else "",
                  f"测完沿原直线开回，停在下水点外约 {args.home_margin:.0f} 米"]
        say("另外：" + "；".join(e for e in extras if e))
        say(f"最长约 {estimate / 60:.0f} 分钟。水域：从下水点往外约 {args.offshore + args.track + args.glide_room + 7:.0f} 米；"
            f"两端掉头会冲出测线约 10 米、甩到测线两侧各约 12 米，所以测线起点（下水点外 {args.offshore:.0f} 米）"
            f"往岸方向 10 米、两侧各 12 米内不能有障碍；离测线起点超过 {args.max_radius:.0f} 米自动停")
        say(f"记录：{base}.csv / .log / _summary.csv")
        if not args.yes:
            if not sys.stdin.isatty():
                raise Abort("不是交互终端：确认无误后加 --yes 再运行")
            input("回车开始（Ctrl+C 取消）：")
            # Odometry is not processed while waiting for Enter; catch up before the GNSS-age check runs.
            deadline = io.now() + 5.0
            io.wait_until(io.now() + 0.5)
            while io.pose() is None or io.now() - io.pose().received > 0.5:
                if io.now() > deadline:
                    raise Abort("回车后 5 秒内没有新的 GNSS 里程计")
                io.wait_until(io.now() + 0.1)
        signal.signal(signal.SIGINT, on_signal)
        signal.signal(signal.SIGTERM, on_signal)
        io.open_driver()
        cal.run(heading)
    except Abort as error:
        say(f"中止：{error}")
        status = 1
    except (KeyboardInterrupt, EOFError):
        say("已取消（还没开始驱动电调）")
        status = 1
    except Exception as error:  # noqa: BLE001 - any failure must still end at neutral
        say(f"异常：{type(error).__name__}: {error}")
        status = 1
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        drove = io.driver_open()
        if drove:
            for _ in range(3):
                try:
                    io.write(neutral, neutral)
                except OSError as error:
                    say(f"写中位失败：{error}（必要时 sudo ~/usv-deployment/tools/estop）")
                time.sleep(0.05)
            say(f"两路已回中位 {neutral:.0f} us 并保持")
        csv_file.close()
        summarize(cal, esc, say, base + "_summary.csv")
        if drove and not args.simulate and not args.no_i2c:
            say("恢复导航推力：~/usv-deployment/tools/thrust on")
        log_file.close()
        io.close()
    return status


if __name__ == "__main__":
    sys.exit(main())
