#!/usr/bin/env python3
# 实船现场任务工具：查看定位与导航状态、按当前船位偏移下发目标点、取消导航；在导航容器内运行。
"""Field helper for the lab boat. Run inside the navigation container.

  nav.py status                      GNSS, position and navigation state, once
  nav.py watch [SECONDS]             the same every second (default 600 s; Ctrl+C quits)
  nav.py ahead D [--speed V]         goal D metres ahead along the current heading
  nav.py goal DE DN [--speed V]      goal DE metres east and DN metres north of the boat
  nav.py abs X Y [--speed V]         goal at map coordinates (x east, y north, metres)
  nav.py stop                        cancel navigation; succeeds once zero thrust is confirmed

Goals go through ``navigation/navigate_to`` so the reply says whether the
decision node accepted them; it refuses a goal while another one is active
(run ``stop`` first). The map origin is the first valid GNSS fix after the
container started, so relative goals are the safe default.
"""
import argparse
import json
import math
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from std_srvs.srv import Trigger
from usv_navigation_interfaces.srv import NavigateTo

NAMESPACE = "/otter"
MAP_FRAME = "otter/map"
# 不带 --speed 时用部署层动力学 YAML 的巡航速度（容器内挂在 /deployment），与导航节点读的是同一份。
DYNAMICS_YAML = "/deployment/dynamics_real.yaml"
MAX_DISTANCE = 150.0     # m, larger goals need --force
ODOM_STALE = 1.0         # s without odom counts as "no position"


# 读部署层动力学 YAML 里的 cruising_speed；读不到返回 None。
def configured_cruising_speed():
    try:
        with open(DYNAMICS_YAML, encoding="utf-8") as stream:
            for line in stream:
                key, _, value = line.split("#", 1)[0].partition(":")
                if key.strip() == "cruising_speed":
                    return float(value)
    except (OSError, ValueError):
        return None
    return None


# 解析 JSON 状态字符串；格式不对时原样包一层，便于照常打印。
def parse_json(text):
    try:
        return json.loads(text)
    except ValueError:
        return {"raw": text}


# 订阅 odom、GNSS 状态和导航状态，各保留最新一条及收到时刻。
class FieldNav:
    def __init__(self):
        rclpy.init()
        self.node = rclpy.create_node("field_nav")
        self.odom, self.odom_time, self.gnss, self.nav = None, 0.0, None, None
        # Best-effort subscriptions match both reliable and best-effort publishers.
        self.node.create_subscription(Odometry, f"{NAMESPACE}/odom", self._on_odom, qos_profile_sensor_data)
        self.node.create_subscription(String, f"{NAMESPACE}/gnss/status",
                                      lambda m: setattr(self, "gnss", parse_json(m.data)), qos_profile_sensor_data)
        self.node.create_subscription(String, f"{NAMESPACE}/navigation_status",
                                      lambda m: setattr(self, "nav", parse_json(m.data)), qos_profile_sensor_data)

    def _on_odom(self, message):
        self.odom, self.odom_time = message, time.monotonic()

    # 处理回调一段时间；until 返回真时提前结束。
    def spin_for(self, seconds, until=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if until is not None and until():
                return True
        return False

    # 最新船位 (x 东, y 北, ROS yaw)；超过 ODOM_STALE 秒没更新返回 None。
    def pose(self):
        if self.odom is None or time.monotonic() - self.odom_time > ODOM_STALE:
            return None
        p, q = self.odom.pose.pose.position, self.odom.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return p.x, p.y, yaw

    # 等三路状态到齐（odom 可能因定位无效一直没有）；两路状态只有 1 Hz，Jetson 上发现还要一两秒，所以给足 6 秒。
    def collect(self, seconds=6.0):
        self.spin_for(seconds, lambda: self.gnss is not None and self.nav is not None and self.pose() is not None)

    # 一行一类打印 GNSS、船位、导航状态。
    def report(self):
        g = self.gnss
        if g is None:
            print("GNSS  没收到 gnss/status（定位节点没在跑？）")
        else:
            usable = "有" if g.get("odometry") else "无"
            reason = g.get("reason") or "-"
            print(f"GNSS  odom {usable}  原因 {reason}  RMC {g.get('rmc_status')}/{g.get('rmc_mode')}  "
                  f"艏向解 {g.get('heading_quality')}  卫星 {g.get('satellites')}")
        pose = self.pose()
        if pose is None:
            print("船位  没有 odom（定位不可用时不能下发目标）")
        else:
            x, y, yaw = pose
            compass = (90.0 - math.degrees(yaw)) % 360.0
            u = self.odom.twist.twist.linear.x
            print(f"船位  x {x:8.2f} m(东)  y {y:8.2f} m(北)  艏向 {compass:5.1f}°(北起顺时针)  航速 {u:4.2f} m/s")
        n = self.nav
        if n is None:
            print("导航  没收到 navigation_status（决策节点没在跑？）")
        else:
            speed = n.get("desired_speed_mps")
            speed_text = "" if speed is None else f"  设定航速 {speed:g} m/s"
            print(f"导航  {n.get('state')}  原因 {n.get('reason') or '-'}  任务 {n.get('task_id')}{speed_text}")

    def close(self):
        self.node.destroy_node()
        rclpy.shutdown()


# 打印一次状态。
def cmd_status(nav, _args):
    nav.collect()
    nav.report()
    return 0


# 每秒打印一次状态，直到超时或 Ctrl+C。
def cmd_watch(nav, args):
    end = time.monotonic() + args.seconds
    try:
        while time.monotonic() < end:
            nav.spin_for(1.0)
            print(time.strftime("%H:%M:%S"))
            nav.report()
    except KeyboardInterrupt:
        pass
    return 0


# 校验距离后经 navigate_to 下发目标，并跟看几秒导航状态。
def send_goal(nav, x, y, args):
    pose = nav.pose()
    if pose is None:
        nav.report()
        print("不下发：没有可用船位。")
        return 1
    bx, by, _ = pose
    distance = math.hypot(x - bx, y - by)
    if distance > MAX_DISTANCE and not args.force:
        print(f"不下发：目标离船 {distance:.1f} m，超过 {MAX_DISTANCE:g} m；确认无误请加 --force。")
        return 1
    if args.speed is None:
        args.speed = configured_cruising_speed()
        if args.speed is None:
            print(f"不下发：读不到 {DYNAMICS_YAML} 的 cruising_speed，请用 --speed 指定航速。")
            return 1
    if not 0.0 < args.speed <= 3.0:
        print("不下发：航速必须在 0 到 3 m/s 之间。")
        return 1
    client = nav.node.create_client(NavigateTo, f"{NAMESPACE}/navigation/navigate_to")
    if not client.wait_for_service(timeout_sec=5.0):
        print("不下发：找不到 navigation/navigate_to 服务（决策节点没在跑？）")
        return 1
    request = NavigateTo.Request()
    request.request_id = time.strftime("field-%Y%m%d-%H%M%S")
    request.goal.header.frame_id = MAP_FRAME
    request.goal.pose.position.x, request.goal.pose.position.y = float(x), float(y)
    bearing = math.atan2(y - by, x - bx)
    request.goal.pose.orientation.z, request.goal.pose.orientation.w = math.sin(bearing / 2.0), math.cos(bearing / 2.0)
    request.desired_speed_mps = float(args.speed)
    print(f"目标  x {x:.2f}  y {y:.2f}（离船 {distance:.1f} m，方位 {(90.0 - math.degrees(bearing)) % 360.0:.0f}°）"
          f"  航速 {args.speed:g} m/s  {request.request_id}")
    future = client.call_async(request)
    nav.spin_for(10.0, future.done)
    if not future.done() or future.result() is None:
        print("没收到决策回复（10 秒超时），请用 status 确认后再操作。")
        return 1
    response = future.result()
    if not response.accepted:
        print(f"决策拒收：{response.reason}" + ("（先执行 stop）" if response.reason.startswith("BUSY") else ""))
        return 1
    print(f"已受理，任务号 {response.task_id}；取消用 stop。")
    last = None
    end = time.monotonic() + 5.0
    while time.monotonic() < end:
        nav.spin_for(0.5)
        state = None if nav.nav is None else (nav.nav.get("state"), nav.nav.get("reason"))
        if state != last and state is not None:
            print(f"导航  {state[0]}  {state[1] or ''}")
            last = state
    return 0


# 沿当前艏向前方 D 米。
def cmd_ahead(nav, args):
    nav.collect()
    pose = nav.pose()
    if pose is None:
        return send_goal(nav, 0.0, 0.0, args)  # reports why there is no position
    x, y, yaw = pose
    return send_goal(nav, x + args.distance * math.cos(yaw), y + args.distance * math.sin(yaw), args)


# 相对当前船位向东 DE、向北 DN 米。
def cmd_goal(nav, args):
    nav.collect()
    pose = nav.pose()
    if pose is None:
        return send_goal(nav, 0.0, 0.0, args)
    return send_goal(nav, pose[0] + args.east, pose[1] + args.north, args)


# 地图绝对坐标。
def cmd_abs(nav, args):
    nav.collect()
    return send_goal(nav, args.x, args.y, args)


# 取消导航：决策等航控确认零推力后才回成功。
def cmd_stop(nav, _args):
    client = nav.node.create_client(Trigger, f"{NAMESPACE}/cancel_navigation")
    if not client.wait_for_service(timeout_sec=5.0):
        print("找不到 cancel_navigation 服务（决策节点没在跑？）——请用急停/断电。")
        return 1
    future = client.call_async(Trigger.Request())
    nav.spin_for(15.0, future.done)
    if not future.done() or future.result() is None:
        print("15 秒没收到取消结果——请用急停/断电，再用 status 确认。")
        return 1
    result = future.result()
    print(("已取消：" if result.success else "取消失败：") + (result.message or ""))
    return 0 if result.success else 1


def main(argv=None):
    parser = argparse.ArgumentParser(description="实船现场任务工具（容器内运行）")
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("status", help="打印一次 GNSS、船位、导航状态")
    watch = sub.add_parser("watch", help="每秒打印状态")
    watch.add_argument("seconds", nargs="?", type=float, default=600.0)
    for name, fields, text in (("ahead", ("distance",), "沿当前艏向前方 D 米"),
                               ("goal", ("east", "north"), "相对当前船位向东 DE、向北 DN 米"),
                               ("abs", ("x", "y"), "地图坐标 x 东、y 北")):
        command = sub.add_parser(name, help=text)
        for field in fields:
            command.add_argument(field, type=float)
        command.add_argument("--speed", type=float, default=None,
                             help=f"航速 m/s，默认取 {DYNAMICS_YAML} 的 cruising_speed")
        command.add_argument("--force", action="store_true", help=f"允许离船超过 {MAX_DISTANCE:g} m 的目标")
    sub.add_parser("stop", help="取消导航")
    args = parser.parse_args(argv)
    handlers = {"status": cmd_status, "watch": cmd_watch, "ahead": cmd_ahead, "goal": cmd_goal,
                "abs": cmd_abs, "stop": cmd_stop}
    nav = FieldNav()
    try:
        return handlers[args.command](nav, args)
    finally:
        nav.close()


if __name__ == "__main__":
    sys.exit(main())
