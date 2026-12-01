# 电量监控节点：每秒读 Jetson 板载 INA3221 的输入电压（即船载电池电压），折算剩余电量，到返航阈值时自动开回起航点。
"""Battery monitor and low battery return-to-home for the lab boat.

The Orin NX takes the pack voltage directly, so the INA3221 VDD_IN channel is
the battery voltage. It needs root, which the navigation container has. Only
the pack that powers the Jetson is visible here; the thruster pack is not.
"""
import glob
import json
import math
import time

from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import Trigger

from usv_navigation.node_runner import run_node
from usv_navigation_interfaces.srv import NavigateTo

from .home import HomeStore
from .return_home import ReturnConfig, ReturnHome
from .soc import VoltageWindow, pack_percent

PARAMETERS = {
    # INA3221 通道 1（VDD_IN）电压文件，单位毫伏；通配符匹配 hwmon 编号。
    "voltage_path": "/sys/bus/i2c/drivers/ina3221/1-0040/hwmon/hwmon*/in1_input",
    "voltage_scale": 0.001,
    "current_path": "/sys/bus/i2c/drivers/ina3221/1-0040/hwmon/hwmon*/curr1_input",
    "cells": 3,
    "sample_period": 1.0,
    "average_seconds": 10.0,
    # 每隔这么多秒在日志里打一行电量（低于告警线时改为每分钟一条告警）；0 关闭。
    "log_interval": 30.0,
    "warn_percent": 30.0,
    "return_percent": 20.0,
    "return_enabled": True,
    "return_speed": 0.5,
    "arrive_radius": 5.0,
    "retry_interval": 5.0,
    # 固定起航点（地图坐标 m）；NaN 表示不固定，用第一个任务开始时的船位。
    "home_x": math.nan,
    "home_y": math.nan,
    "home_file": "",
    "home_keep_hours": 6.0,
    "map_frame": "otter/map",
}
# 读数超出这个范围视为传感器故障，不参与电量判断。
VOLTAGE_RANGE = (5.0, 30.0)
ODOM_STALE = 2.0
STATUS_STALE = 3.0


# 节点：定时读电压 → 平均 → 电量；跟踪导航状态记起航点；电量到阈值交给 ReturnHome 决定取消/下发。
class BatteryNode(Node):
    def __init__(self, **kwargs):
        super().__init__("battery", **kwargs)
        v = {name: self.declare_parameter(name, default).value for name, default in PARAMETERS.items()}
        self.v = v
        self.cells = int(v["cells"])
        if self.cells < 1:
            raise ValueError("cells must be at least 1")
        self.window = VoltageWindow(float(v["average_seconds"]), float(v["sample_period"]))
        self.guard = ReturnHome(ReturnConfig(
            warn_percent=float(v["warn_percent"]), return_percent=float(v["return_percent"]),
            arrive_radius=float(v["arrive_radius"]), retry_interval=float(v["retry_interval"])))
        self.return_enabled = bool(v["return_enabled"])
        self.return_speed = float(v["return_speed"])
        if not 0.0 < self.return_speed <= 3.0:
            raise ValueError("return_speed must lie in (0, 3] m/s")
        self.homes = HomeStore(str(v["home_file"]), float(v["home_keep_hours"]),
                               (float(v["home_x"]), float(v["home_y"])))
        self.voltage = self.current = None
        self.sensor_error = ""
        self.odom, self.odom_at = None, float("-inf")
        self.status, self.status_at, self.last_request = None, float("-inf"), None
        self.warned_at, self.last_state, self.last_reason = float("-inf"), "MONITOR", ""
        self.logged_at = float("-inf")
        self.create_subscription(Odometry, "odom", self._on_odom, qos_profile_sensor_data)
        self.create_subscription(String, "navigation_status", self._on_status, qos_profile_sensor_data)
        # Clients share the node's default (mutually exclusive) group with the timer, so a service reply never
        # changes the return state in the middle of a tick. The timer never waits on a reply, so this cannot block.
        self.navigate = self.create_client(NavigateTo, "navigation/navigate_to")
        self.cancel = self.create_client(Trigger, "cancel_navigation")
        self.create_service(Trigger, "battery/set_home", self._set_home)
        self.status_pub = self.create_publisher(String, "battery/status", 1)
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(float(v["sample_period"]), self._tick, clock=steady)
        home = "未定（第一个任务开始时记录）" if self.homes.home is None else (
            f"({self.homes.home[0]:.1f}, {self.homes.home[1]:.1f}) 来自{self._home_source()}")
        self.get_logger().info(
            f"电量监控启动：{self.cells} 串三元锂，{v['average_seconds']:g} 秒平均，"
            f"{v['warn_percent']:g}% 告警，{v['return_percent']:g}% "
            f"{'自动返航' if self.return_enabled else '只告警（返航已关）'}，起航点 {home}")

    # ---- 输入 ----
    def _on_odom(self, message):
        self.odom, self.odom_at = message, time.monotonic()

    # 记导航状态；新任务开始（请求号变了且有目标）时，若还没有起航点就把当前船位记为起航点。
    def _on_status(self, message):
        try:
            status = json.loads(message.data)
        except ValueError:
            return
        if not isinstance(status, dict):
            return
        first = self.status is None
        self.status, self.status_at = status, time.monotonic()
        request = status.get("request_id")
        # A task already running when this node starts did not start here; its position is not home.
        started = not first and status.get("goal") is not None and request and request != self.last_request
        if status.get("goal") is not None:
            self.last_request = request
        if started and not self.guard.triggered:
            pose = self._pose()
            if pose is not None and self.homes.record(pose[0], pose[1], "first_task"):
                self.get_logger().info(f"记录起航点 ({pose[0]:.1f}, {pose[1]:.1f})（第一个任务开始时的船位）")

    # 手动把当前船位设为起航点（换了下水地点时用）。
    def _set_home(self, request, response):
        pose = self._pose()
        if pose is None:
            response.success, response.message = False, "没有船位（GNSS 无效），不能设起航点"
            return response
        if self.homes.fixed:
            response.success, response.message = False, "起航点由参数 home_x/home_y 固定，不能改"
            return response
        self.homes.record(pose[0], pose[1], "manual", force=True)
        response.success, response.message = True, f"起航点设为 ({pose[0]:.1f}, {pose[1]:.1f})"
        self.get_logger().info(response.message)
        return response

    def _pose(self):
        if self.odom is None or time.monotonic() - self.odom_at > ODOM_STALE:
            return None
        position = self.odom.pose.pose.position
        return position.x, position.y

    def _fresh_status(self):
        return self.status if time.monotonic() - self.status_at <= STATUS_STALE else None

    # ---- 读传感器 ----
    def _read(self, pattern):
        paths = sorted(glob.glob(pattern))
        if not paths:
            raise OSError(f"找不到 {pattern}")
        with open(paths[0], encoding="ascii") as stream:
            return float(stream.read().strip())

    def _sample(self, now):
        try:
            volts = self._read(self.v["voltage_path"]) * float(self.v["voltage_scale"])
        except (OSError, ValueError) as error:
            self.voltage, self.sensor_error = None, f"读电压失败：{error}"
            return
        if not VOLTAGE_RANGE[0] <= volts <= VOLTAGE_RANGE[1]:
            self.voltage, self.sensor_error = None, f"电压读数 {volts:.2f} V 不合理"
            return
        self.voltage, self.sensor_error = volts, ""
        self.window.add(now, volts)
        try:
            self.current = self._read(self.v["current_path"]) * 0.001
        except (OSError, ValueError):
            self.current = None

    # ---- 每拍 ----
    def _tick(self):
        now = time.monotonic()
        self._sample(now)
        average = self.window.average(now)
        percent = None if average is None else pack_percent(average, self.cells)
        if percent is not None and percent <= float(self.v["warn_percent"]) and now - self.warned_at >= 60.0:
            self.warned_at = now
            self.get_logger().warn(f"电量低：{average:.2f} V，约 {percent:.0f}%")
        elif percent is not None and now - self.logged_at >= float(self.v["log_interval"]) > 0.0:
            self.logged_at = now
            self.get_logger().info(f"电量 {average:.2f} V，约 {percent:.0f}%{self._log_detail()}")
        if self.sensor_error:
            self.get_logger().error(self.sensor_error, throttle_duration_sec=30.0)
        if self.return_enabled:
            action = self.guard.step(now, percent, self._fresh_status(), self._pose(), self.homes.home)
            if action is not None:
                self._dispatch(action)
        elif percent is not None and percent <= float(self.v["return_percent"]):
            self.get_logger().warn("电量已到返航阈值，但自动返航已关闭（return_enabled false）",
                                   throttle_duration_sec=60.0)
        current = (self.guard.state, self.guard.reason)
        if current != (self.last_state, self.last_reason):
            # rclpy fixes the severity per call site, so warn and info need separate calls.
            text = f"返航 {current[0]}：{current[1]}"
            if current[0] != "MONITOR":
                self.get_logger().warn(text)
            else:
                self.get_logger().info(text)
            self.last_state, self.last_reason = current
        self._publish(average, percent)

    def _publish(self, average, percent):
        pose, home = self._pose(), self.homes.home
        distance = None if pose is None or home is None else math.hypot(pose[0] - home[0], pose[1] - home[1])
        rounded = lambda value, digits: None if value is None else round(value, digits)  # noqa: E731
        self.status_pub.publish(String(data=json.dumps({
            "voltage": rounded(self.voltage, 3), "average": rounded(average, 3), "current": rounded(self.current, 3),
            "percent": rounded(percent, 1), "cells": self.cells, "sensor_error": self.sensor_error,
            "return_state": self.guard.state, "reason": self.guard.reason,
            "home": None if home is None else [round(home[0], 2), round(home[1], 2)],
            "home_source": self.homes.source, "distance_home": rounded(distance, 1),
        }, ensure_ascii=False, separators=(",", ":"))))

    # 定时日志的附加信息：电流、离起航点距离。
    def _log_detail(self):
        parts = []
        if self.current is not None:
            parts.append(f"{self.current:.2f} A")
        pose, home = self._pose(), self.homes.home
        if home is None:
            parts.append("起航点未定")
        elif pose is not None:
            parts.append(f"离起航点 {math.hypot(pose[0] - home[0], pose[1] - home[1]):.0f} m")
        return "，" + "，".join(parts) if parts else ""

    def _home_source(self):
        return {"fixed": "参数", "file": "上次保存", "first_task": "第一个任务", "manual": "手动"}.get(
            self.homes.source, self.homes.source)

    # ---- 服务调用 ----
    def _dispatch(self, action):
        client = self.cancel if action.kind == "cancel" else self.navigate
        if not client.service_is_ready():
            self.guard.call_failed(f"服务 {client.srv_name} 不在，稍后重试")
            return
        if action.kind == "cancel":
            future = client.call_async(Trigger.Request())
            future.add_done_callback(self._cancel_done)
            return
        request = NavigateTo.Request()
        request.request_id = time.strftime("battery-return-%Y%m%d-%H%M%S")
        request.goal.header.frame_id = str(self.v["map_frame"])
        request.goal.header.stamp = self.get_clock().now().to_msg()
        request.goal.pose.position.x, request.goal.pose.position.y = action.x, action.y
        pose = self._pose()
        bearing = 0.0 if pose is None else math.atan2(action.y - pose[1], action.x - pose[0])
        request.goal.pose.orientation.z = math.sin(bearing / 2.0)
        request.goal.pose.orientation.w = math.cos(bearing / 2.0)
        request.desired_speed_mps = self.return_speed
        future = client.call_async(request)
        future.add_done_callback(lambda done, rid=request.request_id: self._navigate_done(rid, done))

    def _cancel_done(self, future):
        try:
            result = future.result()
        except Exception as error:  # noqa: BLE001 - any transport failure means retry later
            self.guard.call_failed(f"取消调用失败：{error}")
            return
        self.guard.cancel_done(result.success, result.message)

    def _navigate_done(self, request_id, future):
        try:
            result = future.result()
        except Exception as error:  # noqa: BLE001
            self.guard.call_failed(f"返航目标下发失败：{error}")
            return
        self.guard.navigate_done(request_id, result.accepted, result.task_id, result.reason)


def main(args=None):
    run_node(BatteryNode, args)


if __name__ == "__main__":
    main()
