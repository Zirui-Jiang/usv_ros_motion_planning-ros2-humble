# 目标上报节点：把本船探测到的目标列表（仿真里是目标船真值 perception/targets）编成 0141，交给发布节点发到 LaDDS。
# 联调目标跟踪时前端据此看到目标、按批号下发 0221。没有目标列表时什么都不发。
"""ROS adapter from the vessel's tracked targets to outbound 0141."""
import json
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from usv_navigation_interfaces.msg import TrackedTargetArray

from common.geodesy import GeoReference
from usv_ladds_bridge.target_report import BatchBook, encode_targets


class TargetReportNode(Node):
    def __init__(self):
        super().__init__("usv_ladds_target_report")
        for name, default in (("input_topic", "/otter/perception/targets"), ("odom_topic", "/otter/odom"),
                              ("output_topic", "/ladds/obstacle_in"), ("origin_latitude", 39.9450901),
                              ("origin_longitude", 116.3342309), ("origin_altitude", 0.0), ("period", 1.0)):
            self.declare_parameter(name, default)
        value = lambda name: self.get_parameter(name).value
        self.origin = GeoReference(value("origin_latitude"), value("origin_longitude"), value("origin_altitude"))
        self.book = BatchBook()
        self.snapshot = None
        self.own = None
        self.announced = set()
        self.publisher = self.create_publisher(String, value("output_topic"), 10)
        best = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(TrackedTargetArray, value("input_topic"), self._on_targets, best)
        self.create_subscription(Odometry, value("odom_topic"), self._on_odom,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        period = float(value("period"))
        if not period > 0:
            raise ValueError("period must be positive")
        # 按墙钟定时发：仿真比实时慢时前端仍每秒收到一包。
        self.create_timer(period, self._publish, clock=rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME))
        self.get_logger().info(f"targets {value('input_topic')} -> 0141 on {value('output_topic')} every {period:g} s")

    def _on_targets(self, message):
        self.snapshot = message

    def _on_odom(self, message):
        pose, q = message.pose.pose.position, message.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        if all(map(math.isfinite, (pose.x, pose.y, yaw))):
            self.own = (pose.x, pose.y, yaw)

    # 每个周期把最近一份快照发一次，发完清掉：目标列表停了，0141 也跟着停。
    def _publish(self):
        snapshot, self.snapshot = self.snapshot, None
        if snapshot is None:
            return
        content = encode_targets(snapshot.targets, self.origin, self.book, self.own)
        for target in content["targets"]:
            if target["batch"] not in self.announced:
                self.announced.add(target["batch"])
                self.get_logger().info(f"目标 {target['name']} 以批号 {target['batch']} 上报 0141")
        self.publisher.publish(String(data=json.dumps(content, ensure_ascii=False)))


def main(args=None):
    rclpy.init(args=args)
    node = TargetReportNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
