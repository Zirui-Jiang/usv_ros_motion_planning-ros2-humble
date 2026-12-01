# 0141 目标转避碰目标列表的节点：订阅接收节点转发的 /ladds/targets（0141 业务对象 JSON），
# 换成 usv_navigation_interfaces/TrackedTargetArray 发到本船的 perception/targets。原点须与解 0411 的原点相同。
"""ROS adapter from forwarded 0141 targets to collision-avoidance targets."""
import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from usv_navigation_interfaces.msg import TrackedTarget, TrackedTargetArray

from common.geodesy import GeoReference
from usv_ladds_bridge.config import validate_obstacle_object
from usv_ladds_bridge.target_tracks import KNOT, TrackConverter


class TargetTracksNode(Node):
    def __init__(self):
        super().__init__("usv_ladds_targets")
        for name, default in (("input_topic", "/ladds/targets"), ("output_topic", "/otter/perception/targets"),
                              ("frame_id", "otter/map"), ("origin_latitude", 39.9450901),
                              ("origin_longitude", 116.3342309), ("origin_altitude", 0.0),
                              ("speed_scale", KNOT), ("velocity_source", "auto"), ("default_radius", 5.0),
                              ("threat_radius_scale", 1.0), ("hold_unknown_velocity", True)):
            self.declare_parameter(name, default)
        value = lambda name: self.get_parameter(name).value
        self.frame = value("frame_id")
        self.converter = TrackConverter(
            GeoReference(value("origin_latitude"), value("origin_longitude"), value("origin_altitude")),
            speed_scale=value("speed_scale"), velocity_source=value("velocity_source"),
            default_radius=value("default_radius"), threat_radius_scale=value("threat_radius_scale"),
            hold_unknown=value("hold_unknown_velocity"))
        self.publisher = self.create_publisher(TrackedTargetArray, value("output_topic"), 10)
        self.create_subscription(String, value("input_topic"), self._on_targets, 10)
        self.failures = 0
        self.get_logger().info(f"0141 targets {value('input_topic')} -> {value('output_topic')} in {self.frame}")

    # 收到一包 0141：测量时刻取收到的时刻（报文本身不带时间）；坏包只计数，不发布。
    def _on_targets(self, message):
        try:
            content = validate_obstacle_object(json.loads(message.data))
        except (TypeError, ValueError) as error:
            self.failures += 1
            if self.failures in (1, 10, 100) or self.failures % 1000 == 0:
                self.get_logger().warning(f"drop invalid 0141 targets ({self.failures}): {error}")
            return
        now = self.get_clock().now()
        tracks, _ = self.converter.convert(content, now.nanoseconds * 1e-9)
        output = TrackedTargetArray()
        output.header.stamp, output.header.frame_id = now.to_msg(), self.frame
        output.targets = [TrackedTarget(source="ladds_0141", **track) for track in tracks]
        self.publisher.publish(output)


def main(args=None):
    rclpy.init(args=args)
    node = TargetTracksNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
