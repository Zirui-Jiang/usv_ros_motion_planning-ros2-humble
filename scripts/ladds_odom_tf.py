#!/usr/bin/env python3
# 无仿真联调的 TF 补充：把 0411 解出的 odom 逐条转成 odom→base_link，并补一份静态的 map→odom 单位变换。
"""Broadcast the vessel TF from the decoded 0411 odometry when Gazebo is absent.

Without Gazebo there is no fake_localization, yet the perception costmap needs
<ns>/map -> <ns>/base_link and the navigation nodes transform <ns>/odom poses
into <ns>/map. This node republishes every odometry pose as odom -> base_link
with the message's own stamp, plus one static identity map -> odom (the same
identity the simulation uses). Run it under the vessel namespace so the
relative ``odom`` topic resolves to /<ns>/odom, the topic usv_ladds_rx writes.
"""
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


# 由 odom 坐标系推出同前缀的 map 坐标系：wamv/odom → wamv/map，无前缀时为 map。
def map_frame_for(odom_frame):
    prefix, _, _ = odom_frame.rpartition('/')
    return prefix + '/map' if prefix else 'map'


# 订阅 odom；首条到来时按其坐标系发静态 map→odom，之后每条发 odom→base_link。
class OdomTfRelay(Node):
    """Relay odometry poses to TF; frames come from each odometry message."""

    def __init__(self):
        super().__init__('ladds_odom_tf')
        # Empty derives the map frame from the odometry frame prefix.
        self.map_frame = self.declare_parameter('map_frame', '').value
        self.broadcaster = TransformBroadcaster(self)
        self.static_broadcaster = StaticTransformBroadcaster(self)
        self.static_parent = None
        self.last_stamp = None
        self.create_subscription(Odometry, 'odom', self._on_odom,
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.get_logger().info(f'Relaying {self.resolve_topic_name("odom")} to TF')

    def _on_odom(self, message):
        parent, child = message.header.frame_id, message.child_frame_id
        if not parent or not child:
            self.get_logger().warning('odometry without frame_id or child_frame_id; no TF sent',
                                      throttle_duration_sec=10.0)
            return
        if self.static_parent != parent:
            self._send_static(parent)
        # tf2 rejects a repeated stamp for the same frame pair; skip duplicates instead of flooding warnings.
        stamp = (message.header.stamp.sec, message.header.stamp.nanosec)
        if stamp == self.last_stamp:
            return
        self.last_stamp = stamp
        transform = TransformStamped()
        transform.header = message.header
        transform.child_frame_id = child
        position = message.pose.pose.position
        transform.transform.translation.x = position.x
        transform.transform.translation.y = position.y
        transform.transform.translation.z = position.z
        transform.transform.rotation = message.pose.pose.orientation
        self.broadcaster.sendTransform(transform)

    # 地图与里程计重合（本项目仿真也是如此），只在两者名字不同时发单位变换。
    def _send_static(self, odom_frame):
        self.static_parent = odom_frame
        map_frame = self.map_frame or map_frame_for(odom_frame)
        if map_frame == odom_frame:
            return
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = map_frame
        transform.child_frame_id = odom_frame
        transform.transform.rotation.w = 1.0
        self.static_broadcaster.sendTransform(transform)
        self.get_logger().info(f'Static identity {map_frame} -> {odom_frame}')


def main():
    rclpy.init()
    node = OdomTfRelay()
    try:
        rclpy.spin(node)
    # launch 转发 Ctrl+C 时 rclpy 自己的信号处理会先关上下文，spin 以 ExternalShutdownException 退出。
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
