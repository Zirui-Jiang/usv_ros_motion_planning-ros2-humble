"""CCS 平台报文节点 usv_ladds_ccs：OSJET 每秒一条，由航控发给推进器的桨角、转速换算；COLTYP、OSBHV、OSCA
按决策状态里的避碰摘要发（决策没有避碰时没有这三条）。都交给 usv_ladds_tx 的通用发送通道。"""

from __future__ import annotations

import json
import math
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rcl_interfaces.msg import ParameterDescriptor
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from usv_navigation_interfaces.msg import NavigationReference, ThrusterCommand

from .ccs_messages import OSJET, AvoidanceReporter, coltyp_items, encode_collision_types, encode_jet, jet_message

# 决策参数快照里左右桨的转速上限（rpm），OSJET 的油门按它换算。
RPM_MAX_KEYS = ("usv_simulation.controller.thrust_allocator.left_rpm_max",
                "usv_simulation.controller.thrust_allocator.right_rpm_max")


class CcsReportNode(Node):
    def __init__(self):
        super().__init__('usv_ladds_ccs')
        defaults = dict(navigation_namespace='/otter', topic_tx_topic='/ladds/topic_tx',
                        latest_tx_topic='/ladds/latest_tx', osjet_period=1.0, command_timeout=1.0,
                        rpm_max=0.0, avoidance_arrive_distance=60.0)
        values = {key: self.declare_parameter(key, value, ParameterDescriptor(read_only=True)).value
                  for key, value in defaults.items()}
        namespace = values['navigation_namespace'].rstrip('/')
        self.command_timeout = float(values['command_timeout'])
        # 转速上限：参数大于 0 时用参数，否则取决策参数快照里的值（换船型不用改配置）。
        fixed = float(values['rpm_max'])
        self.rpm_max = (fixed, fixed) if fixed > 0.0 else None
        self.command = None
        self.command_at = float('-inf')
        self.position = None
        self.speed = 0.0
        self.encounter_items = set()
        self.reporter = AvoidanceReporter(values['avoidance_arrive_distance'])
        self.tx = self.create_publisher(String, values['topic_tx_topic'], 10)
        # OSJET 只留最新一条：桥卡住时不积压旧指令。
        self.jet_tx = self.create_publisher(String, values['latest_tx_topic'], QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(ThrusterCommand, namespace + '/thrusters/vector_cmd', self._on_command, 1)
        self.create_subscription(NavigationReference, namespace + '/navigation/reference', self._on_reference, 10)
        self.create_subscription(String, namespace + '/navigation_status', self._on_status, 10)
        self.create_subscription(Odometry, namespace + '/odom', self._on_odom,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_timer(float(values['osjet_period']), self._send_jet,
                          clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(
            f'CCS 平台报文：OSJET 每 {values["osjet_period"]:g} 秒一条，取自 {namespace}/thrusters/vector_cmd；'
            'COLTYP、OSBHV、OSCA 按决策状态里的避碰摘要发（决策没有避碰时不发）')

    def _publish(self, message, latest=False):
        publisher = self.jet_tx if latest else self.tx
        publisher.publish(String(data=json.dumps(dict(topic=message.topic, content=dict(key=message.key)))))

    def _on_command(self, message):
        self.command = message
        self.command_at = time.monotonic()

    def _on_reference(self, message):
        if self.rpm_max is not None and float(self.get_parameter('rpm_max').value) > 0.0:
            return
        try:
            parameters = json.loads(message.parameters_json or '{}')
            limits = tuple(float(parameters[key]) for key in RPM_MAX_KEYS)
        except (ValueError, TypeError, KeyError):
            return
        if all(math.isfinite(value) and value > 0.0 for value in limits):
            self.rpm_max = limits

    def _on_odom(self, message):
        pose, twist = message.pose.pose, message.twist.twist
        self.position = (pose.position.x, pose.position.y)
        self.speed = math.hypot(twist.linear.x, twist.linear.y)

    # 航控命令断流（含航控没起来）时发零油门、方位角 0，与 0054 的看门狗一致。
    def _send_jet(self):
        command = self.command
        if command is None or time.monotonic() - self.command_at > self.command_timeout:
            self._publish(encode_jet(0, 0.0, 0, 0.0), latest=True)
            return
        if self.rpm_max is None:
            if command.left_rpm or command.right_rpm:
                self.get_logger().warning('还不知道推进器转速上限（等决策的参数快照），OSJET 暂不发',
                                          throttle_duration_sec=10.0)
                return
            self._publish(encode_jet(0, 0.0, 0, 0.0), latest=True)
            return
        try:
            message = jet_message(command.left_angle, command.left_rpm, command.right_angle, command.right_rpm,
                                  *self.rpm_max)
        except ValueError as error:
            self.get_logger().warning(f'推进器命令换不成 OSJET：{error}', throttle_duration_sec=10.0)
            return
        self._publish(message, latest=True)

    # COLTYP：出现新的会遇目标或局面变化时发一条列出当前全部会遇目标；OSCA、OSBHV 按避让机动发。
    def _on_status(self, message):
        try:
            summary = json.loads(message.data).get('avoidance')
        except (ValueError, AttributeError):
            return
        if summary and not summary.get('error'):
            items = coltyp_items(summary.get('encounters'))
            fresh = set(items) - self.encounter_items
            self.encounter_items = set(items)
            if fresh:
                report = encode_collision_types(items)
                self._publish(report)
                self.get_logger().info(f'已上报会遇态势 {report.text}')
        for report in self.reporter.update(summary, self.position, self.speed):
            self._publish(report)
            self.get_logger().info(f'已上报 {report.text}')


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = CcsReportNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


__all__ = ['CcsReportNode', 'OSJET', 'main']
