# 仿真目标船节点：按场景在 Gazebo 里生成目标船并逐拍移动，同时以真值发布目标列表（感知话题）和 RViz 标记。
"""Simulated target vessels: Gazebo models plus a ground-truth target list.

The node runs in the own vessel's namespace. It publishes
``perception/targets`` (usv_navigation_interfaces/TrackedTargetArray) in
``<namespace>/map`` and ``perception/target_markers`` for RViz. Motion starts
when ``targets/start`` (std_srvs/Trigger) is called, or automatically once the
own vessel's measured speed reaches ``autostart_speed`` (0 starts at once,
a negative value waits for the service). ``detection_range`` > 0 hides
targets farther than that from the own vessel, like a radar's range.
"""
import math
import random

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from gazebo_msgs.srv import SetEntityState, SpawnEntity
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray
from usv_navigation_interfaces.msg import TrackedTarget, TrackedTargetArray

from sim_env.target_scenario import TARGET_MODELS, load_scenario, model_sdf


# 节点：读取场景、生成模型、定时更新位置并发布真值。
class TargetVessels(Node):
    def __init__(self):
        super().__init__("target_vessels")
        self.declare_parameter("scenario_file", "")
        self.declare_parameter("autostart_speed", 0.3)
        self.declare_parameter("detection_range", 0.0)
        self.declare_parameter("publish_rate", 10.0)
        self.declare_parameter("update_rate", 20.0)
        self.declare_parameter("spawn_models", True)
        self.declare_parameter("position_noise", 0.0)
        path = self.get_parameter("scenario_file").value
        if not path:
            raise ValueError("scenario_file is required")
        self.plans = load_scenario(path)
        self.autostart = float(self.get_parameter("autostart_speed").value)
        self.range = float(self.get_parameter("detection_range").value)
        self.noise = float(self.get_parameter("position_noise").value)
        prefix = self.get_namespace().strip("/")
        self.frame = (prefix + "/" if prefix else "") + "map"
        self.started = None
        self.own = None
        self.spawned = {}
        self.pending = {}
        self.targets_pub = self.create_publisher(TrackedTargetArray, "perception/targets", 10)
        self.markers_pub = self.create_publisher(MarkerArray, "perception/target_markers", 1)
        self.create_subscription(Odometry, "odom", self._on_odom, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_service(Trigger, "targets/start", self._on_start)
        self.spawn_client = self.create_client(SpawnEntity, "/spawn_entity")
        self.state_client = self.create_client(SetEntityState, "/gazebo/set_entity_state")
        self.spawn_models = bool(self.get_parameter("spawn_models").value)
        self.create_timer(1.0 / float(self.get_parameter("update_rate").value), self._update)
        self.create_timer(1.0 / float(self.get_parameter("publish_rate").value), self._publish)
        self.get_logger().info(f"{len(self.plans)} target vessel(s) from {path}; frame {self.frame}")

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_odom(self, message):
        twist = message.twist.twist.linear
        self.own = (message.pose.pose.position.x, message.pose.pose.position.y, math.hypot(twist.x, twist.y))

    # 触发服务：第一次调用开始计时，之后重复调用不重置。
    def _on_start(self, request, response):
        if self.started is None:
            self.started = self._now()
            self.get_logger().info("Target vessels started")
        response.success, response.message = True, f"started at {self.started:.3f}"
        return response

    def _elapsed(self):
        return None if self.started is None else self._now() - self.started

    # 生成模型（服务可用后每个模型请求一次）、检查自动开始条件、按当前时刻设置每个模型的位姿。
    def _update(self):
        if self.started is None and (self.autostart == 0.0 or (
                self.autostart > 0.0 and self.own is not None and self.own[2] >= self.autostart)):
            self.started = self._now()
            self.get_logger().info("Target vessels started automatically")
        if not self.spawn_models:
            return
        if len(self.spawned) < len(self.plans):
            if not self.spawn_client.service_is_ready():
                return
            for plan in self.plans:
                if plan.id in self.spawned:
                    continue
                request = SpawnEntity.Request()
                request.name = "target_" + plan.id
                request.xml = model_sdf(request.name, plan)
                request.reference_frame = "world"
                x, y, heading, _, _ = plan.state(None)
                request.initial_pose.position.x, request.initial_pose.position.y = x, y
                request.initial_pose.position.z = 0.5 * plan.height - 0.5
                request.initial_pose.orientation.z = math.sin(heading / 2)
                request.initial_pose.orientation.w = math.cos(heading / 2)
                self.spawned[plan.id] = self.spawn_client.call_async(request)
            return
        if not self.state_client.service_is_ready():
            return
        elapsed = self._elapsed()
        for plan in self.plans:
            future = self.pending.get(plan.id)
            if future is not None and not future.done():
                continue
            x, y, heading, vx, vy = plan.state(elapsed)
            request = SetEntityState.Request()
            request.state.name = "target_" + plan.id
            request.state.reference_frame = "world"
            request.state.pose.position.x, request.state.pose.position.y = x, y
            request.state.pose.position.z = 0.5 * plan.height - 0.5
            request.state.pose.orientation.z = math.sin(heading / 2)
            request.state.pose.orientation.w = math.cos(heading / 2)
            request.state.twist.linear.x, request.state.twist.linear.y = vx, vy
            self.pending[plan.id] = self.state_client.call_async(request)

    # 发布真值目标列表（开始后才发布；可按探测距离过滤）和 RViz 标记。
    def _publish(self):
        stamp = self.get_clock().now().to_msg()
        elapsed = self._elapsed()
        message = TrackedTargetArray()
        message.header.stamp, message.header.frame_id = stamp, self.frame
        markers = MarkerArray()
        for index, plan in enumerate(self.plans):
            x, y, heading, vx, vy = plan.state(elapsed)
            visible = elapsed is not None and (
                self.range <= 0.0 or self.own is None or math.hypot(x - self.own[0], y - self.own[1]) <= self.range)
            if visible:
                noise_x = random.gauss(0.0, self.noise) if self.noise > 0 else 0.0
                noise_y = random.gauss(0.0, self.noise) if self.noise > 0 else 0.0
                message.targets.append(TrackedTarget(
                    id=plan.id, source="sim_truth", x=x + noise_x, y=y + noise_y, vx=vx, vy=vy,
                    radius=plan.radius, length=plan.length, width=plan.width, category=plan.category,
                    heading=heading, heading_known=True))
            markers.markers.extend(self._markers(index, plan, x, y, heading, vx, vy, stamp, visible))
        if elapsed is not None:
            self.targets_pub.publish(message)
        self.markers_pub.publish(markers)

    # 每条目标三个标记：船体方块、10 秒速度箭头、编号文字；未被“探测到”时显示为灰色。
    def _markers(self, index, plan, x, y, heading, vx, vy, stamp, visible):
        color = (0.95, 0.4, 0.1, 0.9) if visible else (0.5, 0.5, 0.5, 0.5)
        hull = Marker(type=Marker.CUBE, action=Marker.ADD, ns="target_hull", id=index)
        hull.pose.position.x, hull.pose.position.y, hull.pose.position.z = x, y, 0.5
        hull.pose.orientation.z, hull.pose.orientation.w = math.sin(heading / 2), math.cos(heading / 2)
        hull.scale.x, hull.scale.y, hull.scale.z = plan.length, plan.width, plan.height
        if plan.model:
            # 指定了外形：RViz 里画船模网格，用网格自带的材质。
            mesh, lift, turn = TARGET_MODELS[plan.model]
            hull.type, hull.mesh_resource, hull.mesh_use_embedded_materials = (
                Marker.MESH_RESOURCE, "package://sim_env/" + mesh, True)
            hull.pose.position.z = lift
            hull.pose.orientation.z = math.sin((heading + turn) / 2)
            hull.pose.orientation.w = math.cos((heading + turn) / 2)
            hull.scale.x = hull.scale.y = hull.scale.z = 1.0
        arrow = Marker(type=Marker.ARROW, action=Marker.ADD, ns="target_velocity", id=index)
        arrow.points = [Point(x=x, y=y, z=1.0), Point(x=x + 10.0 * vx, y=y + 10.0 * vy, z=1.0)]
        arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.4, 0.9, 0.9
        arrow.pose.orientation.w = 1.0
        text = Marker(type=Marker.TEXT_VIEW_FACING, action=Marker.ADD, ns="target_label", id=index,
                      text=f"{plan.id} {math.hypot(vx, vy):.1f}m/s")
        text.pose.position.x, text.pose.position.y, text.pose.position.z = x, y, plan.height + 2.0
        text.pose.orientation.w = 1.0
        text.scale.z = 2.0
        for marker in (hull, arrow, text):
            marker.header.frame_id, marker.header.stamp = self.frame, stamp
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
        if plan.model:
            # 颜色全 0 时 RViz 才按网格自带的材质显示。
            hull.color.r = hull.color.g = hull.color.b = hull.color.a = 0.0
        return hull, arrow, text


def main(args=None):
    rclpy.init(args=args)
    node = TargetVessels()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
