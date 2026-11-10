# CCS 测试平台适配节点：经 LaDDS 发会遇态势 COLTYP、本船行为 OSBHV、避让信息 OSCA，把决策参考轨迹换成
# waterjet 控制 OSJET（油门 + 方位角）发给平台（算法协议 1109 版，主题名就是这四个报文名）。
# 本船、目标、航线走后端转换后的 LaDDS 报文（0411、0141、0211），由 usv_ladds_bridge 接收。
"""ROS 2 adapter between the CCS test platform and the navigation stack.

The adapter sends ``COLTYP`` (encounter types) when the decision reports a new
encounter (target numbers from the 0141 batch numbers), ``OSBHV``/``OSCA``
(avoidance behaviour and manoeuvre) and one ``OSJET`` (waterjet power and nozzle
azimuth for both jets in one message) per second, steering along
``navigation/reference`` whenever it has a fresh own ship and a task. They go
out through usv_ladds_tx, which holds the only connection to the LaDDS relay;
the platform sends no replies.

The own ship, targets and route reach the stack as LaDDS 0411, 0141 and 0211,
handled by usv_ladds_bridge. The adapter only reads <ns>/odom and broadcasts the
TF for it.

The CCS package runs no usv_control, so the adapter is the decision's control
peer: it publishes a ``control`` heartbeat and ``navigation/control_report``
with the power it actually sent. A cancelled task gets zero power at once, so
the decision can confirm the cancellation and a new route can replace the old
one; reaching the final goal and stopping under 0332 are reported as finished.

The decision of this package has no holding mode, so a 0331 position hold is
finished here: the route adapter announces the point and the wanted heading on
``/ladds/position_hold``, and once the vessel has arrived the adapter keeps it
there, driving back when it drifts out of ``position_hold_radius`` and turning to
the wanted heading otherwise (see station_keeping.py).

Everything runs on the wall clock.
"""
from collections import Counter
import json
import math
import time
import uuid

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64, String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from usv_navigation.heartbeat import HEARTBEAT_PERIOD
from usv_navigation_interfaces.msg import ControlReport, ModuleHeartbeat, NavigationReference

from . import protocol
from .avoidance_report import AvoidanceReporter
from .console import (encounter_detail_text, encounter_short_text, encounter_text, maneuver_text, report_text,
                      review_failure_text, status_line)
from .encounter import coltyp_items
from .helm import HelmConfig, Telegraph, compass_from_yaw, desired_knots, pursue, rudder_order
from .jet_control import JetControlConfig, RescueJetController, _adrc_defaults, _pi_defaults
from .ladrc import LadrcConfig
from .navigation_link import ReferenceLink, goal_tolerance
from .protocol import KNOT, NAUTICAL_MILE, POWER_LIMIT
from .station_keeping import StationKeeper

PARAMETERS = {
    # 发给平台的报文交给 usv_ladds_tx 的通用发送通道：COLTYP、OSBHV、OSCA 按序发，OSJET 只留最新一条。
    "ladds_tx_topic": "/ladds/topic_tx",
    "ladds_latest_tx_topic": "/ladds/latest_tx",
    # 本船 odom（0411）超过这么多秒没更新就不再下发舵令和车钟令。
    "odom_timeout": 3.0,
    # 避碰规划用的最小安全会遇距离。safe_distance_nm（海里，start_ccs.bash --sda-nm 传入）大于 0 时节点一起来就下发给决策
    # （话题 collision_avoidance/safety_distance，米），决策按它同比放大避碰的时间、长度尺度；不大于 0 时决策沿用启动配置（0.5 海里）。
    "safe_distance_nm": 0.0,
    # 收到航线任务（决策发出有效参考轨迹）之前不发舵令和车钟，航行要等后端下发任务（0211 等）。
    # 任务结束或取消后照常发停船指令（车钟 0、保持艏向）。false 时还没有参考轨迹也按 default_speed_knots 保持当前艏向开船。
    "wait_for_task": True,
    "default_speed_knots": 10.0,
    # 纯追踪前视距离：max(lookahead_min 米, lookahead_time 秒 × 航速)；参考轨迹超过 reference_timeout 秒没更新就不用。
    "lookahead_time": 6.0,
    "lookahead_min": 30.0,
    "reference_timeout": 5.0,
    # 0332 刹停：油门、方位角归零，船速降到这么多节以下算停住，向决策回报。
    "brake_stop_knots": 0.5,
    # 0331 定点位控到点之后：漂出 position_hold_radius（米）就按 position_hold_speed_knots（节）开回去，回到半径一半以内停下
    # 并转到期望艏向；低速转向时两台喷泵的油门（%）。半径要大于转弯直径的一半以上：喷泵原地转不了艏，替身船模转弯半径约
    # 60 米，半径小于约 150 米时转一次艏就会漂出去。保持目标由航路适配节点发到 position_hold_topic。
    "position_hold_topic": "/ladds/position_hold",
    "position_hold_radius": 150.0,
    "position_hold_speed_knots": 5.0,
    "position_hold_turn_power": 15,
    # 按决策状态里的避碰机动上报 OSCA（避让时机、改向角、复航时机）和 OSBHV（CA、RV）；离回归起点不到
    # avoidance_arrive_distance（米）即报复航。
    "report_avoidance": True,
    "avoidance_arrive_distance": 60.0,
    # 终端里每隔这么多秒打印一行中文状态摘要（与 ccs/status 话题同一份内容）；0 为不打印。
    "console_status_period": 5.0,
    # 舵令和车钟由谁算：ccs 为交付的救援艇控制器（纵向 PI + 改进 ADRC + 推力分配，见 jet_control.py）；
    # ladrc 为同样的纵向 PI 和推力分配、艏向环换成带 ESO 的模型辅助线性 ADRC（见 ladrc.py）；
    # simple 为早先的简化舵令车钟（艏向误差比例舵令 + 速度表前馈车钟，两台同令，见 helm.py），留作对照。
    "controller": "ccs",
    # ccs、ladrc 的推力分配：differential 为交付的 ThrustAllocator 模式 0（左右油门差转艏，方位角恒发 0）；
    # nozzle 为两台同油门、两个喷口同角度偏转转艏（之前的做法）。
    "jet_allocation": "differential",
    # ccs、ladrc 用哪一版交付控制器（纵向 PI、改进 ADRC、差速分配器）：1024 为 ccs_controller（模式 0 方位角恒 0）；
    # 1104 为 ccs_controller_1104（模式 0 用喷口偏转出转艏力矩、不够再补油门差；两个喷口同步偏转），见 jet_control.py。
    "ccs_controller_version": "1024",
    # 1104 版时艏向三个增益（adrc_k_p/k_d/k_i_heading）整体乘的倍数：它的分配器按喷泵间距估喷口偏转的力矩，实际力臂是
    # 喷口到重心的纵向距离，偏转的转艏效果比它估的大数倍，靠降增益补；0.3 是替身船模上 27 种船模偏差下挑的。只在航行中乘：
    # 停船保持艏向时喷口不偏、只靠油门差（它算得对），不乘。1024 版不用。
    "adrc_gain_scale_1104": 0.3,
    # 各控制器共用：舵令（OSJET 方位角，度；协议允许到 45，控制器按 35 调过）和车钟（OSJET 油门，%）上限；
    # 100% 油门对应的航速（节），速度前馈按它线性估算。
    "rudder_limit": 35,
    "telegraph_limit": 100,
    "fallback_max_knots": 38.0,
    # ccs：两台喷泵满车钟总推力（牛）、喷口到重心距离（米）、算推力和增益的最低航速（米/秒）、增益调度参考航速（节）；
    # 纵向 PI 与改进 ADRC 的增益（参考航速下的值，运行时按航速缩放），单位见 jet_control.py。
    "jet_total_thrust_max": 20000.0,
    "jet_nozzle_lever": 5.5,
    "jet_min_effective_speed": 2.0,
    "jet_reference_speed_knots": 16.0,
    # nozzle 分配的舵效推力取法：thrust（喷水推进，默认）或 speed（舵效只随航速，平台实测转角偏大时改用），见 jet_control.py。
    "jet_steering_basis": "thrust",
    "pi_k_p_speed": 2000.0,
    "pi_k_i_speed": 150.0,
    "adrc_k_p_heading": 15000.0,
    "adrc_k_d_heading": 30000.0,
    "adrc_k_i_heading": 300.0,
    "adrc_integral_limit": 3000.0,
    "adrc_error_reset_deg": 20.0,
    "adrc_filter_window_length": 3,
    # 只有 1104 版 ADRC 有：艏向误差变化率计入积分的增益，0 为不用。
    "adrc_k_i_heading_add": 0.0,
    # ladrc：控制器带宽与观测器带宽（弧度/秒）、转动惯量估计（千克·米²）、16 节时的转艏阻尼率（1/秒）、
    # 低于参考航速时控制器带宽按航速减小的下限比例（1 为不调度）。
    "ladrc_controller_bandwidth": 0.3,
    "ladrc_observer_bandwidth": 0.5,
    "ladrc_inertia": 130000.0,
    "ladrc_damping_ref": 0.9,
    "ladrc_bandwidth_min_scale": 0.5,
    # simple：艏向误差衰减时间常数（秒）、单位航速舵效（度/秒每度每米/秒，手册拟合）、算舵效的最低航速（米/秒）；
    # 车钟对地航速比例增益（%/节）、积分增益（%/(节·秒)）、积分限幅（%）、只在误差不超过这么多节时积分。
    "heading_time_constant": 5.0,
    "rudder_gain_per_speed": 0.0275,
    "min_gain_speed": 2.0,
    "speed_kp": 2.0,
    "speed_ki": 0.2,
    "speed_integral_limit": 20.0,
    "speed_integral_band": 2.0,
}
CONTROLLERS = ("ccs", "ladrc", "simple")


# 节点：每秒按最新 odom 和参考轨迹算一次油门、方位角，经 usv_ladds_tx 发给平台。
class CcsBridgeNode(Node):
    """Drive the platform's vessel over LaDDS from the decision reference."""

    def __init__(self):
        super().__init__("ccs_bridge")
        self.p = {name: self.declare_parameter(name, default).value for name, default in PARAMETERS.items()}
        if self.p["controller"] not in CONTROLLERS:
            raise ValueError(f"controller must be one of {CONTROLLERS}, got {self.p['controller']!r}")
        self.helm = HelmConfig(int(self.p["rudder_limit"]), self.p["heading_time_constant"],
                               self.p["rudder_gain_per_speed"], self.p["min_gain_speed"])
        self.jet_config = self._jet_config()
        prefix = self.get_namespace().strip("/")
        prefix = prefix + "/" if prefix else ""
        self.map_frame, self.odom_frame, self.base_frame = prefix + "map", prefix + "odom", prefix + "base_link"

        # odom 和目标栅格由 usv_ladds_rx 发布，这里只读 odom。
        self.create_subscription(Odometry, "odom", self._on_odom,
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_timer(1.0, self._tick)
        self.status_pub = self.create_publisher(String, "ccs/status", 10)
        # 发给平台的报文；OSJET 只留最新一条，桥卡住时不积压旧指令。
        self.tx_pub = self.create_publisher(String, self.p["ladds_tx_topic"], 10)
        self.jet_pub = self.create_publisher(String, self.p["ladds_latest_tx_topic"], QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE))
        # 避碰规划用的安全会遇距离（米）：锁存，决策晚起也能拿到；planning_sda_nm 为最近下发的值（海里），
        # sda_confirmed 表示决策状态里已出现这个值。
        self.sda_pub = self.create_publisher(Float64, "collision_avoidance/safety_distance", QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.planning_sda_nm = None
        self.sda_confirmed = False
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.create_subscription(NavigationReference, "navigation/reference", self._on_reference, 10)
        self.create_subscription(String, "navigation_status", self._on_navigation_status, 10)
        self.create_subscription(String, self.p["position_hold_topic"], self._on_position_hold, 10)
        # 0331 保持目标 (x, y, 真北顺时针艏向或 None) 和到点后的保持逻辑。
        self.hold_target = None
        self.station = StationKeeper(self.p["position_hold_radius"], self.p["position_hold_speed_knots"],
                                     turn_power=int(self.p["position_hold_turn_power"]))
        self.reporter = AvoidanceReporter(self.p["avoidance_arrive_distance"])
        self.avoidance = None
        # 上次播报过的会遇记录（目标编号 → 记录）和避碰紧急状态，变化时在终端用中文提示。
        self.encounters = {}
        self.emergency = False
        # CCS 包不起航控 usv_control，本节点顶替它：发 control 心跳，回报最近一条发出去的 OSJET 油门（左、右，%），
        # 决策据此确认取消（换航线前）、到达终点和 0332 刹停完成。
        self.session = uuid.uuid4().hex
        self.link = ReferenceLink()
        self.goal_tolerance = None
        self.sent_power = (0, 0)
        self.heartbeat_sequence = 0
        self.heartbeat_pub = self.create_publisher(ModuleHeartbeat, "navigation/heartbeat", 10)
        self.report_pub = self.create_publisher(ControlReport, "navigation/control_report", QoSProfile(
            depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE))
        self.create_timer(HEARTBEAT_PERIOD, self._heartbeat, clock=Clock(clock_type=ClockType.STEADY_TIME))

        # 任务状态（waiting / tracking / stopped / holding / braking / idle），变化时在终端提示一次；
        # 收到过参考轨迹后参考又消失（到达终点、无路可走），车钟归零停船并保持最后的期望艏向。
        self.task = None
        self.guided = False
        self.hold_heading = None
        self.telegraph = Telegraph.linear(self.p["fallback_max_knots"], kp=self.p["speed_kp"], ki=self.p["speed_ki"],
                                          integral_limit=self.p["speed_integral_limit"],
                                          limit=int(self.p["telegraph_limit"]),
                                          integral_band=self.p["speed_integral_band"])
        self.jet = (RescueJetController.linear(self.p["fallback_max_knots"], self.jet_config)
                    if self.p["controller"] in ("ccs", "ladrc") else None)
        self.reference = None
        self.reference_wall = -math.inf
        self.own = None
        self.odom_state = None
        self.odom_wall = -math.inf
        self.last_steer_wall = None
        self.orders = None
        # usv_ladds_tx 已订阅发送通道；各主题已发出的条数；上一拍决策会遇局面对应的 COLTYP 条目（出现新条目才发）。
        self.connected = False
        self.sent_counts = Counter()
        self.encounter_items = set()

        self._send_static_tf()
        if self.p["safe_distance_nm"] > 0.0:
            self._publish_safe_distance(self.p["safe_distance_nm"], "固定值 safe_distance_nm（--sda-nm）")
        self.create_timer(1.0, self._publish_status)
        if self.p["console_status_period"] > 0.0:
            self.create_timer(float(self.p["console_status_period"]), self._log_console_status)
        task = "收到航线任务前不发" if self.p["wait_for_task"] else "没有任务时按缺省航速保持艏向"
        self.get_logger().info(f"CCS 适配节点：本船取 {self.resolve_topic_name('odom')}（LaDDS 0411），航线和目标经 LaDDS 桥"
                               f"（0211、0141）；发给平台的 COLTYP、OSBHV、OSCA、OSJET 走 LaDDS，平台不回执；OSJET {task}；"
                               f"控制器 {self._controller_text()}")

    # 终端提示用的控制器说明：ccs、ladrc 带上交付控制器版本和推力分配方式（simple 总是两台同令、喷口转向）。
    def _controller_text(self):
        name = self.p["controller"]
        if name == "simple":
            return name
        version = self.jet_config.controller_version
        allocation = self.p["jet_allocation"]
        if allocation == "nozzle":
            how = "两台同油门、喷口同角度偏转"
        elif version == "1104":
            how = "两个喷口同步偏转转艏、不够再补左右油门差"
        else:
            how = "左右油门差转艏、方位角 0"
        return f"{name}，交付控制器 {version} 版，推力分配 {allocation}（{how}）"

    # ---------------- 发给平台 ----------------

    # usv_ladds_tx 是否已订阅发送通道；变化时提示一次，重新连上后把当前的会遇局面重报一次。
    def _check_link(self):
        connected = self.jet_pub.get_subscription_count() > 0
        if connected != self.connected:
            self.connected = connected
            if connected:
                self.encounter_items = set()
                self.get_logger().info("LaDDS 桥发送节点 usv_ladds_tx 已就绪，报文经它发给平台")
            else:
                self.get_logger().warning("LaDDS 桥发送节点 usv_ladds_tx 不在了，暂停发给平台")
        return connected

    # 交给 usv_ladds_tx 发到报文同名的 LaDDS 主题；它不在时返回 False。
    def _send(self, message):
        if not self._check_link():
            return False
        publisher = self.jet_pub if message.topic == protocol.OSJET else self.tx_pub
        publisher.publish(String(data=json.dumps(dict(topic=message.topic, content=dict(key=message.key)))))
        self.sent_counts[message.topic] += 1
        return True

    # 下发避碰规划用的安全会遇距离（海里换成米）；决策状态里出现这个值才算用上（见 _on_navigation_status）。
    def _publish_safe_distance(self, nautical_miles, why):
        self.planning_sda_nm, self.sda_confirmed = float(nautical_miles), False
        self.sda_pub.publish(Float64(data=self.planning_sda_nm * NAUTICAL_MILE))
        self.get_logger().info(f"避碰按最小安全会遇距离 {self.planning_sda_nm:.2f} 海里"
                               f"（{self.planning_sda_nm * NAUTICAL_MILE:.0f} 米）规划：{why}")

    # 救援艇控制器参数：节点参数覆盖 jet_control 的默认值。
    def _jet_config(self):
        p = self.p
        pi = _pi_defaults()
        pi.update(k_p_speed=p["pi_k_p_speed"], k_i_speed=p["pi_k_i_speed"])
        adrc = _adrc_defaults()
        adrc.update(k_p_heading=p["adrc_k_p_heading"], k_d_heading=p["adrc_k_d_heading"],
                    k_i_heading=p["adrc_k_i_heading"], integral_min=-p["adrc_integral_limit"],
                    integral_max=p["adrc_integral_limit"], error_reset_deg=p["adrc_error_reset_deg"],
                    filter_window_length=p["adrc_filter_window_length"], k_i_heading_add=p["adrc_k_i_heading_add"])
        ladrc = LadrcConfig(controller_bandwidth=p["ladrc_controller_bandwidth"],
                            observer_bandwidth=p["ladrc_observer_bandwidth"], inertia=p["ladrc_inertia"],
                            damping_ref=p["ladrc_damping_ref"], bandwidth_min_scale=p["ladrc_bandwidth_min_scale"])
        return JetControlConfig(total_thrust_max=p["jet_total_thrust_max"], nozzle_lever=p["jet_nozzle_lever"],
                                rudder_limit=int(p["rudder_limit"]), telegraph_limit=int(p["telegraph_limit"]),
                                min_effective_speed=p["jet_min_effective_speed"],
                                reference_speed=p["jet_reference_speed_knots"] * KNOT,
                                allocation=p["jet_allocation"], steering_basis=p["jet_steering_basis"], pi=pi, adrc=adrc,
                                heading_controller="ladrc" if p["controller"] == "ladrc" else "delivered",
                                ladrc=ladrc, controller_version=str(p["ccs_controller_version"]),
                                heading_gain_scale=(float(p["adrc_gain_scale_1104"])
                                                    if str(p["ccs_controller_version"]) == "1104" else 1.0))

    # usv_ladds_rx 由 0411 解出的 odom。记下地图坐标、真北顺时针艏向和航速（节），并发它对应的 TF。
    def _on_odom(self, message):
        if message.header.frame_id and message.header.frame_id != self.odom_frame:
            self.get_logger().warning(f"本船 odom 的坐标系是 {message.header.frame_id}，应为 {self.odom_frame}",
                                      throttle_duration_sec=10.0)
        pose, twist = message.pose.pose, message.twist.twist
        yaw = math.atan2(2.0 * (pose.orientation.w * pose.orientation.z + pose.orientation.x * pose.orientation.y),
                         1.0 - 2.0 * (pose.orientation.y ** 2 + pose.orientation.z ** 2))
        speed = math.copysign(math.hypot(twist.linear.x, twist.linear.y), twist.linear.x)
        self.odom_state = (pose.position.x, pose.position.y, compass_from_yaw(yaw), speed / KNOT)
        self.odom_wall = time.monotonic()
        self.own = dict(x=round(pose.position.x, 1), y=round(pose.position.y, 1),
                        heading=round(self.odom_state[2], 1), knots=round(self.odom_state[3], 1))
        transform = TransformStamped()
        transform.header.stamp = message.header.stamp
        transform.header.frame_id = self.odom_frame
        transform.child_frame_id = self.base_frame
        transform.transform.translation.x, transform.transform.translation.y = pose.position.x, pose.position.y
        transform.transform.rotation = pose.orientation
        self.tf.sendTransform(transform)

    # 每秒按最新 odom 下发一次舵令和车钟令；LaDDS 桥不在或 odom 过期就停发，等它恢复
    # （停发期间控制器不积分，恢复后的第一拍按 1 秒算）。
    def _tick(self):
        connected = self._check_link()
        if self.odom_state is None:
            return
        if not connected:
            self.last_steer_wall = None
            return
        now = time.monotonic()
        if now - self.odom_wall > self.p["odom_timeout"]:
            self.get_logger().warning(f"已 {now - self.odom_wall:.1f} 秒没收到 LaDDS 0411 本船数据（超过 "
                                      f"{self.p['odom_timeout']:g} 秒），暂停下发舵令车钟",
                                      throttle_duration_sec=5.0)
            self.last_steer_wall = None
            return
        dt = 1.0 if self.last_steer_wall is None else now - self.last_steer_wall
        self.last_steer_wall = now
        self._steer(*self.odom_state, dt)

    # 按参考轨迹求期望艏向和航速，发一条 OSJET：两台喷泵的油门和方位角由控制器给出（差速分配时油门不同、方位角为 0；
    # nozzle 分配和 simple 时两台同令），翻斗置 0；heading 为真北顺时针度。
    def _steer(self, x, y, heading, knots_now, dt):
        link = self.link
        speed = knots_now * KNOT
        # 先判当前任务是否已到达终点、0332 刹停是否已停住：判到就不再跟踪，回报随本拍发出。
        distance = link.reach(x, y, self.goal_tolerance)
        if distance is not None:
            self.reference = None
            self.get_logger().info(f"到达终点：离终点 {distance:.0f} 米，不超过判定半径 {self.goal_tolerance:g} 米，"
                                   "向决策回报任务完成；之后停船并保持艏向")
        if link.stop_reached(knots_now, self.p["brake_stop_knots"]):
            self.get_logger().info(f"0332 刹停：船速 {knots_now:.1f} 节，不超过 {self.p['brake_stop_knots']:g} 节，"
                                   "算停住，向决策回报")
        if link.zero_output or link.braking:
            # 撤销的任务和 0332 刹停都是油门、方位角归零。刹停不保持艏向：喷泵倒车推力比正车弱得多，
            # 差速保艏向的一正一负合起来仍向前推，船会一直以一节多的速度往前走、停不下来。
            self._send_zero("idle" if link.zero_output else "braking")
            self._publish_report()
            return
        guidance = None
        if self.reference is not None and time.monotonic() - self.reference_wall <= self.p["reference_timeout"]:
            lookahead = max(self.p["lookahead_min"], self.p["lookahead_time"] * speed)
            guidance = pursue(self.reference, x, y, lookahead)
        if guidance is not None:
            self.hold_heading, self.guided = guidance.heading, True
        station = None
        if guidance is None and link.finished == "GOAL_REACHED" and self.hold_target is not None:
            station = self.station.order(self.hold_target[0] - x, self.hold_target[1] - y, heading, knots_now,
                                         self.hold_target[2])
            self.guided = True
            if station.heading is not None:
                self.hold_heading = station.heading
        if not self.guided and self.p["wait_for_task"]:
            # 还没收到过航线任务：不控制，外部仿真里的船保持原状态。
            self.orders = dict(controller=self.p["controller"], waiting_for_task=True, task="waiting")
            self._task_changed("waiting")
            return
        if self.hold_heading is None:
            self.hold_heading = heading
        knots = (station.knots if station is not None
                 else desired_knots(guidance, 0.0 if self.guided else self.p["default_speed_knots"]))
        if station is not None and station.direct is not None:
            # 低速转向和滑停不走控制器：两台同油门，喷口角按普通舵右正，换成 OSJET 的左正右负。
            power, nozzle = station.direct
            azimuth = protocol.AZIMUTH_SIGN * nozzle + 0.0
            orders = (power, azimuth, power, azimuth)
        elif self.jet is not None:
            orders = self.jet.update(self.hold_heading, heading, knots * KNOT, speed, dt)
        else:
            rudder = rudder_order(self.hold_heading, heading, speed, self.helm)
            telegraph = self.telegraph.update(knots, knots_now, dt)
            # 舵令右正，OSJET 方位角左正右负。
            azimuth = protocol.AZIMUTH_SIGN * rudder + 0.0
            orders = (telegraph, azimuth, telegraph, azimuth)
        self._send_jet(orders)
        task = "tracking" if guidance is not None else ("stopped" if self.guided else "holding")
        if station is not None:
            task = "position_hold"
        self.orders = dict(controller=self.p["controller"], task=task, power=[orders[0], orders[2]],
                           azimuth=[orders[1], orders[3]], heading=round(self.hold_heading, 1), knots=round(knots, 1),
                           guided=guidance is not None,
                           **(self.jet.last if self.jet is not None else {}))
        self._task_changed(task)
        self._publish_report()

    # 发一条 OSJET；交给发送通道才记为平台正在执行的油门（回报给决策的就是它）。
    def _send_jet(self, orders):
        if self._send(protocol.encode_jet(*orders)):
            self.sent_power = (orders[0], orders[2])

    # 油门、方位角都归零（不保持艏向）：task 为 idle（决策撤销了任务，确认零输出后才接新航线）或 braking（0332 刹停）。
    def _send_zero(self, task):
        self._send_jet((0, 0.0, 0, 0.0))
        heading = self.orders.get("heading", 0.0) if self.orders else 0.0
        self.orders = dict(controller=self.p["controller"], task=task, power=[0, 0], azimuth=[0.0, 0.0],
                           heading=heading, knots=0.0, guided=False)
        self._task_changed(task)

    # control 心跳（0.2 秒一次，决策和 0051 模块状态都看它），顺带补发一次控制回报。
    def _heartbeat(self):
        self.heartbeat_sequence += 1
        self.heartbeat_pub.publish(ModuleHeartbeat(module="control", session=self.session,
                                                   sequence=self.heartbeat_sequence, ready=True))
        self._publish_report()

    # 控制回报：当前参考的任务号和序号、本节点的结论，以及最近发出去的油门（归一到 ±1）；没收到过参考时不发。
    def _publish_report(self):
        link = self.link
        if not link.planner_session:
            return
        tracking = bool(self.orders) and self.orders.get("task") == "tracking"
        message = ControlReport()
        message.header.stamp = self.get_clock().now().to_msg()
        message.control_session, message.planner_session = self.session, link.planner_session
        message.task_id, message.reference_sequence = link.task_id, link.sequence
        message.state = link.report_state(tracking)
        message.task_finished = link.finished is not None
        message.left = self.sent_power[0] / POWER_LIMIT
        message.right = self.sent_power[1] / POWER_LIMIT
        message.lateral = 0.0
        message.metrics_json = message.counters_json = message.process_json = "{}"
        self.report_pub.publish(message)

    # 任务状态变化时在终端提示一次：等任务、开始跟踪、参考结束停船、没有任务时保持初始艏向。
    def _task_changed(self, task):
        if task == self.task:
            return
        self.task = task
        o = self.orders
        if task == "waiting":
            text = "等待航线任务：前端下发 0211 后才开始发舵令和车钟"
        elif task == "tracking":
            text = f"收到航线任务，开始跟踪：期望艏向 {o['heading']:.1f}°，航速 {o['knots']:.1f} 节"
        elif task == "position_hold":
            text = f"0331 定点位控：已到点，保持位置，期望艏向 {o['heading']:.1f}°"
        elif task == "stopped":
            text = f"参考轨迹结束（到达终点或无路可走），停船：纵向推力 0，保持艏向 {o['heading']:.1f}°"
        elif task == "braking":
            text = f"0332 刹停：油门、方位角归零，船速降到 {self.p['brake_stop_knots']:g} 节以下算停住"
        elif task == "idle":
            text = "决策撤销了任务（换新航线前的取消、刹停完成等），油门、方位角归零，等下一条航线"
        else:
            text = f"还没有航线任务，按 {o['knots']:.1f} 节保持艏向 {o['heading']:.1f}°（wait_for_task 为 false）"
        self.get_logger().info(text)

    # 每条参考都记下任务身份（取消确认要对上它）；只跟踪当前任务的普通导航参考，非活动、刹停或已判到达都视为没有参考。
    # 决策撤销任务时马上发零油门并回报，不等下一拍，决策两秒内等不到零输出就判取消失败。
    def _on_reference(self, message):
        was_zero = self.link.zero_output
        change = self.link.observe(message)
        if change is None:
            return
        if change == "task":
            self.goal_tolerance = goal_tolerance(message.parameters_json)
        if self.link.zero_output:
            self.reference = None
            if not was_zero or change == "task":
                self._send_zero("idle")
                self._publish_report()
            return
        if not self.link.navigating or not message.points:
            self.reference = None
            return
        if message.trajectory_frame and message.trajectory_frame != self.map_frame:
            self.get_logger().warning(f"参考轨迹的坐标系是 {message.trajectory_frame}，应为 {self.map_frame}",
                                      throttle_duration_sec=10.0)
            return
        self.reference = [(p.time, p.s, p.x, p.y, p.theta, p.kappa, p.velocity) for p in message.points]
        self.reference_wall = time.monotonic()

    # 航路适配节点发来的 0331 保持目标；空对象表示撤销。
    def _on_position_hold(self, message):
        try:
            target = json.loads(message.data)
            self.hold_target = (float(target["x"]), float(target["y"]), target.get("heading")) if target else None
        except (ValueError, TypeError, KeyError) as error:
            self.get_logger().warning(f"0331 保持目标无效：{error}")
            return
        self.station.reset()

    # 决策状态里的避碰摘要：按机动的开始、回归上报 OSCA 和 OSBHV。
    def _on_navigation_status(self, message):
        try:
            summary = json.loads(message.data).get("avoidance")
        except (ValueError, AttributeError):
            return
        self.avoidance = summary
        self._confirm_safe_distance(summary)
        self._announce(summary)
        self._report_encounters(summary)
        if not self.p["report_avoidance"]:
            return
        own = speed = None
        if self.odom_state is not None:
            own, speed = self.odom_state[:2], self.odom_state[3] * KNOT
        elif self.own is not None:
            own, speed = (self.own["x"], self.own["y"]), self.own["knots"] * KNOT
        for report in self.reporter.update(summary, own, speed or 0.0):
            self._send(report)
            detail = maneuver_text((summary or {}).get("maneuver_detail"))
            self.get_logger().info(f"已上报 {report.text}：{report_text(report.text)}"
                                   + (f"；机动：{detail}" if detail else ""))

    # COLTYP 跟着决策的会遇局面发：出现新的会遇目标或某个目标的局面变了，就发一条列出当前全部会遇目标；
    # 只是会遇解除不发。本拍规划出错（摘要不带会遇记录）或 LaDDS 桥不在时跳过，就绪后再补报。
    def _report_encounters(self, summary):
        if not summary or summary.get("error") or not self._check_link():
            return
        items = coltyp_items(summary.get("encounters"))
        fresh = set(items) - self.encounter_items
        self.encounter_items = set(items)
        if not fresh:
            return
        self._send(protocol.encode_collision_types(items))
        self.get_logger().info("已上报会遇态势 COLTYP " + ", ".join(f"{n}:{k}" for n, k in items)
                               + f"（{encounter_text(items)}；新增或变化：{encounter_text(sorted(fresh))}）")

    # 决策状态里的安全会遇距离与下发值一致时提示一次（决策拒收时会一直对不上，状态里 confirmed 为 false）。
    def _confirm_safe_distance(self, summary):
        distance = (summary or {}).get("safety_distance")
        if self.planning_sda_nm is None or self.sda_confirmed or distance is None:
            return
        if abs(float(distance) - self.planning_sda_nm * NAUTICAL_MILE) < 1.0:
            self.sda_confirmed = True
            self.get_logger().info(f"决策已按 {float(distance):.0f} 米的安全会遇距离规划避碰")

    # 决策的会遇局面（进入、变化、解除）和避碰紧急状态有变化时在终端用中文播报一次；只是提示，不发给平台。
    # 本拍规划出错时避碰摘要不带会遇记录，跳过，免得把还在的会遇播成解除。
    def _announce(self, summary):
        if not summary or summary.get("error"):
            return
        current = {str(e["id"]): e for e in summary.get("encounters") or [] if e.get("id") is not None}
        for target, encounter in current.items():
            previous = self.encounters.get(target)
            if previous is None:
                self.get_logger().info("会遇局面：" + encounter_detail_text(encounter))
            elif (previous.get("situation"), previous.get("role")) != (encounter.get("situation"), encounter.get("role")):
                self.get_logger().info("会遇局面变化：" + encounter_detail_text(encounter))
        for target in sorted(self.encounters.keys() - current.keys()):
            self.get_logger().info(f"会遇解除：{encounter_short_text(self.encounters[target])}（目标已驶过让清或不再跟踪）")
        self.encounters = current
        emergency = bool(summary.get("emergency") or summary.get("takeover_request"))
        if emergency and not self.emergency:
            failures = "；".join(review_failure_text(f) for f in (summary.get("review") or {}).get("failures") or [])
            self.get_logger().error("避碰紧急处置：" + (failures or "找不到满足安全要求的机动") + "，请求人工接管")
        elif self.emergency and not emergency:
            self.get_logger().info("避碰紧急状态解除")
        self.emergency = emergency

    # ---------------- ROS 输出 ----------------

    def _send_static_tf(self):
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = self.map_frame
        transform.child_frame_id = self.odom_frame
        transform.transform.rotation.w = 1.0
        self.static_tf.sendTransform(transform)

    # ccs/status 的内容；终端的中文状态摘要用同一份。
    def _status(self):
        now = time.monotonic()
        reference_age = now - self.reference_wall if self.reference is not None else None
        odom_age = now - self.odom_wall if self.odom_state is not None else None
        avoidance = self.avoidance or {}
        return dict(
            connected=self.connected, own=self.own,
            odom_age=None if odom_age is None else round(odom_age, 2),
            orders=self.orders, reference_age=None if reference_age is None else round(reference_age, 2),
            avoidance=dict(phase=self.reporter.phase, decision=avoidance.get("decision"),
                           maneuver=avoidance.get("maneuver"), targets=avoidance.get("targets"),
                           level=avoidance.get("gb_level"), reports=self.reporter.events[-6:]),
            safe_distance=dict(planning_nm=self.planning_sda_nm, confirmed=self.sda_confirmed),
            sent=dict(sorted(self.sent_counts.items())))

    def _publish_status(self):
        self.status_pub.publish(String(data=json.dumps(self._status())))

    def _log_console_status(self):
        status = dict(self._status(), odom_timeout=self.p["odom_timeout"])
        self.get_logger().info(status_line(status, self.avoidance))


def main(args=None):
    rclpy.init(args=args)
    node = CcsBridgeNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
