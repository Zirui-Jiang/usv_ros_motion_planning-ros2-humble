# 实船 GNSS 定位节点：读双天线接收机串口的 RMC/TRA，发布 odom 与 map→odom→base_link TF，替代仿真里的 fake_localization。
"""ROS 2 node turning the lab boat's dual-antenna GNSS into odometry and TF.

Frames match ``fake_localization``: ``<ns>/map -> <ns>/odom`` is a static
identity and ``<ns>/odom -> <ns>/base_link`` carries the vessel pose; the
odometry twist is expressed in ``<ns>/base_link``. No odometry is published
while the receiver lacks a valid fix or an accepted heading, so navigation
sees a stale state and stops instead of steering on bad data.
"""
import json
import math
import time

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from common.geodesy import GeoReference
from usv_navigation.node_runner import run_node

from .estimator import EstimatorConfig, GnssEstimator
from .nmea import NmeaError, RmcSentence, TraSentence, parse_sentence
from .serial_port import SerialLineReader

PARAMETERS = {
    "port": "/dev/ttyUSB0",
    "baudrate": 115200,
    # NaN（默认）表示以第一个有效定位为地图原点；与 LaDDS 桥联用时必须填成桥配置里的同一个原点。
    "origin_latitude": float("nan"),
    "origin_longitude": float("nan"),
    "antenna_x": 0.0,
    "antenna_y": 0.0,
    "heading_offset_deg": 0.0,
    "heading_qualities": [4],
    "max_age": 1.5,
    "publish_rate": 10.0,
    "publish_tf": True,
    "reconnect_period": 2.0,
    "map_frame": "",
    "odom_frame": "",
    "base_frame": "",
}
READ_PERIOD = 0.02


def _quaternion(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


# 节点本体：串口读取定时器（50 Hz）、odom/TF 发布定时器（publish_rate）、1 Hz 状态话题，均用稳态时钟。
class GnssOdometryNode(Node):
    """Publish odometry and TF from RMC position/velocity and GPTRA heading."""

    def __init__(self, **kwargs):
        super().__init__("gnss_odometry", **kwargs)
        values = {name: self.declare_parameter(name, default).value for name, default in PARAMETERS.items()}
        origin_lat, origin_lon = float(values["origin_latitude"]), float(values["origin_longitude"])
        if math.isnan(origin_lat) != math.isnan(origin_lon):
            raise ValueError("set both origin_latitude and origin_longitude, or neither")
        origin = None if math.isnan(origin_lat) else GeoReference(origin_lat, origin_lon)
        self.estimator = GnssEstimator(EstimatorConfig(
            origin=origin, antenna_x=float(values["antenna_x"]), antenna_y=float(values["antenna_y"]),
            heading_offset_deg=float(values["heading_offset_deg"]),
            heading_qualities=tuple(int(q) for q in values["heading_qualities"]),
            max_age=float(values["max_age"])))
        rate = float(values["publish_rate"])
        if not 1.0 <= rate <= 100.0:
            raise ValueError("publish_rate must lie in [1, 100] Hz")
        self.port, self.baudrate = str(values["port"]), int(values["baudrate"])
        if not self.port:
            raise ValueError("port must name a serial device")
        self.reconnect_period = max(0.2, float(values["reconnect_period"]))
        prefix = self.get_namespace().strip("/")
        prefix = prefix + "/" if prefix else ""
        self.map_frame = values["map_frame"] or prefix + "map"
        self.odom_frame = values["odom_frame"] or prefix + "odom"
        self.base_frame = values["base_frame"] or prefix + "base_link"
        self.publish_tf = bool(values["publish_tf"])

        self.reader = None
        self._next_open = 0.0
        self.counters = {"rmc": 0, "tra": 0, "other": 0, "bad": 0, "published": 0}
        self.last_rmc = self.last_tra = None
        self.available = None
        self.last_error = ""

        self.odom_pub = self.create_publisher(Odometry, "odom", 1)
        self.status_pub = self.create_publisher(String, "gnss/status", 1)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None
        if self.publish_tf and self.map_frame != self.odom_frame:
            static = TransformStamped()
            static.header.stamp = self.get_clock().now().to_msg()
            static.header.frame_id, static.child_frame_id = self.map_frame, self.odom_frame
            static.transform.rotation.w = 1.0
            self.static_broadcaster = StaticTransformBroadcaster(self)
            self.static_broadcaster.sendTransform(static)
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(READ_PERIOD, self._read, clock=steady)
        self.create_timer(1.0 / rate, self._publish, clock=steady)
        self.create_timer(1.0, self._publish_status, clock=steady)
        self.get_logger().info(
            f"gnss_odometry: {self.port} @ {self.baudrate}, odom {self.resolve_topic_name('odom')} "
            f"at {rate:g} Hz, frames {self.map_frame} -> {self.odom_frame} -> {self.base_frame}"
            f"{'' if self.publish_tf else ' (TF off)'}, origin "
            + (f"{origin.latitude:.8f}, {origin.longitude:.8f}" if origin else "= first valid fix")
            + f", antenna ({values['antenna_x']}, {values['antenna_y']}) m, heading offset "
            f"{values['heading_offset_deg']} deg, accepted TRA quality {list(self.estimator.config.heading_qualities)}")

    # 串口未打开时按 reconnect_period 重试；读出的每一行交给 handle_line，读错误时关闭等待重连。
    def _read(self):
        now = time.monotonic()
        if self.reader is None:
            if now < self._next_open:
                return
            self._next_open = now + self.reconnect_period
            try:
                self.reader = SerialLineReader(self.port, self.baudrate)
            except (OSError, ValueError) as error:
                self.last_error = str(error)
                self.get_logger().warning(f"cannot open GNSS port {self.port}: {error}",
                                          throttle_duration_sec=30.0)
                return
            self.last_error = ""
            self.get_logger().info(f"GNSS port {self.port} opened")
        try:
            lines = self.reader.read_lines()
        except OSError as error:
            self.last_error = str(error)
            self.get_logger().error(f"GNSS port {self.port} read failed, reopening: {error}")
            self._close_reader()
            return
        for line in lines:
            self.handle_line(line, now)

    # 解析一行并更新估计器；第一次以定位确定原点时记一条日志。
    def handle_line(self, line, now):
        try:
            sentence = parse_sentence(line)
        except NmeaError as error:
            self.counters["bad"] += 1
            self.get_logger().warning(f"drop NMEA {line[:90]!r}: {error}", throttle_duration_sec=10.0)
            return
        if isinstance(sentence, RmcSentence):
            self.counters["rmc"] += 1
            self.last_rmc = sentence
            had_origin = self.estimator.origin is not None
            self.estimator.update_fix(sentence, now)
            if not had_origin and self.estimator.origin is not None:
                self.get_logger().info(
                    f"map origin set from the first fix: {self.estimator.origin.latitude:.8f}, "
                    f"{self.estimator.origin.longitude:.8f}")
        elif isinstance(sentence, TraSentence):
            self.counters["tra"] += 1
            self.last_tra = sentence
            self.estimator.update_heading(sentence, now)
        else:
            self.counters["other"] += 1

    # 按外推后的当前状态发布 odom 与 odom→base_link；可用性变化时各记一条日志。
    def _publish(self):
        now = time.monotonic()
        estimate = self.estimator.state(now)
        available = estimate is not None
        if available != self.available:
            if available:
                self.get_logger().info("GNSS odometry available")
            else:
                self.get_logger().warning(f"GNSS odometry withheld: {self.estimator.reason(now)}")
            self.available = available
        if estimate is None:
            return
        stamp = self.get_clock().now().to_msg()
        qx, qy, qz, qw = _quaternion(estimate.yaw)
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = stamp, self.odom_frame, self.base_frame
        odom.pose.pose.position.x, odom.pose.pose.position.y = estimate.x, estimate.y
        orientation = odom.pose.pose.orientation
        orientation.x, orientation.y, orientation.z, orientation.w = qx, qy, qz, qw
        odom.twist.twist.linear.x, odom.twist.twist.linear.y = estimate.u, estimate.v
        odom.twist.twist.angular.z = estimate.r
        self.odom_pub.publish(odom)
        self.counters["published"] += 1
        if self.tf_broadcaster is not None:
            transform = TransformStamped()
            transform.header = odom.header
            transform.child_frame_id = self.base_frame
            transform.transform.translation.x, transform.transform.translation.y = estimate.x, estimate.y
            transform.transform.rotation = odom.pose.pose.orientation
            self.tf_broadcaster.sendTransform(transform)

    # 1 Hz 状态：串口、最近一条 RMC/TRA 的原始值、是否在发 odom 及原因，便于现场 ros2 topic echo 排查。
    def status(self):
        now = time.monotonic()
        rmc, tra, origin = self.last_rmc, self.last_tra, self.estimator.origin
        estimate = self.estimator.state(now)
        return {
            "port_open": self.reader is not None, "port_error": self.last_error,
            "odometry": estimate is not None, "reason": "" if estimate else self.estimator.reason(now),
            "rmc_status": rmc.status if rmc else None, "rmc_mode": rmc.mode if rmc else None,
            "latitude": rmc.latitude if rmc else None, "longitude": rmc.longitude if rmc else None,
            "speed_mps": rmc.speed if rmc else None, "course_deg": rmc.course if rmc else None,
            "heading_deg": tra.heading if tra else None, "heading_quality": tra.quality if tra else None,
            "satellites": tra.satellites if tra else None,
            "origin": [origin.latitude, origin.longitude] if origin else None,
            "x": round(estimate.x, 3) if estimate else None, "y": round(estimate.y, 3) if estimate else None,
            "counts": dict(self.counters),
        }

    def _publish_status(self):
        self.status_pub.publish(String(data=json.dumps(self.status(), separators=(",", ":"))))

    def _close_reader(self):
        if self.reader is not None:
            self.reader.close()
            self.reader = None
        self._next_open = time.monotonic() + self.reconnect_period

    def destroy_node(self):
        self._close_reader()
        return super().destroy_node()


# 可执行入口：统一的 ROS 生命周期，SIGTERM 时关闭串口。
def main(args=None):
    run_node(GnssOdometryNode, args)


if __name__ == "__main__":
    main()
