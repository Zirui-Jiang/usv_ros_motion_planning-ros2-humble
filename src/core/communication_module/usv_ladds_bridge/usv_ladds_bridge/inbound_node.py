"""LaDDS 接收节点 usv_ladds_rx：订 0211/0331/0332/0212/0221 任务、0235/0014/0093 命令和 0254 完整航路，
0411 解成内部 odom，0141 画成障碍栅格；0153 物标（浮标、禁航区）记在本节点、画进同一张栅格，查询时回 0154。"""

from __future__ import annotations

from dataclasses import asdict
import json
import math
import time
from typing import Any, Callable, Dict, Optional, Sequence

from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid, Odometry
from std_msgs.msg import String, UInt8MultiArray

from .config import (
    BridgeConfig,
    HeaderCache,
    decode_utf8,
    drain_received,
    packet_info_json,
    receive_channel,
    split_topics,
)
from .envelope import SEND_PLATFORM
from .ladds_client import LaDDSClient
from .marker_task import (ADD, DELETE, MARKER_TYPE_NAMES, MarkerBook, describe_marker, make_marker_list,
                          parse_marker_command)
from .obstacle_grid import ObstacleDisc, parse_obstacle_message, rasterize, target_discs
from .ownship import odometry_from_ownship_payload, parse_ownship_payload
from common.geodesy import GeoReference


_PARAMETER_DEFAULTS: Dict[str, Any] = asdict(BridgeConfig())


class LaDDSInboundNode(Node):
    """Subscribe to inbound LaDDS topics and republish ROS messages for the stack."""

    def __init__(
        self,
        *,
        native_client_factory: Callable[..., Any] = LaDDSClient,
        tcp_client_factory: Optional[Callable[..., Any]] = None,
        header_cache: Optional[HeaderCache] = None,
    ) -> None:
        super().__init__("usv_ladds_rx")
        self.client: Optional[Any] = None
        self.header_cache = header_cache or HeaderCache()
        self._receive_failures = 0
        self._utf8_decode_failures = 0
        self._last_dropped_messages = 0
        self._last_dropped_warning = 0
        self._ownship_decode_failures = 0
        self._obstacle_decode_failures = 0
        self._obstacle_target_warnings = 0
        # 最新 0411 船位（地图坐标），作为障碍栅格窗口的中心。
        self._ownship_xy: Optional[tuple[float, float]] = None
        self._last_obstacle_at: Optional[float] = None
        self._grid_publisher = None
        # 当前任务的禁航区（地图坐标多边形，由航路适配节点发来）、最近一包 0141 的圆、上一张栅格的窗口中心。
        self._keepouts: tuple = ()
        self._keepout_margin = 0.0
        self._last_discs: tuple = ()
        self._grid_anchor: Optional[tuple[float, float]] = None
        # 0153 添加的物标（浮标、禁航区）：与任务无关，一直画在栅格里，直到 0153 删除或本节点重启；0154 的回复经通用发送通道发出。
        self._markers = MarkerBook()
        self._topic_tx_publisher = None

        try:
            self.bridge_config = self._read_config()
            config = self.bridge_config
            self._origin = GeoReference(
                config.origin_latitude,
                config.origin_longitude,
                config.origin_altitude,
            )
            self.client = _create_client(
                config,
                native_client_factory=native_client_factory,
                tcp_client_factory=tcp_client_factory,
            )
            self.client.start()
            self._setup_io(config)
            self._log_start(config)
        except Exception:
            self.close()
            self.destroy_node()
            raise

    def _read_config(self) -> BridgeConfig:
        from rcl_interfaces.msg import ParameterDescriptor

        values: Dict[str, Any] = {}
        for name, default in _PARAMETER_DEFAULTS.items():
            descriptor = ParameterDescriptor(
                description="Static LaDDS bridge setting; restart the node to change it.",
                read_only=True,
            )
            values[name] = self.declare_parameter(
                name, default, descriptor=descriptor
            ).value
        return BridgeConfig.from_mapping(values)

    def _setup_io(self, config: BridgeConfig) -> None:
        self._text_rx_publisher = self.create_publisher(
            String, "/ladds/rx", config.queue_depth
        )
        self._stop_rx_publisher = self.create_publisher(
            String, "/ladds/stop_rx", config.queue_depth
        )
        self._position_hold_rx_publisher = self.create_publisher(
            String, "/ladds/position_hold_rx", config.queue_depth
        )
        self._terminate_rx_publisher = self.create_publisher(
            String, "/ladds/terminate_rx", config.queue_depth
        )
        self._track_rx_publisher = self.create_publisher(
            String, "/ladds/track_rx", config.queue_depth
        )
        self._permission_rx_publisher = self.create_publisher(
            String, "/ladds/permission_rx", config.queue_depth
        )
        self._param_rx_publisher = self.create_publisher(
            String, "/ladds/param_rx", config.queue_depth
        )
        self._berth_rx_publisher = self.create_publisher(
            String, "/ladds/berth_rx", config.queue_depth
        )
        self._full_route_rx_publisher = self.create_publisher(
            String, "/ladds/full_route_rx", config.queue_depth
        )
        self._bytes_rx_publisher = self.create_publisher(
            UInt8MultiArray, "/ladds/rx_bytes", config.queue_depth
        )
        self._info_rx_publisher = self.create_publisher(
            String, "/ladds/rx_info", config.queue_depth
        )
        if config.marker_receive_topic:
            # 0154 交给 usv_ladds_tx 的通用发送通道，由它补 head 后发出。
            self._topic_tx_publisher = self.create_publisher(
                String, "/ladds/topic_tx", config.queue_depth
            )
            self.get_logger().info(
                f"{config.marker_receive_topic} markers: buoys drawn at threatingRadius, keep-out areas "
                f"expanded by {config.marker_keepout_margin:g} m"
                + ("" if config.obstacle_grid_topic else " (no obstacle grid configured; markers are only recorded)")
                + f"; queries answered on {config.marker_reply_topic}"
            )
        odom_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._odom_publisher = None
        if config.ownship_output_topic:
            self._odom_publisher = self.create_publisher(
                Odometry, config.ownship_output_topic, odom_qos
            )
        self._targets_publisher = None
        if config.obstacle_output_topic:
            self._targets_publisher = self.create_publisher(
                String, config.obstacle_output_topic, config.queue_depth
            )
        if config.obstacle_grid_topic:
            # 与 costmap 静态层的 map_subscribe_transient_local 对应，后启动的订阅者也能拿到最新一张。
            grid_qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self._grid_publisher = self.create_publisher(
                OccupancyGrid, config.obstacle_grid_topic, grid_qos
            )
            # Give the static layer a valid empty map before the first 0141.
            self._publish_obstacle_grid(())
            # 禁航区：锁存，航路适配节点先起来也能收到。
            self.create_subscription(String, "/ladds/keepout", self._on_keepouts, grid_qos)
            if config.obstacle_timeout_sec > 0.0:
                self.create_timer(
                    min(0.5, config.obstacle_timeout_sec / 2.0),
                    self._expire_obstacles,
                    clock=Clock(clock_type=ClockType.STEADY_TIME),
                )
            self.get_logger().info(
                f"0141 obstacle grid: {config.obstacle_grid_topic} in "
                f"{config.obstacle_grid_frame}, resolution {config.obstacle_grid_resolution:g} m, "
                f"default radius {config.obstacle_default_radius:g} m, "
                f"threatingRadius scale {config.obstacle_radius_scale:g}, "
                + (
                    f"cleared after {config.obstacle_timeout_sec:g} s without 0141"
                    if config.obstacle_timeout_sec > 0.0
                    else "kept until the next 0141"
                )
            )
        if config.ownship_json_topic:
            self.create_subscription(
                String,
                config.ownship_json_topic,
                self._on_ownship_json,
                config.queue_depth,
            )
        if config.obstacle_json_topic:
            self.create_subscription(
                String,
                config.obstacle_json_topic,
                self._on_obstacle_json,
                config.queue_depth,
            )
        self._receive_limit = config.queue_depth
        self._poll_timer = self.create_timer(
            config.poll_interval_sec, self._poll_received
        )

    def _log_start(self, config: BridgeConfig) -> None:
        version = self.client.version if self.client is not None else "unknown"
        version = version or "unknown"
        if config.backend == "tcp":
            self.get_logger().info(
                "LaDDS bridge started "
                f"(rx; TCP relay {config.relay_host}:{config.relay_port}, "
                f"version {version}); subscribe 0211/0331/0332/0212/0411/0141, "
                f"full route {config.full_route_receive_topic or '-'}"
            )
        else:
            self.get_logger().info(
                f"LaDDS bridge started (rx; native SDK {version}, "
                f"domain {config.domain_id}, receive {config.receive_topic}, "
                f"berth {config.berth_receive_topic or '-'}, "
                f"full route {config.full_route_receive_topic or '-'}, "
                f"ownship {config.ownship_receive_topic}, QoS {config.qos})"
            )

    def _on_ownship_json(self, message: String) -> None:
        """接收节点订 0411 JSON 后解成决策/航控使用的 odom。"""
        self._publish_odometry(message.data, use_cached_header=True)

    def _on_obstacle_json(self, message: String) -> None:
        self._publish_targets(message.data)

    def _publish_odometry(self, text: str, *, use_cached_header: bool) -> None:
        publisher = self._odom_publisher
        if publisher is None:
            return
        try:
            payload = parse_ownship_payload(text)
            state = odometry_from_ownship_payload(payload, self._origin)
        except (AttributeError, TypeError, ValueError, ArithmeticError, KeyError) as exc:
            self._ownship_decode_failures += 1
            if _should_log_count(self._ownship_decode_failures):
                self.get_logger().warning(
                    f"drop invalid 0411 for odometry: {exc}"
                )
            return
        self._ownship_xy = (state.x, state.y)
        self._refresh_keepout_window()
        message = Odometry()
        cached = self.header_cache.load() if use_cached_header else None
        if cached is not None:
            message.header.stamp, message.header.frame_id, message.child_frame_id = cached
        else:
            message.header.stamp = self.get_clock().now().to_msg()
            message.header.frame_id = self.bridge_config.ownship_frame_id
            message.child_frame_id = self.bridge_config.ownship_child_frame_id
        message.pose.pose.position.x = state.x
        message.pose.pose.position.y = state.y
        message.pose.pose.orientation.x = state.qx
        message.pose.pose.orientation.y = state.qy
        message.pose.pose.orientation.z = state.qz
        message.pose.pose.orientation.w = state.qw
        message.twist.twist.linear.x = state.speed_mps
        message.twist.twist.linear.y = 0.0
        message.twist.twist.angular.z = state.angular_z
        publisher.publish(message)

    # 0141 剥外壳后转发业务对象，并按解 0411 的同一个原点画成障碍栅格；坏包不改动已发布的栅格。
    def _publish_targets(self, text: str) -> None:
        if self._targets_publisher is None and self._grid_publisher is None:
            return
        try:
            content, wrapped = parse_obstacle_message(text)
        except (AttributeError, TypeError, ValueError, UnicodeError) as exc:
            self._obstacle_decode_failures += 1
            if _should_log_count(self._obstacle_decode_failures):
                self.get_logger().warning(f"drop invalid 0141 JSON: {exc}")
            return
        if self._targets_publisher is not None:
            message = String()
            # Bare input is forwarded unchanged; wrapped input exposes only content.
            message.data = (
                json.dumps(content, ensure_ascii=False, separators=(",", ":"))
                if wrapped
                else text
            )
            self._targets_publisher.publish(message)
        if self._grid_publisher is None:
            return
        config = self.bridge_config
        discs, skipped = target_discs(
            content,
            self._origin,
            default_radius=config.obstacle_default_radius,
            radius_scale=config.obstacle_radius_scale,
        )
        dropped = self._publish_obstacle_grid(discs)
        self._last_obstacle_at = time.monotonic()
        if skipped or dropped:
            self._obstacle_target_warnings += 1
            if _should_log_count(self._obstacle_target_warnings):
                self.get_logger().warning(
                    f"0141 targets not drawn: {skipped} without valid latitude/longitude, "
                    f"{dropped} outside the {config.obstacle_grid_max_size:g} m grid window"
                )

    # 生成一张完整的障碍栅格并替换上一张；返回因超出窗口没有画出的目标数。
    def _publish_obstacle_grid(self, discs: Sequence[ObstacleDisc]) -> int:
        config = self.bridge_config
        self._last_discs = tuple(discs)
        self._grid_anchor = self._ownship_xy
        grid = rasterize(
            discs,
            resolution=config.obstacle_grid_resolution,
            max_size=config.obstacle_grid_max_size,
            anchor=self._ownship_xy,
            keepouts=self._keepouts,
            keepout_margin=self._keepout_margin,
            marker_discs=self._markers.discs(config.obstacle_default_radius),
            marker_keepouts=self._markers.polygons(),
            marker_margin=config.marker_keepout_margin,
        )
        message = OccupancyGrid()
        stamp = self.get_clock().now().to_msg()
        message.header.stamp = stamp
        message.header.frame_id = config.obstacle_grid_frame
        message.info.map_load_time = stamp
        message.info.resolution = float(grid.resolution)
        message.info.width = grid.width
        message.info.height = grid.height
        message.info.origin.position.x = float(grid.origin_x)
        message.info.origin.position.y = float(grid.origin_y)
        message.info.origin.orientation.w = 1.0
        message.data = grid.data
        self._grid_publisher.publish(message)
        return grid.dropped

    # 超时仍没有新的 0141 时发一张空栅格；只清一次，等下一包到来再重新计时。
    # 航路适配节点发来的禁航区 {"polygons": [[[x, y], ...], ...], "margin": 外扩米数}；空列表为撤销。马上重画一张栅格。
    def _on_keepouts(self, message: String) -> None:
        try:
            body = json.loads(message.data)
            keepouts = tuple(tuple((float(x), float(y)) for x, y in polygon) for polygon in body["polygons"])
            margin = float(body.get("margin", 0.0))
            if not math.isfinite(margin) or margin < 0.0:
                raise ValueError("margin must be a non-negative number")
        except (ValueError, TypeError, KeyError) as exc:
            self.get_logger().warning(f"禁航区报文无效，没画进障碍栅格：{exc}")
            return
        if keepouts != self._keepouts:
            self.get_logger().info(f"障碍栅格里的禁航区更新为 {len(keepouts)} 个")
        self._keepouts, self._keepout_margin = keepouts, margin
        if self._grid_publisher is not None:
            self._publish_obstacle_grid(self._last_discs)

    # 有禁航区或 0153 物标时，船位离上一张栅格的中心超过四分之一窗口就重画，免得 0141 不来时它们停在旧窗口里。
    def _refresh_keepout_window(self) -> None:
        if (not self._keepouts and not len(self._markers)) or self._grid_publisher is None or self._ownship_xy is None:
            return
        anchor = self._grid_anchor
        quarter = self.bridge_config.obstacle_grid_max_size / 4.0
        if anchor is None or math.hypot(self._ownship_xy[0] - anchor[0], self._ownship_xy[1] - anchor[1]) > quarter:
            self._publish_obstacle_grid(self._last_discs)

    def _expire_obstacles(self) -> None:
        last = self._last_obstacle_at
        timeout = self.bridge_config.obstacle_timeout_sec
        if last is None or time.monotonic() - last <= timeout:
            return
        self._last_obstacle_at = None
        self._publish_obstacle_grid(())
        self.get_logger().warning(f"no 0141 for {timeout:g} s; obstacle grid cleared")

    def _poll_received(self) -> None:
        client = self.client
        if client is None:
            return
        config = self.bridge_config
        try:
            packets = drain_received(client, self._receive_limit)
        except Exception as exc:
            self._receive_failures += 1
            if _should_log_count(self._receive_failures):
                self.get_logger().error(
                    "LaDDS receive failed "
                    f"(failure {self._receive_failures}): {_short_error(exc)}"
                )
            return
        finally:
            self._report_dropped_messages(client)

        # 前端一次下发若干条 0153：这一批收完再重画一次栅格。
        markers_changed = False
        for packet in packets:
            bytes_message = UInt8MultiArray()
            bytes_message.data = list(packet.payload)
            self._bytes_rx_publisher.publish(bytes_message)

            info_message = String()
            info_message.data = packet_info_json(packet)
            self._info_rx_publisher.publish(info_message)

            # 0332 紧急停船不看内容：哪怕空包或解不开，收到就刹停。
            if config.stop_receive_topic and packet.topic == config.stop_receive_topic:
                self.get_logger().warning(f"收到 {packet.topic} 紧急停船，交给航路适配节点刹停")
                self._stop_rx_publisher.publish(String(data="{}"))
                continue

            decoded = decode_utf8(packet.payload)
            if decoded is None:
                self._utf8_decode_failures += 1
                if _should_log_count(self._utf8_decode_failures):
                    self.get_logger().warning(
                        "LaDDS packet is not valid UTF-8; published on /ladds/rx_bytes only "
                        f"(decode failure {self._utf8_decode_failures})"
                    )
                continue

            text_message = String()
            text_message.data = decoded
            channel = receive_channel(
                packet.topic,
                config.receive_topic,
                config.stop_receive_topic,
                config.ownship_receive_topic,
                config.obstacle_receive_topic,
                config.berth_receive_topic,
                config.full_route_receive_topic,
                position_hold_topic=config.position_hold_receive_topic,
                terminate_topic=config.terminate_receive_topic,
                track_topic=config.track_receive_topic,
                permission_topic=config.permission_receive_topic,
                param_topic=config.param_receive_topic,
                marker_topic=config.marker_receive_topic,
            )
            if channel == "marker":
                markers_changed = self._on_marker(decoded) or markers_changed
            elif channel == "permission":
                self.get_logger().info(f"收到 {packet.topic} 推进设备权限切换，交给航路适配节点")
                self._permission_rx_publisher.publish(text_message)
            elif channel == "param":
                # 0093 的应答也发在这个主题上，收到自己发的应答由航路适配节点认出来丢掉；这里不逐包打日志。
                self._param_rx_publisher.publish(text_message)
            elif channel == "position_hold":
                self.get_logger().info(f"收到 {packet.topic} 定点位控，交给航路适配节点")
                self._position_hold_rx_publisher.publish(text_message)
            elif channel == "terminate":
                self.get_logger().info(f"收到 {packet.topic} 任务终止/继续，交给航路适配节点")
                self._terminate_rx_publisher.publish(text_message)
            elif channel == "track":
                self.get_logger().info(f"收到 {packet.topic} 目标跟踪，交给航路适配节点")
                self._track_rx_publisher.publish(text_message)
            elif channel == "berth":
                self._berth_rx_publisher.publish(text_message)
            elif channel == "full_route":
                self._full_route_rx_publisher.publish(text_message)
            elif channel == "route":
                self._text_rx_publisher.publish(text_message)
            elif channel == "ownship":
                self._publish_odometry(decoded, use_cached_header=False)
            elif channel == "obstacle":
                self._publish_targets(decoded)
            else:
                self.get_logger().warning(
                    f"Ignoring unconfigured DDS text topic: {packet.topic!r}"
                )
        if markers_changed and self._grid_publisher is not None:
            self._publish_obstacle_grid(self._last_discs)

    # 一条 0153：添加、删除改物标表（返回 True，调用方重画栅格）；查询立刻回一条 0154。坏包只记日志，物标表不变。
    def _on_marker(self, text: str) -> bool:
        config = self.bridge_config
        topic = config.marker_receive_topic
        try:
            command = parse_marker_command(text, self._origin)
        except (ValueError, TypeError, ArithmeticError) as exc:
            self.get_logger().warning(f"{topic} 物标指令无效，已丢弃：{_short_error(exc)}")
            return False
        for note in command.warnings:
            self.get_logger().warning(f"{topic}：{note}")
        markers = self._markers
        if command.command == ADD:
            marker = command.marker
            replaced = markers.add(marker)
            self.get_logger().info(
                f"{topic} {'覆盖' if replaced else '添加'}物标 markId {marker.mark_id}"
                f"（{describe_marker(marker, config.obstacle_default_radius)}），现有 {len(markers)} 个物标"
            )
            return True
        if command.command == DELETE:
            if markers.delete(command.delete_id):
                self.get_logger().info(f"{topic} 删除物标 markId {command.delete_id}，现有 {len(markers)} 个物标")
                return True
            self.get_logger().warning(
                f"{topic} 删除物标 markId {command.delete_id}：没有这个物标（现有 {len(markers)} 个），不做改动"
            )
            return False
        found = markers.query(command.search_type)
        platform = SEND_PLATFORM if command.platform is None else command.platform
        reply = make_marker_list(platform, found)
        self._topic_tx_publisher.publish(String(data=json.dumps(
            {"topic": config.marker_reply_topic, "content": reply}, ensure_ascii=False)))
        self.get_logger().info(
            f"{topic} 查询物标（{MARKER_TYPE_NAMES[command.search_type]}），"
            f"回 {config.marker_reply_topic}：{len(found)} 个"
        )
        return False

    def _report_dropped_messages(self, client: Any) -> None:
        try:
            dropped = int(client.dropped_messages)
        except Exception:
            return
        if dropped <= self._last_dropped_messages:
            return

        self._last_dropped_messages = dropped
        if self._last_dropped_warning == 0 or dropped - self._last_dropped_warning >= 100:
            increase = dropped - self._last_dropped_warning
            self.get_logger().warning(
                f"LaDDS receive queue dropped {increase} additional message(s); "
                f"total dropped: {dropped}"
            )
            self._last_dropped_warning = dropped

    def close(self) -> None:
        """Release the native transport handle; safe to call more than once."""
        client, self.client = self.client, None
        if client is None:
            return
        try:
            client.close()
        except Exception as exc:
            self.get_logger().error(f"LaDDS close failed: {_short_error(exc)}")


def _create_client(
    config: BridgeConfig,
    *,
    native_client_factory: Callable[..., Any],
    tcp_client_factory: Optional[Callable[..., Any]],
) -> Any:
    if config.backend == "tcp":
        if tcp_client_factory is None:
            from .tcp_client import TcpRelayClient

            tcp_client_factory = TcpRelayClient
        return tcp_client_factory(
            host=config.relay_host,
            port=config.relay_port,
            timeout=config.relay_timeout,
            max_payload_bytes=config.max_payload_bytes,
            queue_depth=config.queue_depth,
        )
    return native_client_factory(
        library_path=config.library_path,
        domain_id=config.domain_id,
        bind_ip=config.bind_ip,
        ttl=config.ttl,
        qos=config.qos,
        send_topic=config.send_topic,
        ownship_send_topic=config.ownship_send_topic,
        obstacle_send_topic=config.obstacle_send_topic,
        status_send_topic=config.status_send_topic,
        progress_send_topic=config.progress_send_topic,
        thrust_send_topic=config.thrust_send_topic,
        receive_topic=config.receive_topic,
        stop_receive_topic=config.stop_receive_topic,
        position_hold_receive_topic=config.position_hold_receive_topic,
        terminate_receive_topic=config.terminate_receive_topic,
        track_receive_topic=config.track_receive_topic,
        permission_receive_topic=config.permission_receive_topic,
        param_receive_topic=config.param_receive_topic,
        marker_receive_topic=config.marker_receive_topic,
        berth_receive_topic=config.berth_receive_topic,
        ownship_receive_topic=config.ownship_receive_topic,
        obstacle_receive_topic=config.obstacle_receive_topic,
        full_route_receive_topic=config.full_route_receive_topic,
        segment_send_topic=config.segment_send_topic,
        extra_send_topics=split_topics(config.extra_send_topics),
        src=config.src,
        dst=config.dst,
        max_payload_bytes=config.max_payload_bytes,
        queue_depth=config.queue_depth,
        encryption=config.encryption,
    )


def _should_log_count(count: int) -> bool:
    return count == 1 or count % 100 == 0


def _short_error(error: Exception, limit: int = 300) -> str:
    text = str(error).replace("\r", " ").replace("\n", " ")
    return text if len(text) <= limit else f"{text[:limit]}..."
