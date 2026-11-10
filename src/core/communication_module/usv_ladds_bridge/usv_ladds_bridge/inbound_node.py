"""LaDDS 接收节点 usv_ladds_rx：订 0211/0331/0332 任务和 0254 完整航路，0411 解成内部 odom，0141 画成障碍栅格。"""

from __future__ import annotations

from dataclasses import asdict
import json
import math
import time
from typing import Any, Callable, Dict, Optional, Sequence

from rclpy.clock import Clock, ClockType
from rclpy.logging import get_logging_directory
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
from .diagnostics import (
    REPORT_PERIOD_SEC,
    ProblemFile,
    ReceiveReport,
    bad_target_text,
    payload_preview,
)
from .ladds_client import LaDDSClient
from .obstacle_grid import ObstacleDisc, parse_obstacle_message, rasterize, target_discs
from .ownship import odometry_from_ownship_payload, parse_ownship_payload
from common.geodesy import GeoReference


_PARAMETER_DEFAULTS: Dict[str, Any] = asdict(BridgeConfig())
# 收到过 0411 后断流多少秒告警（后端按 1 Hz 发）。
OWNSHIP_STALE_SEC = 5.0
# 收包持续失败时（如中继断线）重复提示的间隔，秒。
RECEIVE_FAILURE_LOG_SEC = 30.0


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
        self._receive_failure_logged_at = 0.0
        self._last_dropped_messages = 0
        self._last_dropped_warning = 0
        self._obstacle_target_warnings = 0
        # 收包统计和问题报文记录：解不开、数据不对的包告警，原因和原文写进 ROS 日志目录的问题日志。
        self._problems = ProblemFile(get_logging_directory(), "usv_ladds_rx", self.get_logger().warning)
        self._report = ReceiveReport(self._report_log, self._problems)
        # 最新 0411 船位（地图坐标），作为障碍栅格窗口的中心。
        self._ownship_xy: Optional[tuple[float, float]] = None
        # 最近一包有效 0411 的时刻（单调时钟）与是否已报过断流。
        self._ownship_at: Optional[float] = None
        self._ownship_stale = False
        self._last_obstacle_at: Optional[float] = None
        self._grid_publisher = None
        # 当前任务的禁航区（地图坐标多边形，由航路适配节点发来）、最近一包 0141 的圆、上一张栅格的窗口中心。
        self._keepouts: tuple = ()
        self._keepout_margin = 0.0
        self._last_discs: tuple = ()
        self._grid_anchor: Optional[tuple[float, float]] = None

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
        self._full_route_rx_publisher = self.create_publisher(
            String, "/ladds/full_route_rx", config.queue_depth
        )
        self._bytes_rx_publisher = self.create_publisher(
            UInt8MultiArray, "/ladds/rx_bytes", config.queue_depth
        )
        self._info_rx_publisher = self.create_publisher(
            String, "/ladds/rx_info", config.queue_depth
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
                f"0141 障碍栅格：{config.obstacle_grid_topic}（坐标系 {config.obstacle_grid_frame}），"
                f"分辨率 {config.obstacle_grid_resolution:g} 米，默认半径 {config.obstacle_default_radius:g} 米，"
                f"threatingRadius 倍数 {config.obstacle_radius_scale:g}，"
                + (
                    f"{config.obstacle_timeout_sec:g} 秒没收到 0141 就清空"
                    if config.obstacle_timeout_sec > 0.0
                    else "保持到下一包 0141"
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
        self.create_timer(
            REPORT_PERIOD_SEC,
            lambda: self._report.summary(REPORT_PERIOD_SEC),
            clock=Clock(clock_type=ClockType.STEADY_TIME),
        )

    def _log_start(self, config: BridgeConfig) -> None:
        version = self.client.version if self.client is not None else "未知"
        version = version or "未知"
        if config.backend == "tcp":
            self.get_logger().info(
                f"LaDDS 桥（接收）已启动：已连上 Windows 中继 {config.relay_host}:{config.relay_port}"
                f"（SDK {version}）；航线 {config.receive_topic}，停船 {config.stop_receive_topic or '-'}，"
                f"定点位控 {config.position_hold_receive_topic or '-'}，完整航路 {config.full_route_receive_topic or '-'}，本船 {config.ownship_receive_topic}，"
                f"目标 {config.obstacle_receive_topic}；等第一包 0411 本船数据"
            )
        else:
            self.get_logger().info(
                f"LaDDS 桥（接收）已启动：本机 SDK {version}，数据域 {config.domain_id}，"
                f"航线 {config.receive_topic}，完整航路 {config.full_route_receive_topic or '-'}，"
                f"本船 {config.ownship_receive_topic}，QoS {config.qos}；等第一包 0411 本船数据"
            )
        self.get_logger().info(
            f"每 {REPORT_PERIOD_SEC:g} 秒汇总一次收到的 LaDDS 报文；解不开或数据不对的报文告警，"
            f"原因和原文记入 {self._problems.path or '（没有 ROS 日志目录，只在终端提示）'}（有问题时才创建）"
        )

    # 收包统计的输出：warning 是问题包，info 是正常的周期汇总。
    def _report_log(self, level: str, text: str) -> None:
        logger = self.get_logger()
        (logger.warning if level == "warning" else logger.info)(text)

    def _on_ownship_json(self, message: String) -> None:
        """接收节点订 0411 JSON 后解成决策和适配节点使用的 odom。"""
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
            self._report.problem(
                self.bridge_config.ownship_receive_topic or "0411",
                f"0411 本船数据无效，已丢弃：{exc}",
                text,
            )
            return
        if self._ownship_at is None:
            self.get_logger().info(
                f"收到第一包 0411 本船数据：地图坐标 ({state.x:.1f}, {state.y:.1f}) 米，"
                f"航速 {state.speed_mps:.2f} 米/秒"
            )
        elif self._ownship_stale:
            self.get_logger().info(
                f"0411 本船数据恢复：地图坐标 ({state.x:.1f}, {state.y:.1f}) 米"
            )
        self._ownship_at = time.monotonic()
        self._ownship_stale = False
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
        topic = self.bridge_config.obstacle_receive_topic or "0141"
        try:
            content, wrapped = parse_obstacle_message(text)
        except (AttributeError, TypeError, ValueError, UnicodeError) as exc:
            self._report.problem(topic, f"0141 目标数据无效，已丢弃：{exc}", text)
            return
        bad_target = bad_target_text(content)
        if bad_target:
            self._report.problem(topic, f"0141 有目标经纬度无效，这些目标被跳过：{bad_target}", text)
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
        discs, _ = target_discs(
            content,
            self._origin,
            default_radius=config.obstacle_default_radius,
            radius_scale=config.obstacle_radius_scale,
        )
        dropped = self._publish_obstacle_grid(discs)
        self._last_obstacle_at = time.monotonic()
        if dropped:
            self._obstacle_target_warnings += 1
            if _should_log_count(self._obstacle_target_warnings):
                self.get_logger().warning(
                    f"0141 有 {dropped} 个目标在 {config.obstacle_grid_max_size:g} 米窗口外，没画进障碍栅格"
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

    # 有禁航区时，船位离上一张栅格的中心超过四分之一窗口就重画，免得 0141 不来时禁航区停在旧窗口里。
    def _refresh_keepout_window(self) -> None:
        if not self._keepouts or self._grid_publisher is None or self._ownship_xy is None:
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
        self.get_logger().warning(f"{timeout:g} 秒没收到 0141，已清空障碍栅格")

    # 收到过 0411 后断流超过 OWNSHIP_STALE_SEC 秒告警一次，恢复时由 _publish_odometry 提示。
    def _check_ownship_stale(self) -> None:
        last = self._ownship_at
        if last is None or self._ownship_stale or time.monotonic() - last <= OWNSHIP_STALE_SEC:
            return
        self._ownship_stale = True
        self.get_logger().warning(
            f"已 {OWNSHIP_STALE_SEC:g} 秒没收到 0411 本船数据：导航用的船位停在上一包，"
            "查后端是否还在发、Windows 中继是否还连着"
        )

    def _poll_received(self) -> None:
        client = self.client
        if client is None:
            return
        config = self.bridge_config
        self._check_ownship_stale()
        try:
            packets = drain_received(client, self._receive_limit)
        except Exception as exc:
            # 连接断了会每个轮询周期都失败：第一次立刻提示，之后按时间限流。
            self._receive_failures += 1
            now = time.monotonic()
            if (self._receive_failures == 1
                    or now - self._receive_failure_logged_at >= RECEIVE_FAILURE_LOG_SEC):
                self._receive_failure_logged_at = now
                hint = (
                    "；与 Windows 中继的连接断开后本桥不会自动重连：确认中继在运行后重启导航栈（如 start_ccs.bash）"
                    if config.backend == "tcp" else ""
                )
                self.get_logger().error(
                    f"从 LaDDS 收包失败（累计 {self._receive_failures} 次，"
                    f"之后每 {RECEIVE_FAILURE_LOG_SEC:g} 秒提示一次）：{_short_error(exc)}{hint}"
                )
            return
        finally:
            self._report_dropped_messages(client)

        for packet in packets:
            self._report.received(packet.topic)
            bytes_message = UInt8MultiArray()
            bytes_message.data = list(packet.payload)
            self._bytes_rx_publisher.publish(bytes_message)

            info_message = String()
            info_message.data = packet_info_json(packet)
            self._info_rx_publisher.publish(info_message)

            # 0332 紧急停船不看内容：哪怕空包或解不开，收到就刹停。
            if config.stop_receive_topic and packet.topic == config.stop_receive_topic:
                self._log_task_packet(packet, "紧急停船")
                self._stop_rx_publisher.publish(String(data="{}"))
                continue

            decoded = decode_utf8(packet.payload)
            if decoded is None:
                self._report.problem(
                    packet.topic,
                    f"收到的 LaDDS {packet.topic} 报文不是 UTF-8 文本，只发到 /ladds/rx_bytes",
                    packet.payload,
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
                config.full_route_receive_topic,
                position_hold_topic=config.position_hold_receive_topic,
            )
            if channel == "position_hold":
                self._log_task_packet(packet, "定点位控")
                self._position_hold_rx_publisher.publish(text_message)
            elif channel == "full_route":
                self._log_task_packet(packet, "完整航路")
                self._full_route_rx_publisher.publish(text_message)
            elif channel == "route":
                self._log_task_packet(packet, "航线任务")
                self._text_rx_publisher.publish(text_message)
            elif channel == "ownship":
                self._publish_odometry(decoded, use_cached_header=False)
            elif channel == "obstacle":
                self._publish_targets(decoded)
            else:
                self._report.problem(
                    packet.topic, f"收到没有配置的 LaDDS 主题 {packet.topic!r}，忽略", packet.payload
                )

    # 任务类报文（航线、停船、完整航路）很少，每包记一行（带原文），便于对照后端是否发到了。
    def _log_task_packet(self, packet: Any, kind: str) -> None:
        self.get_logger().info(
            f"收到 {packet.topic} {kind}（{len(packet.payload)} 字节），交给航路适配节点："
            f"{payload_preview(packet.payload)}"
        )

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
                f"LaDDS 接收队列满，又丢了 {increase} 包，累计丢 {dropped} 包"
            )
            self._last_dropped_warning = dropped

    def close(self) -> None:
        """Release the native transport handle; safe to call more than once."""
        self._problems.close()
        client, self.client = self.client, None
        if client is None:
            return
        try:
            client.close()
        except Exception as exc:
            self.get_logger().error(f"关闭 LaDDS 连接失败：{_short_error(exc)}")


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
        receive_topic=config.receive_topic,
        stop_receive_topic=config.stop_receive_topic,
        position_hold_receive_topic=config.position_hold_receive_topic,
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
