"""LaDDS 发布节点 usv_ladds_tx：发 0051 模块状态、0052/0053 任务回报、0255 航段回执（补 head）；配置了输入话题时把 odom、障碍 JSON 编成 0411、0141 发出。"""

from __future__ import annotations

import json
import time
from typing import Any, Optional

from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from std_msgs.msg import String, UInt8MultiArray
from usv_navigation_interfaces.msg import ModuleHeartbeat

from .config import BridgeConfig, HeaderCache, split_topics, validate_obstacle_payload
from .envelope import ENVELOPE_TOPICS, prepare_outbound_payload
from .module_status import STATUS_CHECK_PERIOD, ModuleStatusTracker
from .ownship import ownship_payload_from_odometry
from common.geodesy import GeoReference


class LaDDSOutboundNode(Node):
    """Encode ROS inputs to LaDDS 0411/0141/0051/0052/0053/0255."""

    def __init__(
        self,
        config: BridgeConfig,
        client: Any,
        header_cache: HeaderCache,
    ) -> None:
        super().__init__("usv_ladds_tx", use_global_arguments=False)
        self._config = config
        self._client = client
        self._header_cache = header_cache
        self._send_failures = 0
        self._last_send_error = ""
        self._package_seq = 1
        self._envelope_topics = ENVELOPE_TOPICS
        self._module_status = ModuleStatusTracker()
        self._origin = GeoReference(
            config.origin_latitude,
            config.origin_longitude,
            config.origin_altitude,
        )
        self._ownship_json_publisher = None
        if config.ownship_json_topic:
            self._ownship_json_publisher = self.create_publisher(
                String, config.ownship_json_topic, config.queue_depth
            )
        self._obstacle_json_publisher = None
        if config.obstacle_json_topic:
            self._obstacle_json_publisher = self.create_publisher(
                String, config.obstacle_json_topic, config.queue_depth
            )
        self.create_subscription(
            String, "/ladds/tx", self._on_text_tx, config.queue_depth
        )
        self.create_subscription(
            UInt8MultiArray,
            "/ladds/tx_bytes",
            self._on_bytes_tx,
            config.queue_depth,
        )
        self.create_subscription(
            String, "/ladds/progress_tx", self._on_progress_tx, config.queue_depth
        )
        if config.segment_send_topic:
            self._setup_segment(config)
        self._extra_topics = frozenset(split_topics(config.extra_send_topics))
        if self._extra_topics:
            self._setup_topic_channel(config)
        if config.ownship_input_topic:
            self.create_subscription(
                Odometry,
                config.ownship_input_topic,
                self._on_ownship,
                config.queue_depth,
            )
        if config.obstacle_input_topic:
            self.create_subscription(
                String,
                config.obstacle_input_topic,
                self._on_obstacle,
                config.queue_depth,
            )
        self.create_subscription(
            ModuleHeartbeat,
            config.heartbeat_input_topic,
            self._on_module_heartbeat,
            config.queue_depth,
        )
        self.create_timer(
            STATUS_CHECK_PERIOD,
            self._publish_due_module_status,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
        )
        self.get_logger().info(
            "LaDDS 桥（发送）已启动："
            f"0411 本船{'取自 ' + config.ownship_input_topic if config.ownship_input_topic else '不发'}，"
            f"0141 目标{'取自 ' + config.obstacle_input_topic if config.obstacle_input_topic else '不发'}，"
            f"0051 模块状态取自 {config.heartbeat_input_topic}，"
            f"{config.progress_send_topic} 航线进度取自 /ladds/progress_tx，"
            + (f"{config.segment_send_topic} 航段回执取自 /ladds/segment_tx"
               if config.segment_send_topic else "不回航段")
            + (f"，{config.extra_send_topics} 取自 /ladds/topic_tx、/ladds/latest_tx"
               if self._extra_topics else "")
        )

    # 0255 回执主题启用时：订阅航路适配节点给出的裸 JSON，发送前补 head。
    # 中继没登记该主题时只告警，不影响 0411 等其它主题；收到 0254 时 0255 会发送失败。
    def _setup_segment(self, config: BridgeConfig) -> None:
        registered = getattr(self._client, "send_topics", None)
        if registered is not None and config.segment_send_topic not in registered:
            self.get_logger().error(
                f"Windows 中继没有登记航段回执主题 {config.segment_send_topic}"
                f"（已登记：{', '.join(registered) or '-'}），收到 0254 时 0255 发不出去；"
                f"请用 -SegmentSendTopic '{config.segment_send_topic}' 重启中继"
            )
        self._envelope_topics = self._envelope_topics | {config.segment_send_topic}
        self.create_subscription(
            String, "/ladds/segment_tx", self._on_segment_tx, config.queue_depth
        )

    # 通用发送通道：其他节点发 JSON {"topic": LaDDS 主题, "content": 业务对象}，这里补 head 后发到该主题。
    # /ladds/topic_tx 按序发（一条都不能丢的报文）；/ladds/latest_tx 只留最新一条（油门指令）：中继卡住时积压的旧指令
    # 不能在恢复后再发出去。
    def _setup_topic_channel(self, config: BridgeConfig) -> None:
        self._envelope_topics = self._envelope_topics | self._extra_topics
        registered = getattr(self._client, "send_topics", None)
        missing = sorted(self._extra_topics - set(registered)) if registered is not None else []
        if missing:
            self.get_logger().error(
                f"Windows 中继没有登记发送主题 {', '.join(missing)}"
                f"（已登记：{', '.join(registered) or '-'}），这些报文发不出去；"
                f"请用 -ExtraSendTopics '{config.extra_send_topics}' 重启中继"
            )
        self.create_subscription(String, "/ladds/topic_tx", self._on_topic_tx, config.queue_depth)
        latest_only = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE
        )
        self.create_subscription(String, "/ladds/latest_tx", self._on_topic_tx, latest_only)

    def _on_topic_tx(self, message: String) -> None:
        try:
            request = json.loads(message.data)
            topic, content = request["topic"], request["content"]
            if topic not in self._extra_topics:
                raise ValueError(f"主题 {topic} 不在 extra_send_topics 里")
            if type(content) is not dict:
                raise ValueError("content 必须是对象")
        except (TypeError, ValueError, KeyError) as exc:
            self.get_logger().warning(f"/ladds/topic_tx 的报文无效，没发出去：{_short_error(exc)}")
            return
        self._send_payload(
            json.dumps(content, ensure_ascii=False, separators=(",", ":")).encode("utf-8"),
            source_topic="/ladds/topic_tx",
            transport_topic=topic,
        )

    def _on_text_tx(self, message: String) -> None:
        self._send_payload(message.data.encode("utf-8"), source_topic="/ladds/tx")

    def _on_bytes_tx(self, message: UInt8MultiArray) -> None:
        self._send_payload(bytes(message.data), source_topic="/ladds/tx_bytes")

    # 航路适配节点给出的 0053 裸 JSON，走统一发送路径补 head 后发到进度主题。
    def _on_progress_tx(self, message: String) -> None:
        self._send_payload(
            message.data.encode("utf-8"),
            source_topic="/ladds/progress_tx",
            transport_topic=self._config.progress_send_topic,
        )

    # 航路适配节点按 0254 算出的 0255 裸 JSON，同样补 head 后发到回执主题。
    def _on_segment_tx(self, message: String) -> None:
        self._send_payload(
            message.data.encode("utf-8"),
            source_topic="/ladds/segment_tx",
            transport_topic=self._config.segment_send_topic,
        )

    def _on_ownship(self, message: Odometry) -> None:
        """仿真真值 odom 编成 0411 发到 LaDDS，并发布给接收节点订阅。"""
        try:
            payload = ownship_payload_from_odometry(message, self._origin)
            encoded = json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
            self._header_cache.store(
                message.header.stamp,
                message.header.frame_id,
                message.child_frame_id,
            )
            self._send_payload(
                encoded.encode("utf-8"),
                source_topic=self._config.ownship_input_topic,
                transport_topic=self._config.ownship_send_topic,
            )
            if self._ownship_json_publisher is not None:
                json_message = String()
                json_message.data = encoded
                self._ownship_json_publisher.publish(json_message)
        except (AttributeError, TypeError, ValueError, ArithmeticError) as exc:
            self.get_logger().warning(f"本船 odom 无效，没发 LaDDS 0411：{exc}")

    def _on_obstacle(self, message: String) -> None:
        """校验 0141 JSON 后发到 LaDDS，并发布给接收节点订阅。"""
        try:
            validate_obstacle_payload(message.data)
            payload = message.data.encode("utf-8")
            self._send_payload(
                payload,
                source_topic=self._config.obstacle_input_topic,
                transport_topic=self._config.obstacle_send_topic,
            )
            if self._obstacle_json_publisher is not None:
                self._obstacle_json_publisher.publish(message)
        except (AttributeError, TypeError, ValueError, UnicodeError) as exc:
            self.get_logger().warning(
                f"目标 JSON 无效，没发 LaDDS {self._config.obstacle_send_topic}：{exc}"
            )

    # 新鲜且 ready 的心跳报 1，未出现、超时或未就绪报 0；三个模块各自一条 0051。
    def _on_module_heartbeat(self, message: ModuleHeartbeat) -> None:
        content = self._module_status.observe(message.module, bool(message.ready), time.monotonic())
        if content is not None:
            self._send_module_status(content)

    # 周期补发未变化的状态，并在心跳超时后把对应模块改报为 0。
    def _publish_due_module_status(self) -> None:
        for content in self._module_status.due(time.monotonic()):
            self._send_module_status(content)

    # 业务对象保持裸 JSON，0051 的 head 由统一发送路径补上。
    def _send_module_status(self, content: dict) -> None:
        encoded = json.dumps(content, ensure_ascii=False, separators=(",", ":"))
        self._send_payload(
            encoded.encode("utf-8"),
            source_topic=self._config.heartbeat_input_topic,
            transport_topic=self._config.status_send_topic,
        )

    # 统一补 head 并发送；返回是否已被传输层接受。quiet 时不逐条打日志，由调用方限流。
    def _send_payload(
        self,
        payload: bytes,
        *,
        source_topic: str,
        transport_topic: Optional[str] = None,
        quiet: bool = False,
    ) -> bool:
        client = self._client
        if client is None:
            self._last_send_error = "LaDDS client is not available"
            return False
        topic = self._config.send_topic if transport_topic is None else transport_topic
        try:
            payload, self._package_seq = prepare_outbound_payload(
                payload, topic, self._package_seq, envelope_topics=self._envelope_topics
            )
        except (UnicodeError, ValueError) as exc:
            self._send_failures += 1
            self._last_send_error = _short_error(exc)
            if not quiet and _should_log_count(self._send_failures):
                self.get_logger().error(
                    f"{source_topic} 来的报文打包失败，没发到 LaDDS {topic}"
                    f"（累计第 {self._send_failures} 次失败）：{self._last_send_error}"
                )
            return False
        try:
            if transport_topic is None:
                result = client.send(payload)
            else:
                result = client.send(payload, topic=transport_topic)
            if result is False:
                raise RuntimeError("transport returned failure")
        except Exception as exc:
            self._send_failures += 1
            self._last_send_error = _short_error(exc)
            if not quiet and _should_log_count(self._send_failures):
                self.get_logger().error(
                    f"{source_topic} 来的报文发到 LaDDS {topic} 失败"
                    f"（累计第 {self._send_failures} 次失败，之后每 100 次提示一次）：{self._last_send_error}"
                )
            return False
        return True


# 连续失败时只在第 1 次和每第 100 次打日志，免得中继断线时每秒刷屏。
def _should_log_count(count: int) -> bool:
    return count == 1 or count % 100 == 0


def _short_error(error: Exception, limit: int = 300) -> str:
    text = str(error).replace("\r", " ").replace("\n", " ")
    return text if len(text) <= limit else f"{text[:limit]}..."
