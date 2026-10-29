"""0254 完整航路 → 0255 当前航段：航路适配节点按船位回执，发布节点补 head 后发到 0255。"""

import json
import math
import time
from types import SimpleNamespace
import uuid

import pytest

rclpy = pytest.importorskip("rclpy")

from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from common.geodesy import GeoReference  # noqa: E402
from usv_ladds_bridge.config import BridgeConfig, HeaderCache  # noqa: E402
from usv_ladds_bridge.outbound_node import LaDDSOutboundNode  # noqa: E402
from usv_ladds_bridge.route_node import FULL_ROUTE_POSE_WAIT, RouteNode  # noqa: E402


ORIGIN = GeoReference(39.9450901, 116.3342309)
# 航段 1 为 A-B-C，航段 2 为 D-E，坐标是 ENU 米。
SEGMENTS = (((0.0, 0.0), (100.0, 0.0), (200.0, 0.0)), ((200.0, 100.0), (100.0, 100.0)))
# 往返航线：返程比去程离 (100, 3.5) 近 1 米，只有艏向能分开。
OUT_AND_BACK = (((0.0, 0.0), (200.0, 0.0)), ((200.0, 6.0), (0.0, 6.0)))


# 用米制坐标造带 head 的 0254 报文。
def _full_route(segments=SEGMENTS, travel_id=3):
    content = {
        "taskPoints": [
            {
                "taskNo": task_no,
                "taskPoints": [
                    dict(zip(("latitude", "longitude"), ORIGIN.to_geographic(x, y)[:2]))
                    for x, y in points
                ],
            }
            for task_no, points in enumerate(segments, start=1)
        ],
        "travelId": travel_id,
    }
    head = {"packageSeq": 54, "packageType": 0, "recvPlatform": 1000,
            "sendPlatform": 1000, "time": "2026-10-14 16:31:03.385"}
    return json.dumps({"content": content, "head": head})


def _odometry(x, y, yaw=0.0, speed=0.0):
    message = Odometry()
    message.pose.pose.position.x, message.pose.pose.position.y = x, y
    message.pose.pose.orientation.z = math.sin(yaw / 2.0)
    message.pose.pose.orientation.w = math.cos(yaw / 2.0)
    message.twist.twist.linear.x = speed
    return message


class _Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(json.loads(message.data))


# 只带 0254 处理所需状态的航路适配节点替身。
class _Harness:
    _receive_full_route = RouteNode._receive_full_route
    _answer_full_route = RouteNode._answer_full_route
    _odometry = RouteNode._odometry
    _record_invalid = RouteNode._record_invalid

    def __init__(self):
        # 问题日志替身：write 记下每一行。
        self.problems = SimpleNamespace(lines=[])
        self.problems.write = self.problems.lines.append
        self.origin = ORIGIN
        self.waypoint_radius = 3.0
        self.vessel_pose = None
        self.vessel_pose_at = float("-inf")
        self.vessel_speed = 0.0
        self.pending_full_route = None
        self.segment_tx = _Publisher()
        self.notices = []
        self.warnings = []

    def _notice(self, state, reason="", record=None):
        self.notices.append((state, reason))

    def _warning(self, text):
        self.warnings.append(text)


def _receive(node, text):
    node._receive_full_route(String(data=text))


def test_fresh_pose_answers_0254_at_once_with_bare_0255_content():
    node = _Harness()
    node._odometry(_odometry(150.0, 2.0))

    _receive(node, _full_route())

    assert node.segment_tx.messages == [{"taskIndex": 2, "taskNo": 1, "travelId": 3}]
    assert node.pending_full_route is None
    assert node.notices[-1][0] == "SEGMENT_REPORTED"
    assert not node.warnings


def test_query_waits_for_a_fresh_pose_and_is_answered_only_once():
    node = _Harness()
    _receive(node, _full_route())
    assert not node.segment_tx.messages and node.pending_full_route is not None

    node._odometry(_odometry(150.0, 102.0))
    node._answer_full_route()  # The 0.5 s timer does this in the node.
    node._answer_full_route()

    assert node.segment_tx.messages == [{"taskIndex": 1, "taskNo": 2, "travelId": 3}]


def test_query_without_pose_is_dropped_after_the_wait_with_a_warning():
    node = _Harness()
    _receive(node, _full_route())
    route, _ = node.pending_full_route
    node.pending_full_route = (route, time.monotonic() - FULL_ROUTE_POSE_WAIT - 1.0)

    node._answer_full_route()
    node._odometry(_odometry(150.0, 2.0))
    node._answer_full_route()

    assert not node.segment_tx.messages
    assert node.pending_full_route is None
    assert node.notices[-1][0] == "FULL_ROUTE_UNANSWERED"
    assert node.warnings


def test_a_newer_0254_replaces_the_unanswered_one():
    node = _Harness()
    _receive(node, _full_route(travel_id=3))
    _receive(node, _full_route(travel_id=4))

    node._odometry(_odometry(150.0, 2.0))
    node._answer_full_route()

    assert node.segment_tx.messages == [{"taskIndex": 2, "taskNo": 1, "travelId": 4}]


def test_invalid_0254_is_reported_and_keeps_the_pending_query():
    node = _Harness()
    _receive(node, _full_route())
    pending = node.pending_full_route

    _receive(node, '{"content": {"travelId": 3}, "head": {}}')

    assert node.notices[-1][0] == "INVALID_FULL_ROUTE"
    assert "taskPoints" in node.notices[-1][1]
    assert node.problems.lines == [
        f'0254 完整航路报文无效，已丢弃：{node.notices[-1][1]}；原文：{{"content": {{"travelId": 3}}, "head": {{}}}}']
    assert node.pending_full_route is pending
    assert not node.segment_tx.messages


def test_heading_is_used_only_while_moving_forward():
    replies = []
    for speed in (2.0, 0.2, -2.0):
        node = _Harness()
        node._odometry(_odometry(100.0, 3.5, yaw=0.0, speed=speed))
        _receive(node, _full_route(OUT_AND_BACK))
        replies.append((node.segment_tx.messages[0]["taskNo"],
                        node.segment_tx.messages[0]["taskIndex"]))

    # Moving east picks the outbound lane; slow or astern falls back to the nearer return lane.
    assert replies == [(1, 1), (2, 1), (2, 1)]


def test_far_off_route_still_replies_but_warns():
    node = _Harness()
    node._odometry(_odometry(50.0, -150.0))

    _receive(node, _full_route())

    assert node.segment_tx.messages == [{"taskIndex": 1, "taskNo": 1, "travelId": 3}]
    assert node.warnings and "150.0" in node.warnings[0]


class _FakeClient:
    """Transport boundary fake that records topic and payload of each send."""

    def __init__(self, send_topics=("0052", "0051", "0053", "0255")):
        self.send_topics = send_topics
        self.sent = []

    def send(self, payload, *, topic=None):
        self.sent.append((topic, payload))


def _spin_until(executor, condition, seconds=5.0):
    end = time.monotonic() + seconds
    while not condition() and time.monotonic() < end:
        executor.spin_once(timeout_sec=0.02)
    return condition()


@pytest.fixture
def ros_namespace():
    namespace = "/t" + uuid.uuid4().hex[:8]
    rclpy.init(args=[
        "test_full_route_ros",
        "--ros-args",
        "-p", f"navigation_namespace:={namespace}",
        "-p", f"full_route_receive_topic:={namespace}/full_route_rx",
        "-p", f"segment_topic:={namespace}/segment_tx",
        "-p", f"status_topic:={namespace}/task_status",
        "-p", "origin_latitude:=39.9450901",
        "-p", "origin_longitude:=116.3342309",
        "-p", "waypoint_radius:=3.0",
    ])
    try:
        yield namespace
    finally:
        rclpy.shutdown()


# 真实节点：0254 在没有船位时挂起，里程计到达后由 0.5 s 定时器补发一次 0255。
def test_route_node_replies_on_the_timer_once_odometry_arrives(ros_namespace):
    node = RouteNode()
    driver = rclpy.create_node("full_route_driver_" + uuid.uuid4().hex[:8])
    query = driver.create_publisher(String, f"{ros_namespace}/full_route_rx", 10)
    odometry = driver.create_publisher(Odometry, f"{ros_namespace}/odom", 10)
    replies = []
    driver.create_subscription(String, f"{ros_namespace}/segment_tx",
                               lambda message: replies.append(json.loads(message.data)), 10)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(driver)
    try:
        assert _spin_until(executor, lambda: query.get_subscription_count() > 0)
        query.publish(String(data=_full_route()))
        assert _spin_until(executor, lambda: node.pending_full_route is not None)
        assert not replies

        def odometry_then_reply():
            odometry.publish(_odometry(150.0, 102.0))
            return bool(replies)

        assert _spin_until(executor, odometry_then_reply)
        _spin_until(executor, lambda: False, seconds=1.2)
        assert replies == [{"taskIndex": 1, "taskNo": 2, "travelId": 3}]
    finally:
        executor.shutdown()
        node.destroy_node()
        driver.destroy_node()


@pytest.fixture
def ros():
    rclpy.init()
    try:
        yield
    finally:
        rclpy.shutdown()


# 发布节点：/ladds/segment_tx 的裸 JSON 补 head 后发到 0255；未配置 0255 时不订阅。
def test_outbound_node_wraps_segment_reply_for_0255(ros):
    client = _FakeClient()
    config = BridgeConfig.from_mapping({"send_topic": "0052", "segment_send_topic": "0255"})
    node = LaDDSOutboundNode(config, client, HeaderCache())
    driver = rclpy.create_node("segment_driver_" + uuid.uuid4().hex[:8])
    publisher = driver.create_publisher(String, "/ladds/segment_tx", 10)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(driver)
    content = {"taskIndex": 1, "taskNo": 2, "travelId": 3}

    def sent_0255():
        return [json.loads(payload) for topic, payload in list(client.sent) if topic == "0255"]

    try:
        assert _spin_until(executor, lambda: publisher.get_subscription_count() > 0)
        publisher.publish(String(data=json.dumps(content)))
        assert _spin_until(executor, lambda: bool(sent_0255()))
        packet = sent_0255()[0]
        assert packet["content"] == content
        assert set(packet["head"]) == {
            "packageSeq", "packageType", "recvPlatform", "sendPlatform", "time"}
    finally:
        executor.shutdown()
        node.destroy_node()
        driver.destroy_node()


# 中继没登记 0255 只告警，发布节点照常启动，不影响 0411/0054 等其它主题。
def test_unregistered_segment_topic_does_not_stop_the_outbound_node(ros):
    config = BridgeConfig.from_mapping({"send_topic": "0052", "segment_send_topic": "0255"})
    node = LaDDSOutboundNode(config, _FakeClient(("0052", "0051", "0053")), HeaderCache())
    node.destroy_node()
