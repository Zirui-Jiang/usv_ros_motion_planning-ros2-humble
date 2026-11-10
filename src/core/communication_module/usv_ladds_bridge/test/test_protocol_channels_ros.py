"""usv_ladds_tx 的通用发送通道和 usv_ladds_rx 的 0331、0332：真节点、假传输。"""
from dataclasses import dataclass
import json
import time
import uuid

import pytest

rclpy = pytest.importorskip("rclpy")

from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from usv_ladds_bridge.config import BridgeConfig, HeaderCache  # noqa: E402
from usv_ladds_bridge.inbound_node import LaDDSInboundNode  # noqa: E402
from usv_ladds_bridge.outbound_node import LaDDSOutboundNode  # noqa: E402


@dataclass(frozen=True)
class Packet:
    domain_id: int
    topic: str
    payload: bytes
    src: int = 1001
    dst: int = 1000


class FakeClient:
    version = "fake"
    dropped_messages = 0
    send_topics = ("0052", "0001", "OSJET")

    def __init__(self, **_settings):
        self.incoming = []
        self.sent = []

    def start(self):
        pass

    def receive(self):
        return self.incoming.pop(0) if self.incoming else None

    def send(self, payload, *, topic=None):
        self.sent.append((topic, json.loads(payload)))

    def close(self):
        pass


def spin_until(executor, predicate, timeout=3.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        executor.spin_once(timeout_sec=0.02)
        if predicate():
            return True
    return False


@pytest.fixture
def ros():
    rclpy.init()
    try:
        yield
    finally:
        rclpy.shutdown()


# 通道上的业务对象补 head 后发到指定主题；没登记的主题不发。
def test_topic_channel_wraps_and_sends(ros):
    client = FakeClient()
    config = BridgeConfig(extra_send_topics="0001,OSJET", heartbeat_input_topic=f"/hb_{uuid.uuid4().hex[:8]}")
    node = LaDDSOutboundNode(config, client, HeaderCache())
    helper = rclpy.create_node("channel_helper")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(helper)
    try:
        queued = helper.create_publisher(String, "/ladds/topic_tx", 10)
        latest = helper.create_publisher(String, "/ladds/latest_tx", 10)
        assert spin_until(executor, lambda: queued.get_subscription_count() and latest.get_subscription_count())
        queued.publish(String(data=json.dumps({"topic": "0001", "content": {"state": 1}})))
        latest.publish(String(data=json.dumps({"topic": "OSJET", "content": {"key": "80,90,0,0,80,90,0,0"}})))
        queued.publish(String(data=json.dumps({"topic": "0411", "content": {}})))
        queued.publish(String(data="not json"))
        assert spin_until(executor, lambda: len(client.sent) >= 2)
        executor.spin_once(timeout_sec=0.1)
        assert sorted(topic for topic, _ in client.sent) == ["0001", "OSJET"]
        bodies = dict(client.sent)
        assert bodies["0001"]["content"] == {"state": 1}
        assert bodies["OSJET"]["content"] == {"key": "80,90,0,0,80,90,0,0"}
        assert bodies["OSJET"]["head"]["sendPlatform"] == 1000
    finally:
        executor.shutdown()
        helper.destroy_node()
        node.destroy_node()


# 0332 不看内容：空包、坏包都让航路节点刹停；0331 的原文照转到定点位控的话题。
def test_emergency_stop_needs_no_content():
    prefix = "/rx_" + uuid.uuid4().hex[:8]
    # 主题号要带引号，否则参数解析把 0331 当八进制整数。
    rclpy.init(args=["--ros-args", "-p", 'stop_receive_topic:="0332"',
                     "-p", 'position_hold_receive_topic:="0331"',
                     "-p", f"ownship_json_topic:={prefix}/ownship", "-p", f"ownship_output_topic:={prefix}/odom",
                     "-p", f"obstacle_output_topic:={prefix}/targets", "-p", f"obstacle_json_topic:={prefix}/obstacle"])
    try:
        client = FakeClient()
        node = LaDDSInboundNode(tcp_client_factory=lambda **_settings: client)
        helper = rclpy.create_node("stop_helper")
        received = []
        holds = []
        helper.create_subscription(String, "/ladds/stop_rx", lambda message: received.append(message.data), 10)
        helper.create_subscription(String, "/ladds/position_hold_rx", lambda message: holds.append(message.data), 10)
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.add_node(helper)
        try:
            assert spin_until(executor, lambda: node.count_subscribers("/ladds/stop_rx") > 0)
            client.incoming += [Packet(1, "0332", b""), Packet(1, "0332", b"\xff\xfe"),
                                Packet(1, "0332", b'{"content":{}}'), Packet(1, "0331", b'{"taskId":1}')]
            assert spin_until(executor, lambda: len(received) == 3 and len(holds) == 1)
            assert received == ["{}", "{}", "{}"] and holds == ['{"taskId":1}']
        finally:
            executor.shutdown()
            helper.destroy_node()
            node.close()
            node.destroy_node()
    finally:
        rclpy.shutdown()
