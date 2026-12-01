"""usv_ladds_rx 收 0153：添加的浮标、禁航区画进障碍栅格，删除后清掉，查询时经通用发送通道回 0154。"""
from dataclasses import dataclass
import json
import math
import time
import uuid

import pytest

rclpy = pytest.importorskip("rclpy")

from nav_msgs.msg import OccupancyGrid  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from common.geodesy import GeoReference  # noqa: E402
from usv_ladds_bridge.inbound_node import LaDDSInboundNode  # noqa: E402

# 与 BridgeConfig 的默认原点相同。
ORIGIN = GeoReference(30.5453, 114.392931, 0.0)


@dataclass(frozen=True)
class Packet:
    domain_id: int
    topic: str
    payload: bytes
    src: int = 1000
    dst: int = 1001


class FakeClient:
    version = "fake"
    dropped_messages = 0

    def __init__(self, **_settings):
        self.incoming = []

    def start(self):
        pass

    def receive(self):
        return self.incoming.pop(0) if self.incoming else None

    def close(self):
        pass


def spin_until(executor, predicate, timeout=3.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        executor.spin_once(timeout_sec=0.02)
        if predicate():
            return True
    return False


def cell(grid, x, y):
    column = math.floor((x - grid.info.origin.position.x) / grid.info.resolution)
    row = math.floor((y - grid.info.origin.position.y) / grid.info.resolution)
    if not (0 <= column < grid.info.width and 0 <= row < grid.info.height):
        return None
    return grid.data[row * grid.info.width + column]


def point(east, north):
    latitude, longitude, _ = ORIGIN.to_geographic(east, north)
    return {"longitude": longitude, "latitude": latitude}


def packet(content):
    body = {"head": {"sendPlatform": 1000, "recvPlatform": 1001}, "content": content}
    return Packet(1, "0153", json.dumps(body).encode("utf-8"))


def test_markers_are_drawn_queried_and_deleted():
    prefix = "/rx_" + uuid.uuid4().hex[:8]
    # 主题号要带引号，否则参数解析把它当整数。
    rclpy.init(args=["--ros-args", "-p", 'marker_receive_topic:="0153"', "-p", 'extra_send_topics:="0154"',
                     "-p", f"obstacle_grid_topic:={prefix}/grid",
                     "-p", f"obstacle_output_topic:={prefix}/targets", "-p", f"obstacle_json_topic:={prefix}/obstacle",
                     "-p", f"ownship_json_topic:={prefix}/ownship", "-p", f"ownship_output_topic:={prefix}/odom"])
    try:
        client = FakeClient()
        node = LaDDSInboundNode(tcp_client_factory=lambda **_settings: client)
        helper = rclpy.create_node("marker_helper")
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        grids, replies = [], []
        helper.create_subscription(OccupancyGrid, f"{prefix}/grid", grids.append, latched)
        helper.create_subscription(String, "/ladds/topic_tx", lambda message: replies.append(json.loads(message.data)), 10)
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.add_node(helper)
        try:
            assert spin_until(executor, lambda: grids and node.count_subscribers("/ladds/topic_tx") > 0)
            buoy = {"platform": 1001, "cmdType": 1, "markId": 21, "type": 1, "threatingRadius": 8,
                    "pointCount": 1, "points": [point(60.0, 0.0)]}
            area = {"platform": 1001, "cmdType": 1, "markId": 22, "type": 2, "threatingRadius": 0, "pointCount": 4,
                    "points": [point(100.0, 100.0), point(160.0, 100.0), point(160.0, 160.0), point(100.0, 160.0)]}
            client.incoming += [packet(buoy), packet(area), packet({"platform": 1001, "cmdType": 2, "searchType": 0})]
            assert spin_until(executor, lambda: replies and cell(grids[-1], 130.0, 130.0) == 100)
            assert cell(grids[-1], 60.5, 0.5) == 100
            assert replies[-1]["topic"] == "0154"
            content = replies[-1]["content"]
            assert (content["platform"], content["targetCount"]) == (1001, 2)
            assert [target["markId"] for target in content["targets"]] == [21, 22]
            assert content["targets"][0]["points"] == buoy["points"]

            # 只查浮标；删掉浮标后栅格上没有了，禁航区还在。
            client.incoming += [packet({"cmdType": 2, "searchType": 1}), packet({"cmdType": 3, "deleteId": 21}),
                                packet({"cmdType": 3, "deleteId": 99}), packet({"cmdType": 2})]
            assert spin_until(executor, lambda: len(replies) == 3 and cell(grids[-1], 60.5, 0.5) in (None, 0))
            assert [target["markId"] for target in replies[1]["content"]["targets"]] == [21]
            assert replies[1]["content"]["platform"] == 1001
            assert [target["markId"] for target in replies[2]["content"]["targets"]] == [22]
            assert cell(grids[-1], 130.0, 130.0) == 100

            # 坏包不改物标表。
            client.incoming += [Packet(1, "0153", b"not json"), packet({"cmdType": 1, "markId": 5, "type": 1, "points": []}),
                                packet({"cmdType": 2})]
            assert spin_until(executor, lambda: len(replies) == 4)
            assert replies[3]["content"]["targetCount"] == 1
        finally:
            executor.shutdown()
            helper.destroy_node()
            node.close()
            node.destroy_node()
    finally:
        rclpy.shutdown()
