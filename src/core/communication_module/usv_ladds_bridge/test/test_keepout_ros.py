"""usv_ladds_rx 把航路适配节点发来的禁航区和 0141 目标画进同一张障碍栅格。"""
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

from usv_ladds_bridge.inbound_node import LaDDSInboundNode  # noqa: E402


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


def test_keepouts_enter_the_obstacle_grid():
    prefix = "/rx_" + uuid.uuid4().hex[:8]
    rclpy.init(args=["--ros-args", "-p", f"obstacle_grid_topic:={prefix}/grid",
                     "-p", f"obstacle_output_topic:={prefix}/targets", "-p", f"obstacle_json_topic:={prefix}/obstacle",
                     "-p", f"ownship_json_topic:={prefix}/ownship", "-p", f"ownship_output_topic:={prefix}/odom"])
    try:
        node = LaDDSInboundNode(native_client_factory=lambda **_settings: FakeClient())
        helper = rclpy.create_node("keepout_helper")
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        grids = []
        helper.create_subscription(OccupancyGrid, f"{prefix}/grid", grids.append, latched)
        publisher = helper.create_publisher(String, "/ladds/keepout", latched)
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.add_node(helper)
        try:
            assert spin_until(executor, lambda: grids)
            publisher.publish(String(data=json.dumps({"polygons": [[[100, 100], [200, 100], [200, 200], [100, 200]]]})))
            assert spin_until(executor, lambda: cell(grids[-1], 150.0, 150.0) == 100)
            assert cell(grids[-1], 90.0, 150.0) in (None, 0)
            publisher.publish(String(data=json.dumps({"polygons": []})))
            assert spin_until(executor, lambda: cell(grids[-1], 150.0, 150.0) in (None, 0))
        finally:
            executor.shutdown()
            helper.destroy_node()
            node.close()
            node.destroy_node()
    finally:
        rclpy.shutdown()
