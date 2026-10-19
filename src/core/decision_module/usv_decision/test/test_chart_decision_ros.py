"""Decision node subscribes to the known map and builds the coarse guide grid (远距离规划第二阶段)."""
import importlib
import time

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
from nav_msgs.msg import OccupancyGrid  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402

NAMESPACE = 'chart_test'
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def start(chart_topic):
    args = ['--ros-args', '-r', f'__ns:=/{NAMESPACE}']
    if chart_topic is not None:
        args += ['-p', f'navigation.chart_topic:={chart_topic}']
    rclpy.init(args=args)
    node = importlib.import_module('usv_decision.decision').DecisionNode()
    publisher_node = rclpy.create_node('chart_publisher', namespace=NAMESPACE)
    publisher = publisher_node.create_publisher(OccupancyGrid, 'chart/obstacle_grid', LATCHED)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(publisher_node)
    return node, publisher_node, publisher, executor


def chart_message(frame, width=100, height=60):
    message = OccupancyGrid()
    message.header.frame_id = frame
    message.info.resolution = 1.0
    message.info.width, message.info.height = width, height
    message.info.origin.position.x, message.info.origin.position.y = -50.0, -30.0
    message.info.origin.orientation.w = 1.0
    data = np.zeros((height, width), dtype=np.int8)
    data[20:40, 60:70] = 100
    message.data = data.ravel().tolist()
    return message


def spin_until(executor, condition, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline and not condition():
        executor.spin_once(timeout_sec=0.05)
    return condition()


def stop(node, publisher_node):
    node.destroy_node()
    publisher_node.destroy_node()
    rclpy.shutdown()


# 验证：配置了地图话题时，锁存的已知地图到达后建出 5 米粗格图（外扩 500 米开阔水面），坐标系不符的地图被拒收。
def test_known_map_builds_the_guide_grid_and_rejects_other_frames():
    node, publisher_node, publisher, executor = start('chart/obstacle_grid')
    try:
        publisher.publish(chart_message(node.frame))
        assert spin_until(executor, lambda: node.guide_grid is not None)
        grid = node.guide_grid
        assert grid.resolution == 5.0 and grid.frame_id == node.frame
        assert (grid.origin_x, grid.origin_y) == (-550.0, -530.0)
        cell = grid.world_to_map(15.0, 0.0)
        assert grid.data[cell[1], cell[0]] == 254
        assert node.counters['chart_updates'] == 1
        publisher.publish(chart_message('other/map'))
        assert spin_until(executor, lambda: node.counters['invalid_chart'] == 1)
        assert node.guide_grid is grid
    finally:
        stop(node, publisher_node)


# 验证：地图话题留空（默认）时不订阅，窗口外仍按第一阶段走直线。
def test_no_chart_topic_keeps_phase_one():
    node, publisher_node, publisher, executor = start(None)
    try:
        assert node.config['navigation.chart_topic'] == ''
        publisher.publish(chart_message(node.frame))
        spin_until(executor, lambda: False, timeout=1.0)
        assert node.guide_grid is None and node.counters['chart_updates'] == 0
    finally:
        stop(node, publisher_node)
