"""Decision node side of dynamic collision avoidance: targets, masking, memory and status."""
import importlib
import json
import time

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
from nav_msgs.msg import Path  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from std_msgs.msg import Float64, String  # noqa: E402
from usv_navigation_interfaces.msg import TrackedTarget, TrackedTargetArray  # noqa: E402

from collision_avoidance import Maneuver, Memory  # noqa: E402
from common.models import GridSnapshot  # noqa: E402
from usv_decision.avoidance import AvoidanceInput, AvoidanceOutcome  # noqa: E402

NAMESPACE = 'avoidance_test'


def start(*parameters):
    args = ['--ros-args', '-r', f'__ns:=/{NAMESPACE}']
    for item in parameters:
        args += ['-p', item]
    rclpy.init(args=args)
    node = importlib.import_module('usv_decision.decision').DecisionNode()
    helper = rclpy.create_node('avoidance_helper', namespace=NAMESPACE)
    publisher = helper.create_publisher(TrackedTargetArray, 'perception/targets', 10)
    paths, statuses = [], []
    helper.create_subscription(Path, 'avoidance_path', paths.append, 10)
    helper.create_subscription(String, 'navigation_status', statuses.append, 10)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(helper)
    return node, helper, publisher, executor, paths, statuses


def stop(node, helper):
    node.destroy_node()
    helper.destroy_node()
    rclpy.shutdown()


def spin_until(executor, condition, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline and not condition():
        executor.spin_once(timeout_sec=0.05)
    return condition()


def targets_message(node, frame=None, x=100.0, vx=-2.0, stamp=None):
    message = TrackedTargetArray()
    message.header.frame_id = frame or node.frame
    message.header.stamp = stamp or node.get_clock().now().to_msg()
    message.targets = [TrackedTarget(id='t1', source='test', x=x, y=0.0, vx=vx, vy=0.0, radius=0.0,
                                     length=8.0, width=3.0)]
    return message


# 验证：本船 map 坐标系的目标快照被接收（半径取船长船宽半对角线），别的坐标系被拒收；新鲜目标进入规划输入。
def test_targets_are_received_and_offered_to_planning():
    node, helper, publisher, executor, _, _ = start()
    try:
        assert node.avoidance.enabled and node._avoidance_input(node.now_seconds()) is None
        publisher.publish(targets_message(node))
        assert spin_until(executor, lambda: node.counters['target_updates'] == 1)
        (target,) = node.targets
        assert target.id == 't1' and target.radius == pytest.approx(0.5 * np.hypot(8.0, 3.0))
        offered = node._avoidance_input(node.now_seconds())
        assert isinstance(offered, AvoidanceInput) and offered.targets == node.targets
        # 超过 target_timeout 的快照不再交给规划。
        assert node._avoidance_input(node.now_seconds() + 10.0) is None
        publisher.publish(targets_message(node, frame='other/map'))
        assert spin_until(executor, lambda: node.counters['invalid_targets'] == 1)
        assert node.targets == (target,)
    finally:
        stop(node, helper)


# 验证：复检用的地图抹掉运动目标此刻的格子，静止目标保留。
def test_checking_grid_masks_moving_targets():
    node, helper, publisher, executor, _, _ = start()
    try:
        # 以原点为中心、1 米一格的地图，目标在 (0.5, 0) 处画成 5×5 格的致命区。
        data = np.zeros((200, 200), np.uint8)
        data[98:103, 98:103] = 254
        now = node.now_seconds()
        node.grid = GridSnapshot(data, 1.0, -100.0, -100.0, stamp=now, frame_id=node.frame)
        assert node._checking_grid() is node.grid
        publisher.publish(targets_message(node, x=0.5))
        assert spin_until(executor, lambda: node.counters['target_updates'] == 1)
        masked = node._checking_grid()
        assert masked is not node.grid and masked.data.max() == 0
        publisher.publish(targets_message(node, x=0.0, vx=0.0))
        assert spin_until(executor, lambda: node.counters['target_updates'] == 2)
        assert node._checking_grid() is node.grid
    finally:
        stop(node, helper)


# 验证：吸收避碰结果后记住机动、计数、发布机动折线；换任务时清掉记忆并发布空折线；状态里带避碰摘要。
def test_outcome_memory_path_and_status():
    node, helper, publisher, executor, paths, statuses = start()
    try:
        maneuver = Maneuver(30.0, 1.0, 60.0, (0.0, 0.0), (100.0, -50.0), (200.0, 0.0), 1.0)
        polyline = np.array([[0.0, 0.0], [100.0, -50.0], [200.0, 0.0]])
        node._absorb_avoidance(AvoidanceOutcome(Memory(maneuver, ()), dict(decision='new'), polyline, 30.0))
        assert node.avoidance_memory.maneuver is maneuver and node.counters['avoidance_maneuvers'] == 1
        assert spin_until(executor, lambda: paths and len(paths[-1].poses) == 3)
        node._publish_status()
        assert spin_until(executor, lambda: statuses)
        summary = json.loads(statuses[-1].data)['avoidance']
        assert summary['active'] and summary['maneuver'] == maneuver.label() and summary['decision'] == 'new'
        node._reset_task('IDLE')
        assert node.avoidance_memory == Memory() and node.avoidance_polyline is None
        assert spin_until(executor, lambda: len(paths[-1].poses) == 0)
    finally:
        stop(node, helper)


# 验证：关闭避碰时不订阅目标，规划请求不带避碰输入。
def test_disabled_avoidance_ignores_targets():
    node, helper, publisher, executor, _, _ = start('collision_avoidance.enabled:=false')
    try:
        publisher.publish(targets_message(node))
        spin_until(executor, lambda: False, timeout=1.0)
        assert node.counters['target_updates'] == 0 and node._avoidance_input(node.now_seconds()) is None
    finally:
        stop(node, helper)


# 验证：运行中下发的安全会遇距离（锁存话题）替换避碰的要求净距，时间、长度尺度按启动配置同比放大，只进覆盖、不改启动配置；
# 状态摘要带当前值；不合理的值（不大于碰撞净距）拒收，保持原配置。
def test_safety_distance_is_replaced_at_runtime():
    node, helper, publisher, executor, _, statuses = start()
    try:
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        sda = helper.create_publisher(Float64, 'collision_avoidance/safety_distance', latched)
        base = dict(node.config)
        sda.publish(Float64(data=3.0 * base['collision_avoidance.safety_distance']))
        assert spin_until(executor, lambda: node.counters['safety_distance_updates'] == 1)
        assert node.avoidance.safety_distance == pytest.approx(3.0 * base['collision_avoidance.safety_distance'])
        assert node.avoidance.horizon == pytest.approx(3.0 * base['collision_avoidance.horizon'])
        assert node.avoidance.tracking_margin == base['collision_avoidance.tracking_margin']
        assert node.config == base and node.avoidance_overrides['collision_avoidance.horizon'] == node.avoidance.horizon
        node._publish_status()
        assert spin_until(executor, lambda: statuses and json.loads(statuses[-1].data)['avoidance'].get(
            'safety_distance') == pytest.approx(node.avoidance.safety_distance))
        sda.publish(Float64(data=0.5 * base['collision_avoidance.hard_distance']))
        assert spin_until(executor, lambda: node.counters['invalid_safety_distance'] == 1)
        assert node.avoidance.safety_distance == pytest.approx(3.0 * base['collision_avoidance.safety_distance'])
    finally:
        stop(node, helper)
