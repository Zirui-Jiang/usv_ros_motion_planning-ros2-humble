# 感知身份 ROS 回归：创建、移除并重建真实发布端点，检查模块会话更新规则。
"""A restarted perception publisher changes the module identity, a gap does not."""
import importlib
import importlib.util
import time
import pytest
rclpy = pytest.importorskip('rclpy')
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String


# 验证：发布者短暂消失只取消 ready，新发布端点出现才切换 session。
def test_perception_publisher_restart_rotates_identity():
    assert importlib.util.find_spec('usv_perception.perception_monitor') is not None, 'Perception monitor is missing'
    rclpy.init(args=['--ros-args', '-r', '__ns:=/perception_epoch',
                     '-p', "watched_topics:=['observations']"])
    monitor = importlib.import_module('usv_perception.perception_monitor').PerceptionMonitor()
    driver = Node('observations_driver')
    executor = SingleThreadedExecutor()
    executor.add_node(monitor)
    executor.add_node(driver)
    publisher = driver.create_publisher(String, 'observations', 1)
    def until(predicate):
        end = time.monotonic() + 4.
        while time.monotonic() < end and not predicate():
            executor.spin_once(timeout_sec=.05)
        assert predicate()
    try:
        until(lambda: monitor.ready)
        original = monitor.session
        # No messages are needed for process identity; observation freshness
        # remains the input consumer's original responsibility.
        for _ in range(5):
            executor.spin_once(timeout_sec=.05)
        assert monitor.session == original
        driver.destroy_publisher(publisher)
        until(lambda: not monitor.ready)
        assert monitor.session == original
        publisher = driver.create_publisher(String, 'observations', 1)
        until(lambda: monitor.session != original)
        assert monitor.ready
    finally:
        executor.shutdown()
        driver.destroy_node()
        monitor.destroy_node()
        rclpy.shutdown()


# ---- 代价地图档位切换 ----

PROFILE_ARGUMENTS = ['-p', 'route_costmap:=[5.0, 8500.0, 8500.0]', '-p', 'berth_costmap:=[0.1, 100.0, 100.0]']


# 起一个监控节点和一个假的代价地图参数服务；rejections 是前几次要拒绝的调用数。返回 (monitor, 已收到的参数列表, 发档位的函数, until)。
class ProfileHarness:
    def __init__(self, arguments=PROFILE_ARGUMENTS, rejections=0):
        from rcl_interfaces.srv import SetParametersAtomically
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        rclpy.init(args=['--ros-args', '-r', '__ns:=/perception_profile',
                         '-p', "watched_topics:=['observations']", *arguments])
        self.monitor = importlib.import_module('usv_perception.perception_monitor').PerceptionMonitor()
        self.driver = Node('profile_driver')
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.monitor)
        self.executor.add_node(self.driver)
        self.calls, self.rejections = [], rejections

        def serve(request, response):
            self.calls.append({parameter.name: (parameter.value.type, parameter.value.double_value,
                                                parameter.value.integer_value) for parameter in request.parameters})
            response.result.successful = len(self.calls) > self.rejections
            response.result.reason = '' if response.result.successful else 'busy'
            return response

        self.service = self.driver.create_service(
            SetParametersAtomically, 'costmap/set_parameters_atomically', serve)
        self.publisher = self.driver.create_publisher(
            String, 'navigation/costmap_profile',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def request(self, name):
        self.publisher.publish(String(data=name))

    def until(self, predicate, timeout=4.):
        end = time.monotonic() + timeout
        while time.monotonic() < end and not predicate():
            self.executor.spin_once(timeout_sec=.05)
        assert predicate()

    def spin(self, seconds=.5):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=.05)

    def close(self):
        self.executor.shutdown()
        self.driver.destroy_node()
        self.monitor.destroy_node()
        rclpy.shutdown()


# 验证：收到 berth 请求后把细格的分辨率、宽、高一次原子设到代价地图节点上（宽高是整数米）；
# 收到 route 再设回航路配置；重复请求和未知档位名不产生调用。
def test_requested_costmap_profile_is_applied_to_the_costmap_node():
    from rcl_interfaces.msg import ParameterType
    harness = ProfileHarness()
    try:
        monitor = harness.monitor
        assert monitor.applied_profile == 'route'
        harness.request('berth')
        harness.until(lambda: monitor.applied_profile == 'berth')
        assert harness.calls == [{
            'resolution': (ParameterType.PARAMETER_DOUBLE, .1, 0),
            'width': (ParameterType.PARAMETER_INTEGER, 0., 100),
            'height': (ParameterType.PARAMETER_INTEGER, 0., 100)}]
        harness.request('berth')
        harness.request('fine')
        harness.spin()
        assert len(harness.calls) == 1 and monitor.applied_profile == 'berth'
        harness.request('route')
        harness.until(lambda: monitor.applied_profile == 'route')
        assert harness.calls[-1] == {
            'resolution': (ParameterType.PARAMETER_DOUBLE, 5., 0),
            'width': (ParameterType.PARAMETER_INTEGER, 0., 8500),
            'height': (ParameterType.PARAMETER_INTEGER, 0., 8500)}
        assert len(harness.calls) == 2
    finally:
        harness.close()


# 验证：代价地图节点拒绝时不认为已经切换，心跳定时器会重试直到成功。
def test_rejected_costmap_profile_change_is_retried():
    harness = ProfileHarness(rejections=2)
    try:
        harness.request('berth')
        harness.until(lambda: harness.monitor.applied_profile == 'berth')
        assert len(harness.calls) == 3
    finally:
        harness.close()


# 验证：没有靠泊档（例如 Otter）时不订阅档位请求，也不建参数服务客户端；两个档位数值相同时不必调用。
def test_missing_or_identical_berth_profile_never_calls_the_costmap_node():
    harness = ProfileHarness(arguments=['-p', 'route_costmap:=[5.0, 8500.0, 8500.0]'])
    try:
        assert harness.monitor.profile_client is None
        harness.request('berth')
        harness.spin()
        assert harness.calls == [] and harness.monitor.applied_profile == 'route'
    finally:
        harness.close()
    same = ['-p', 'route_costmap:=[0.1, 100.0, 100.0]', '-p', 'berth_costmap:=[0.1, 100.0, 100.0]']
    harness = ProfileHarness(arguments=same)
    try:
        harness.request('berth')
        harness.until(lambda: harness.monitor.applied_profile == 'berth')
        assert harness.calls == []
    finally:
        harness.close()


# 验证：档位参数不是三个正数时启动即报错。
@pytest.mark.parametrize('value', ['[0.1, 100.0]', '[0.1, 0.0, 100.0]', '[0.1, -100.0, 100.0]'])
def test_malformed_costmap_profile_is_rejected_at_startup(value):
    rclpy.init(args=['--ros-args', '-r', '__ns:=/perception_profile',
                     '-p', "watched_topics:=['observations']", '-p', 'berth_costmap:=' + value])
    try:
        with pytest.raises(ValueError, match='berth_costmap'):
            importlib.import_module('usv_perception.perception_monitor').PerceptionMonitor()
    finally:
        rclpy.shutdown()
