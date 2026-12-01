# 节点级测试（需要已 source 的 ROS 环境，缺 rclpy 时跳过）：dry_run 下不碰硬件，验证订阅、超时和退出写中位。
"""ThrusterPwmNode behaviour in dry-run mode."""
import time

import pytest

rclpy = pytest.importorskip("rclpy")
from rclpy.parameter import Parameter  # noqa: E402
from std_msgs.msg import Float32  # noqa: E402

from usv_thruster_pwm.node import ThrusterPwmNode  # noqa: E402


@pytest.fixture
def node():
    rclpy.init()
    instance = ThrusterPwmNode(parameter_overrides=[
        Parameter("dry_run", value=True), Parameter("arm_time", value=0.0),
        Parameter("command_timeout", value=0.2)])
    yield instance
    instance.destroy_node()
    rclpy.shutdown()


# 两路命令到达后输出对应脉宽（未开倒车时负命令为中位）；停发超过超时后两路回中位。
def test_dry_run_node_forwards_commands_and_times_out(node):
    node._on_command("left", Float32(data=0.5))
    node._on_command("right", Float32(data=-0.5))
    node._tick()
    assert node.state == "ACTIVE"
    assert node.pulses == (pytest.approx(1750.0), 1500.0)
    time.sleep(0.3)
    node._tick()
    assert node.state == "STALE"
    assert node.pulses == (1500.0, 1500.0)


# 左右通道相同时拒绝启动。
def test_same_channel_for_both_sides_is_rejected():
    rclpy.init()
    try:
        with pytest.raises(ValueError):
            ThrusterPwmNode(parameter_overrides=[
                Parameter("dry_run", value=True), Parameter("left_channel", value=0),
                Parameter("right_channel", value=0)])
    finally:
        rclpy.shutdown()
