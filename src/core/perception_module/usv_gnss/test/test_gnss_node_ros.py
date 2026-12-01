# 节点级测试（需要已 source 的 ROS 环境，缺 rclpy 时跳过）：用伪终端代替串口，验证读行、发布 odom 与 TF 坐标系、断线重连。
"""GnssOdometryNode against a pseudo-terminal standing in for the receiver."""
import math
import os
import time

import pytest

rclpy = pytest.importorskip("rclpy")
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402

from usv_gnss.node import GnssOdometryNode  # noqa: E402


def sentence(body):
    checksum = 0
    for character in body:
        checksum ^= ord(character)
    return f"${body}*{checksum:02X}\r\n".encode()


@pytest.fixture
def pty():
    master, slave = os.openpty()
    path = os.ttyname(slave)
    yield master, path
    for fd in (master, slave):
        try:
            os.close(fd)
        except OSError:
            pass


@pytest.fixture
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def make_node(path, **overrides):
    parameters = [Parameter("port", value=path), Parameter("origin_latitude", value=30.5453),
                  Parameter("origin_longitude", value=114.392931)]
    parameters += [Parameter(name, value=value) for name, value in overrides.items()]
    return GnssOdometryNode(namespace="otter", parameter_overrides=parameters)


def read_until(node, predicate, timeout=2.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        node._read()
        if predicate():
            return True
        time.sleep(0.02)
    return False


# 室内无定位语句：串口已打开、计数增加，但不发 odom，原因写在状态里。
def test_no_fix_withholds_odometry(pty, ros):
    master, path = pty
    node = make_node(path)
    try:
        assert read_until(node, lambda: node.reader is not None)
        os.write(master, b"$GNRMC,,V,,,,,,,,,,N,V*37\r\n$GPTRA,-00001.00,0.00,0.00,0.00,0,00,0.00,0000*52\r\n")
        assert read_until(node, lambda: node.counters["tra"] == 1)
        status = node.status()
        assert status["port_open"] and not status["odometry"]
        assert "RMC invalid" in status["reason"]
        assert node.counters["rmc"] == 1
    finally:
        node.destroy_node()


# 有效定位 + 固定解艏向：odom 坐标系与 fake_localization 一致，朝东 2 m/s 时 u = 2。
def test_fix_and_heading_publish_odometry(pty, ros):
    master, path = pty
    node = make_node(path)
    listener = rclpy.create_node("gnss_listener")
    received = []
    listener.create_subscription(Odometry, "/otter/odom", received.append, 10)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(listener)
    try:
        assert read_until(node, lambda: node.reader is not None)
        speed_knots = 2.0 * 3600.0 / 1852.0
        os.write(master, sentence(f"GNRMC,031500.00,A,3032.718,N,11423.57586,E,{speed_knots:.4f},90.0,181126,,,R,V"))
        os.write(master, sentence("GPTRA,031500.00,90.00,0.00,0.00,4,20,1.00,0000"))
        assert read_until(node, lambda: node.counters["tra"] == 1 and node.counters["rmc"] == 1)
        node._publish()
        deadline = time.monotonic() + 2.0
        while not received and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)
        assert received, "no odometry received"
        odom = received[-1]
        assert (odom.header.frame_id, odom.child_frame_id) == ("otter/odom", "otter/base_link")
        assert odom.twist.twist.linear.x == pytest.approx(2.0, abs=1e-3)
        assert odom.twist.twist.linear.y == pytest.approx(0.0, abs=1e-3)
        yaw = 2.0 * math.atan2(odom.pose.pose.orientation.z, odom.pose.pose.orientation.w)
        assert yaw == pytest.approx(0.0, abs=1e-6)
        assert node.status()["odometry"]
    finally:
        executor.shutdown()
        listener.destroy_node()
        node.destroy_node()


# 对端关闭（模拟拔掉 USB）：读出错后关闭串口，状态显示未打开，之后按周期重试。
def test_port_loss_closes_and_retries(pty, ros):
    master, path = pty
    node = make_node(path, reconnect_period=0.2)
    try:
        assert read_until(node, lambda: node.reader is not None)
        os.close(master)
        assert read_until(node, lambda: node.reader is None)
        assert not node.status()["port_open"]
    finally:
        node.destroy_node()


def test_half_origin_is_rejected(ros):
    with pytest.raises(ValueError):
        GnssOdometryNode(parameter_overrides=[Parameter("origin_latitude", value=30.0)])
