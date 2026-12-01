# 节点级测试（需要已 source 的 ROS 环境，缺 rclpy 时跳过）：用临时文件当电压传感器，验证电量折算、起航点记录与状态发布。
"""BatteryNode with a fake sensor file."""
import json
import time

import pytest

rclpy = pytest.importorskip("rclpy")
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from usv_battery.node import BatteryNode  # noqa: E402


@pytest.fixture
def node(tmp_path):
    sensor = tmp_path / "in1_input"
    sensor.write_text("11740\n")
    rclpy.init()
    instance = BatteryNode(parameter_overrides=[
        Parameter("voltage_path", value=str(sensor)), Parameter("current_path", value=str(tmp_path / "none")),
        Parameter("average_seconds", value=2.0), Parameter("sample_period", value=1.0),
        Parameter("home_file", value=str(tmp_path / "home.json"))])
    instance.sensor = sensor
    yield instance
    instance.destroy_node()
    rclpy.shutdown()


def odom(x, y):
    message = Odometry()
    message.pose.pose.position.x, message.pose.pose.position.y = x, y
    return message


def status(**fields):
    return String(data=json.dumps(fields))


# 读到电压、攒满窗口后给出电量；第一个新任务开始时记下起航点，之后的任务不改。
def test_reads_voltage_and_records_home_at_first_task(node):
    published = []
    node.status_pub.publish = lambda message: published.append(json.loads(message.data))
    node._on_odom(odom(3.0, 4.0))
    node._on_status(status(state="IDLE", goal=None, request_id=""))
    node._on_status(status(state="NAVIGATING", goal=[9, 9], request_id="a"))
    assert node.homes.home == (3.0, 4.0)
    node._on_odom(odom(50.0, 4.0))
    node._on_status(status(state="NAVIGATING", goal=[9, 9], request_id="b"))
    assert node.homes.home == (3.0, 4.0)
    for _ in range(3):
        node._tick()
        time.sleep(1.0)
    latest = published[-1]
    assert latest["voltage"] == pytest.approx(11.74)
    assert 60.0 < latest["percent"] < 70.0
    assert latest["return_state"] == "MONITOR" and latest["home"] == [3.0, 4.0]
    # 有电量后立即打第一行定时日志。
    assert node.logged_at > float("-inf")
    node._on_odom(odom(50.0, 4.0))   # the sleeps above made the last odom stale
    assert node._log_detail().startswith("，离起航点")


# 节点启动时已在跑的任务不当作起航。
def test_task_running_at_startup_is_not_home(node):
    node._on_odom(odom(80.0, 0.0))
    node._on_status(status(state="NAVIGATING", goal=[9, 9], request_id="a"))
    assert node.homes.home is None


# 传感器读不到时报错误、不给电量，不触发返航。
def test_missing_sensor_never_triggers(node):
    node.sensor.unlink()
    node._tick()
    assert node.voltage is None and "读电压失败" in node.sensor_error
    assert node.guard.state == "MONITOR"
