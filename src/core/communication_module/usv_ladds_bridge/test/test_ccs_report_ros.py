"""usv_ladds_ccs：航控的桨角、转速换成 OSJET 发到只留最新一条的通道；决策会遇记录发 COLTYP。"""
import json
import math
import time
import uuid

import pytest

rclpy = pytest.importorskip("rclpy")

from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from usv_navigation_interfaces.msg import NavigationReference, ThrusterCommand  # noqa: E402

from usv_ladds_bridge.ccs_report_node import RPM_MAX_KEYS, CcsReportNode  # noqa: E402


def spin_until(executor, predicate, timeout=4.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        executor.spin_once(timeout_sec=0.02)
        if predicate():
            return True
    return False


def test_thrust_becomes_osjet_and_encounters_become_coltyp():
    namespace = "/ccs_" + uuid.uuid4().hex[:8]
    rclpy.init(args=["--ros-args", "-p", f"navigation_namespace:={namespace}", "-p", "osjet_period:=0.2"])
    try:
        node = CcsReportNode()
        helper = rclpy.create_node("ccs_helper")
        latest, queued = [], []
        helper.create_subscription(String, "/ladds/latest_tx", lambda message: latest.append(json.loads(message.data)), 10)
        helper.create_subscription(String, "/ladds/topic_tx", lambda message: queued.append(json.loads(message.data)), 10)
        thrust = helper.create_publisher(ThrusterCommand, f"{namespace}/thrusters/vector_cmd", 1)
        reference = helper.create_publisher(NavigationReference, f"{namespace}/navigation/reference", 10)
        status = helper.create_publisher(String, f"{namespace}/navigation_status", 10)
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.add_node(helper)
        try:
            # 航控还没出命令：零油门。
            assert spin_until(executor, lambda: latest)
            assert latest[-1] == {"topic": "OSJET", "content": {"key": "0,100,0.0,0,0,100,0.0,0"}}
            assert spin_until(executor, lambda: thrust.get_subscription_count() and reference.get_subscription_count())
            reference.publish(NavigationReference(parameters_json=json.dumps({key: 1789.0 for key in RPM_MAX_KEYS})))
            spin_until(executor, lambda: node.rpm_max is not None)
            def command():
                thrust.publish(ThrusterCommand(mode=1, left_angle=math.radians(10.0), left_rpm=894.5,
                                               right_angle=math.radians(-10.0), right_rpm=-1789.0))
                return latest[-1]["content"]["key"] == "50,100,10.0,0,100,-100,-10.0,0"
            assert spin_until(executor, command)
            status.publish(String(data=json.dumps({"avoidance": {"encounters": [{"id": "b3", "situation": "HEAD_ON"}]}})))
            assert spin_until(executor, lambda: queued)
            assert queued[-1] == {"topic": "COLTYP", "content": {"key": "1,3,headon"}}
        finally:
            executor.shutdown()
            helper.destroy_node()
            node.destroy_node()
    finally:
        rclpy.shutdown()
