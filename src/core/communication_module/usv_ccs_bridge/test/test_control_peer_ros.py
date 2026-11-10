# 适配节点顶替航控：真实决策节点能等到它的零输出确认（取消成功，换航线不再卡住），并接受它回报的到达和刹停完成。
import importlib
import json
import time

import pytest

rclpy = pytest.importorskip("rclpy")
from geometry_msgs.msg import PoseStamped  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402
from usv_ccs_bridge.protocol import encode_behavior, encode_jet  # noqa: E402
from usv_navigation_interfaces.srv import StopNavigation  # noqa: E402


# 决策、适配节点和一个服务客户端放在同一命名空间、同一执行器里；发给平台用假 _send 代替（发出的报文记在 sent）。
@pytest.fixture
def stack(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "ros_log"))
    rclpy.init(args=["--ros-args", "-r", "__ns:=/ccs_peer_test"])
    decision = importlib.import_module("usv_decision.decision").DecisionNode()
    bridge = importlib.import_module("usv_ccs_bridge.bridge_node").CcsBridgeNode()
    client = rclpy.create_node("ccs_peer_client")
    executor = SingleThreadedExecutor()
    for node in (decision, bridge, client):
        executor.add_node(node)
    sent = []
    bridge._send = lambda payload: sent.append(payload) or True
    try:
        assert spin_until(executor, lambda: decision.peers["control"].fresh(time.monotonic())), \
            "decision never saw the adapter's control heartbeat"
        yield decision, bridge, client, executor, sent
    finally:
        executor.shutdown()
        for node in (client, bridge, decision):
            node.destroy_node()
        rclpy.shutdown()


def spin_until(executor, condition, timeout=5.0):
    deadline = time.monotonic() + timeout
    while not condition() and time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.05)
    return condition()


# 真正的发送：OSJET 进只留最新一条的通道，其余进按序通道，内容都是 {"topic", "content": {"key"}}；
# 没有 usv_ladds_tx 订阅时不发、也不算已发（回报给决策的油门不变）。
def test_messages_go_to_the_ladds_channels(stack):
    decision, bridge, client, executor, sent = stack
    del bridge._send  # 恢复节点自己的 _send。
    assert bridge._send(encode_jet(30, 0.0, 30, 0.0)) is False
    received = []
    subscriptions = [client.create_subscription(String, topic, received.append, 10)
                     for topic in ("/ladds/latest_tx", "/ladds/topic_tx")]
    assert spin_until(executor, lambda: bridge.jet_pub.get_subscription_count() == 1
                      and bridge.tx_pub.get_subscription_count() == 1)
    assert bridge._send(encode_jet(30, 0.0, 30, 0.0)) is True
    assert bridge._send(encode_behavior("CA")) is True
    assert spin_until(executor, lambda: len(received) == 2)
    bodies = sorted((json.loads(message.data) for message in received), key=lambda body: body["topic"])
    assert bodies == [{"topic": "OSBHV", "content": {"key": "CA"}},
                      {"topic": "OSJET", "content": {"key": "30,100,0.0,0,30,100,0.0,0"}}]
    assert bridge.sent_counts == {"OSJET": 1, "OSBHV": 1}
    for subscription in subscriptions:
        client.destroy_subscription(subscription)


def start_task(decision, bridge, executor, x=50.0):
    message = PoseStamped()
    message.header.frame_id = decision.frame
    message.pose.position.x = x
    message.pose.orientation.w = 1.0
    decision._on_goal(message)
    assert spin_until(executor, lambda: bridge.link.navigating and bridge.link.task_id == decision.task_id)


# 换航线前的取消：决策撤销任务后适配节点马上发零油门并回报，取消服务返回成功（修复前两秒超时、一直重试）。
def test_cancel_is_confirmed_by_zero_power(stack):
    decision, bridge, client, executor, sent = stack
    start_task(decision, bridge, executor)
    bridge.sent_power = (30, 30)
    cancel = client.create_client(Trigger, "cancel_navigation")
    assert cancel.wait_for_service(timeout_sec=5.0)
    future = cancel.call_async(Trigger.Request())
    assert spin_until(executor, future.done)
    assert future.result().success, future.result().message
    assert bridge.sent_power == (0, 0)
    assert sent[-1] == encode_jet(0, 0.0, 0, 0.0)
    assert bridge.orders["task"] == "idle"


# 0331 定点位控到点后：先用喷口转到期望艏向，转到后不出力；漂出半径转向保持点再开回去，回到半径一半以内才停。
def test_position_hold_after_arrival(stack):
    decision, bridge, client, executor, sent = stack
    start_task(decision, bridge, executor, x=50.0)
    bridge.hold_target = (50.0, 0.0, 180.0)
    bridge._steer(50.0 - 0.5 * bridge.goal_tolerance, 0.0, 90.0, 0.0, 1.0)
    assert bridge.link.finished == "GOAL_REACHED" and bridge.orders["task"] == "position_hold"
    assert bridge.orders["heading"] == 180.0 and bridge.orders["knots"] == 0.0
    # 喷口右 35 度：OSJET 左正右负。
    assert bridge.orders["power"] == [15, 15] and bridge.orders["azimuth"] == [-35.0, -35.0]
    assert spin_until(executor, lambda: decision.mode == "GOAL_REACHED")
    bridge._steer(50.0, 0.0, 180.0, 0.0, 1.0)
    assert bridge.orders["power"] == [0, 0]
    bridge._steer(50.0, -300.0, 0.0, 0.0, 1.0)
    assert bridge.station.returning and (bridge.orders["heading"], bridge.orders["knots"]) == (0.0, 5.0)
    bridge._steer(50.0, -100.0, 0.0, 5.0, 1.0)
    assert bridge.station.returning and bridge.orders["knots"] == 5.0
    bridge._steer(50.0, -50.0, 0.0, 5.0, 1.0)
    assert not bridge.station.returning and bridge.orders["heading"] == 180.0
    # 撤销目标后不再保持。
    bridge._on_position_hold(String(data="{}"))
    assert bridge.hold_target is None
    bridge._steer(50.0, 0.0, 0.0, 0.0, 1.0)
    assert bridge.orders["task"] == "stopped"


# 最后一段进入终点判定半径：适配节点回报完成，决策判 GOAL_REACHED（0052 由它触发）。
def test_arrival_is_reported_to_the_decision(stack):
    decision, bridge, client, executor, sent = stack
    start_task(decision, bridge, executor, x=50.0)
    assert bridge.goal_tolerance is not None
    bridge._steer(50.0 - 0.5 * bridge.goal_tolerance, 0.0, 90.0, 0.0, 1.0)
    assert spin_until(executor, lambda: decision.mode == "GOAL_REACHED")
    assert decision.goal is None


# 0332 刹停：油门立即归零；船速降到门限以下才回报已停住，决策判 STOPPED。
def test_brake_stops_and_is_confirmed(stack):
    decision, bridge, client, executor, sent = stack
    start_task(decision, bridge, executor)
    response = decision._stop(StopNavigation.Request(request_id="stop-1"), StopNavigation.Response())
    assert response.accepted
    assert spin_until(executor, lambda: bridge.link.braking)
    bridge.sent_power = (20, 20)
    bridge._steer(10.0, 0.0, 90.0, 3.0, 1.0)
    assert bridge.link.braking and bridge.orders["task"] == "braking"
    assert bridge.sent_power == (0, 0)
    assert not spin_until(executor, lambda: decision.mode == "STOPPED", timeout=0.5)
    bridge._steer(12.0, 0.0, 90.0, 0.3, 1.0)
    assert spin_until(executor, lambda: decision.mode == "STOPPED")
