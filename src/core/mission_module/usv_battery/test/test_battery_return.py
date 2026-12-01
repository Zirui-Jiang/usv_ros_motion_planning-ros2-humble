# 低电量返航状态机测试：触发、先取消再下发、到达、被接管、中断重发。
"""ReturnHome state machine."""
from usv_battery.return_home import ReturnConfig, ReturnHome

HOME = (0.0, 0.0)
FAR = (100.0, 50.0)
IDLE = {"state": "IDLE", "goal": None, "motion_mode": "NAVIGATE", "request_id": "old"}
BUSY = {"state": "NAVIGATING", "goal": [100.0, 0.0], "motion_mode": "NAVIGATE", "request_id": "front-1"}


def make():
    return ReturnHome(ReturnConfig(warn_percent=30.0, return_percent=20.0, arrive_radius=5.0, retry_interval=5.0))


# 电量高于阈值或没有可信电量时不动作。
def test_no_action_above_threshold_or_without_reading():
    guard = make()
    assert guard.step(0.0, 50.0, BUSY, FAR, HOME) is None
    assert guard.step(1.0, None, BUSY, FAR, HOME) is None
    assert guard.state == "MONITOR"


# 有任务时先取消，取消成功后下发起航点，受理后进入返航，到达后结束。
def test_cancels_running_task_then_goes_home():
    guard = make()
    action = guard.step(0.0, 19.0, BUSY, FAR, HOME)
    assert action.kind == "cancel" and guard.state == "LOW"
    assert guard.step(1.0, 19.0, BUSY, FAR, HOME) is None      # still waiting for the reply
    guard.cancel_done(True)
    action = guard.step(2.0, 19.0, IDLE, FAR, HOME)
    assert (action.kind, action.x, action.y) == ("navigate", 0.0, 0.0)
    guard.navigate_done("battery-return-1", True, 7)
    assert guard.state == "RETURNING"
    # A status published before acceptance must not end the return.
    guard.step(3.0, 19.0, {"state": "STOPPED", "goal": None, "request_id": "old"}, FAR, HOME)
    assert guard.state == "RETURNING"
    going = {"state": "NAVIGATING", "goal": [0.0, 0.0], "request_id": "battery-return-1"}
    guard.step(4.0, 25.0, going, FAR, HOME)    # voltage recovers: stays latched
    assert guard.state == "RETURNING"
    guard.step(60.0, 18.0, {"state": "GOAL_REACHED", "goal": None, "request_id": "battery-return-1"}, HOME, HOME)
    assert guard.state == "RETURNED"
    assert guard.step(61.0, 10.0, IDLE, FAR, HOME) is None


# 空闲时直接下发；已在起航点附近则不返航。
def test_idle_boat_goes_home_or_is_already_there():
    guard = make()
    assert guard.step(0.0, 15.0, IDLE, FAR, HOME).kind == "navigate"
    near = make()
    assert near.step(0.0, 15.0, IDLE, (3.0, 0.0), HOME) is None
    assert near.state == "RETURNED"


# 没有起航点、没有船位、刹停中都只等待并说明原因。
def test_waits_without_home_position_or_during_brake():
    guard = make()
    assert guard.step(0.0, 15.0, IDLE, FAR, None) is None and "起航点" in guard.reason
    assert guard.step(1.0, 15.0, IDLE, None, HOME) is None and "船位" in guard.reason
    brake = dict(IDLE, motion_mode="BRAKE", state="BRAKING")
    assert guard.step(2.0, 15.0, brake, FAR, HOME) is None and "刹停" in guard.reason
    assert guard.step(3.0, 15.0, IDLE, FAR, HOME) is None      # retry interval
    assert guard.step(8.0, 15.0, IDLE, FAR, HOME).kind == "navigate"


# 被拒按间隔重试；调用一直没回复时超时解除。
def test_rejection_and_timeout_retry():
    guard = make()
    guard.step(0.0, 15.0, IDLE, FAR, HOME)
    guard.navigate_done("r1", False, message="BUSY")
    assert guard.state == "LOW"
    assert guard.step(1.0, 15.0, IDLE, FAR, HOME) is None
    assert guard.step(5.0, 15.0, IDLE, FAR, HOME).kind == "navigate"
    assert guard.step(30.0, 15.0, IDLE, FAR, HOME).kind == "navigate"   # previous call never answered


# 返航中收到新任务、人工取消或 0332 刹停：让给操作员，不再自动返航。
def test_operator_override_wins():
    for status in ({"state": "NAVIGATING", "goal": [5.0, 5.0], "request_id": "front-2"},
                   {"state": "CANCELLED", "goal": None, "request_id": "r"},
                   {"state": "BRAKING", "goal": None, "motion_mode": "BRAKE", "request_id": "stop-1"}):
        guard = make()
        guard.step(0.0, 15.0, IDLE, FAR, HOME)
        guard.navigate_done("r", True, 3)
        guard.step(1.0, 15.0, {"state": "NAVIGATING", "goal": [0.0, 0.0], "request_id": "r"}, FAR, HOME)
        guard.step(2.0, 15.0, status, FAR, HOME)
        assert guard.state == "OVERRIDDEN"


# 航控重启等非人为中断：回到 LOW 并立即重发。
def test_module_restart_resubmits():
    guard = make()
    guard.step(0.0, 15.0, IDLE, FAR, HOME)
    guard.navigate_done("r", True, 3)
    guard.step(1.0, 15.0, {"state": "MODULE_RESTART", "goal": None, "request_id": "r"}, FAR, HOME)
    assert guard.state == "LOW"
    assert guard.step(1.5, 15.0, IDLE, FAR, HOME).kind == "navigate"
