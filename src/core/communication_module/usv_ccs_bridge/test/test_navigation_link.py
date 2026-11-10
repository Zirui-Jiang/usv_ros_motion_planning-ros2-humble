# 适配节点顶替航控时的参考记账：任务身份、油门归零、到达与刹停的判定。
import json
from types import SimpleNamespace

from usv_ccs_bridge.navigation_link import GOAL_TOLERANCE_KEY, ReferenceLink, goal_tolerance


def reference(task_id=1, sequence=1, active=True, motion_mode="NAVIGATE", state="NAVIGATING", pass_through=False,
              goal=(100.0, 0.0), session="planner"):
    return SimpleNamespace(planner_session=session, task_id=task_id, sequence=sequence, active=active,
                           motion_mode=motion_mode, state=state, pass_through=pass_through,
                           goal=SimpleNamespace(x=goal[0], y=goal[1]))


def test_goal_tolerance_comes_from_the_parameter_snapshot():
    assert goal_tolerance(json.dumps({GOAL_TOLERANCE_KEY: 20.0})) == 20.0
    assert goal_tolerance(json.dumps({GOAL_TOLERANCE_KEY: 0.0})) is None
    assert goal_tolerance("{}") is None
    assert goal_tolerance("not json") is None


# 决策启动时的空闲参考不算撤销任务；有过任务后被取消才要求油门归零，到达终点不要求。
def test_zero_output_only_after_a_task_is_withdrawn():
    link = ReferenceLink()
    assert link.observe(reference(task_id=0, active=False, state="IDLE")) == "task"
    assert not link.zero_output
    assert link.observe(reference(task_id=1)) == "task"
    assert link.navigating and not link.zero_output
    assert link.observe(reference(task_id=2, sequence=2, active=False, state="CANCELLED")) == "task"
    assert link.zero_output and not link.navigating
    link.observe(reference(task_id=3, sequence=3))
    link.observe(reference(task_id=4, sequence=4, active=False, state="GOAL_REACHED"))
    assert not link.zero_output


# 同一决策进程里序号倒退的旧参考不改身份；决策重启（会话变了）即使序号小也接受。
def test_old_references_are_ignored():
    link = ReferenceLink()
    link.observe(reference(task_id=3, sequence=10))
    assert link.observe(reference(task_id=2, sequence=9)) is None
    assert (link.task_id, link.sequence) == (3, 10)
    assert link.observe(reference(task_id=3, sequence=11)) == "same"
    assert link.observe(reference(task_id=0, sequence=1, session="restarted")) == "task"


# 最后一段进入判定半径即判到达，只判一次；中间航点（pass_through）不判；换任务后结论清空。
def test_arrival_on_the_final_leg_only():
    link = ReferenceLink()
    link.observe(reference(pass_through=True))
    assert link.reach(95.0, 0.0, 20.0) is None
    link.observe(reference(sequence=2))
    assert link.reach(70.0, 0.0, 20.0) is None
    assert link.reach(85.0, 0.0, 20.0) == 15.0
    assert link.finished == "GOAL_REACHED" and link.report_state(True) == "GOAL_REACHED"
    assert link.reach(90.0, 0.0, 20.0) is None
    assert not link.zero_output
    link.observe(reference(task_id=2, sequence=3))
    assert link.finished is None and link.report_state(True) == "NAVIGATING"


# 0332 刹停：降到门限以下判停住并要求油门归零；回报状态依次为 BRAKING、STOPPED。
def test_braking_reports_stopped_below_the_speed_limit():
    link = ReferenceLink()
    link.observe(reference(motion_mode="BRAKE", state="STOPPING"))
    assert link.braking and link.report_state(False) == "BRAKING"
    assert not link.stop_reached(2.0, 0.5)
    assert link.stop_reached(-0.4, 0.5)
    assert link.zero_output and link.report_state(False) == "STOPPED"
    assert not link.stop_reached(0.1, 0.5)
    assert link.observe(reference(sequence=2, motion_mode="BRAKE", state="STOPPING")) == "same"
    assert link.finished == "STOPPED"
