# 适配节点在 CCS 包里顶替航控 usv_control：跟着决策的每条参考记下任务身份，判断该跟踪、刹停、动力归零还是已经
# 到达或停住，并给出 navigation/control_report 里的任务号、参考序号、状态和完成标志。决策取消任务时要等航控回报
# "实际输出为零"才算取消成功，到达终点和 0331 刹停完成也只认航控的回报。
"""Reference bookkeeping for standing in as the decision's control peer.

The decision cancels a task only after the control peer reports zero output
for the cancelled task's reference, and it accepts arrival (``GOAL_REACHED``)
and the end of active braking (``STOPPED``) only from a control report. This
tracks the identity of the newest reference and the adapter's own verdicts so
that ``navigation/control_report`` can carry them.
"""
import json
import math

# 决策参数快照里的终点判定半径（米）；与 usv_control 判到达用的是同一个键。
GOAL_TOLERANCE_KEY = "usv_simulation.controller.goal_distance_tolerance"


# 从参考带的完整参数快照里取终点判定半径；取不到时返回 None（不判到达）。
def goal_tolerance(parameters_json):
    try:
        value = float(json.loads(parameters_json or "{}")[GOAL_TOLERANCE_KEY])
    except (ValueError, TypeError, KeyError):
        return None
    return value if math.isfinite(value) and value > 0.0 else None


# 最新参考的身份与本节点对这个任务的结论（finished 为 GOAL_REACHED 或 STOPPED）。
class ReferenceLink:
    """Identity of the newest decision reference and this adapter's verdict on it."""

    def __init__(self):
        self.planner_session = ""
        self.task_id = 0
        self.sequence = 0
        self.active = False
        self.motion_mode = ""
        self.state = ""
        self.pass_through = False
        self.goal = None
        self.finished = None
        # 收到过活动参考（有过任务）；此前决策发的空闲参考不算撤销任务。
        self.engaged = False

    # 记下一条参考：同一决策进程里序号倒退的旧参考返回 None；任务换了返回 "task"（结论清空），否则返回 "same"。
    def observe(self, message):
        session = message.planner_session
        if session == self.planner_session and message.sequence < self.sequence:
            return None
        changed = session != self.planner_session or message.task_id != self.task_id
        if changed:
            self.finished = None
        self.planner_session, self.task_id, self.sequence = session, message.task_id, message.sequence
        self.active, self.motion_mode, self.state = bool(message.active), message.motion_mode, message.state
        self.pass_through = bool(message.pass_through)
        self.goal = (message.goal.x, message.goal.y) if self.active else None
        self.engaged = self.engaged or self.active
        return "task" if changed else "same"

    # 普通导航任务还在进行（没判到达）。
    @property
    def navigating(self):
        return self.active and self.motion_mode in ("", "NAVIGATE") and self.finished is None

    # 0331 主动刹停还没停住。
    @property
    def braking(self):
        return self.active and self.motion_mode == "BRAKE" and self.finished is None

    # 动力必须归零：有过任务后决策撤销了它（取消、刹停完成、模块重启等；到达终点除外，到达后仍停船保持艏向），
    # 或本节点已判刹停完成、正等决策收尾。
    @property
    def zero_output(self):
        return (self.engaged and not self.active and self.state != "GOAL_REACHED") or self.finished == "STOPPED"

    # 普通导航的最后一段进入终点判定半径即算到达（救助艇 1 Hz 控制停不精确，不等停稳）；只在第一次判到时返回离终点的距离。
    def reach(self, x, y, tolerance):
        if not self.navigating or self.pass_through or self.goal is None or tolerance is None:
            return None
        distance = math.hypot(x - self.goal[0], y - self.goal[1])
        if distance > tolerance:
            return None
        self.finished = "GOAL_REACHED"
        return distance

    # 刹停中船速不超过 limit 节即算停住；只在第一次判到时返回 True。
    def stop_reached(self, knots, limit):
        if not self.braking or abs(knots) > limit:
            return False
        self.finished = "STOPPED"
        return True

    # 回报里的状态：已有结论时报结论，否则按刹停、跟踪、等参考。
    def report_state(self, tracking):
        if self.finished is not None:
            return self.finished
        if self.braking:
            return "BRAKING"
        return "NAVIGATING" if tracking and self.navigating else "WAITING_REFERENCE"
