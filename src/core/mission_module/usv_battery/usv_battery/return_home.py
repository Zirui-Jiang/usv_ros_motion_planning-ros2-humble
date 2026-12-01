# 低电量自动返航的状态机（与 ROS 解耦）：电量跌到阈值后先取消当前任务，再把起航点作为目标下发，跟到到达为止。
"""Low battery return-to-home decisions, independent of ROS.

The node feeds the latest navigation status, boat position, home and averaged
charge once per tick; ``step`` answers with at most one service action. The
trigger latches: once the pack has fallen to the return threshold the boat
goes home even if the voltage recovers when the load drops. A task that the
operator sends after the return has started wins (state OVERRIDDEN): the node
does not fight the front end, it only keeps warning.
"""
import math
from dataclasses import dataclass

# 决策正在执行任务、要先取消才能下发新目标的判据之一：主动刹停（0332）中不能取消，只能等。
BRAKE_MODE = "BRAKE"
# 返航任务被这些状态结束时重新下发（模块重启、时钟回拨等非人为原因）；人为取消（CANCELLED）不再重发。
RETRY_STATES = frozenset({"MODULE_RESTART", "CLOCK_RESET", "SHUTDOWN", "INVALID_GOAL"})
# 服务调用超过这个秒数没回复就当失败（取消要等航控确认零推力，正常 2 秒内）。
CALL_TIMEOUT = 20.0


@dataclass
class ReturnConfig:
    warn_percent: float = 30.0
    return_percent: float = 20.0
    arrive_radius: float = 5.0      # m; already this close to home counts as returned
    retry_interval: float = 5.0     # s between repeated cancel / navigate attempts


@dataclass
class Action:
    kind: str                       # "cancel" or "navigate"
    x: float = 0.0
    y: float = 0.0


# 返航状态机：MONITOR → LOW（已触发、等取消或下发）→ RETURNING → RETURNED；中途被人接管为 OVERRIDDEN。
class ReturnHome:
    def __init__(self, config):
        if not 0.0 <= config.return_percent <= config.warn_percent <= 100.0:
            raise ValueError("need 0 <= return_percent <= warn_percent <= 100")
        self.config = config
        self.state = "MONITOR"
        self.reason = ""
        self.request_id = ""
        self.task_id = -1
        self.seen_ours = False
        self.next_try = float("-inf")
        self.pending = False        # a service call is in flight
        self.pending_at = float("-inf")

    @property
    def triggered(self):
        return self.state != "MONITOR"

    # 每拍调用一次；返回需要发起的服务调用，或 None。percent 为 None 表示没有可信电量（传感器缺失或窗口没攒满）。
    def step(self, now, percent, status, pose, home):
        if self.state == "MONITOR":
            if percent is None or percent > self.config.return_percent:
                return None
            self._set("LOW", f"电量 {percent:.0f}% ≤ {self.config.return_percent:g}%，开始返航")
        if self.state in ("RETURNED", "OVERRIDDEN"):
            return None
        if self.state == "RETURNING":
            self._watch_return(status)
            return None
        # LOW: get the decision idle, then submit the home goal.
        if self.pending and now - self.pending_at > CALL_TIMEOUT:
            self.call_failed("服务调用超时没有回复，重试")
        if self.pending or now < self.next_try:
            return None
        if home is None:
            self.reason = "没有起航点，无法返航（还没执行过任务，也没有手动设定）"
            return None
        if pose is None:
            self.reason = "没有船位（GNSS 无效），等定位恢复后返航"
            return None
        if status is None:
            self.reason = "收不到导航状态（决策节点没在跑？）"
            return None
        busy = status.get("goal") is not None or status.get("motion_mode") == BRAKE_MODE
        if not busy and math.hypot(pose[0] - home[0], pose[1] - home[1]) <= self.config.arrive_radius:
            self._set("RETURNED", "已在起航点附近，无需返航")
            return None
        self.next_try = now + self.config.retry_interval
        if status.get("motion_mode") == BRAKE_MODE:
            self.reason = "正在主动刹停（0332），刹停结束后返航"
            return None
        self.pending, self.pending_at = True, now
        if busy:
            self.reason = "取消当前任务"
            return Action("cancel")
        self.reason = "下发返航目标"
        return Action("navigate", float(home[0]), float(home[1]))

    # 取消调用的结果：成功后下一拍立即下发返航目标。
    def cancel_done(self, success, message=""):
        self.pending = False
        if success:
            self.next_try = float("-inf")
        else:
            self.reason = f"取消失败，稍后重试：{message}"

    # 返航目标下发的结果：受理后进入 RETURNING 并记下请求号，被拒（如 BUSY）则稍后重试。
    def navigate_done(self, request_id, accepted, task_id=-1, message=""):
        self.pending = False
        if accepted:
            self.request_id, self.task_id, self.seen_ours = request_id, task_id, False
            self._set("RETURNING", f"返航中（任务 {task_id}）")
        else:
            self.reason = f"返航目标被拒，稍后重试：{message}"

    # 服务调用没回应或服务不在：解除挂起，按重试间隔再来。
    def call_failed(self, message):
        self.pending = False
        self.reason = message

    def _watch_return(self, status):
        if status is None:
            return
        ours = status.get("request_id") == self.request_id
        if ours:
            self.seen_ours = True
        elif not self.seen_ours:
            return  # status published before the return goal was accepted
        state = status.get("state")
        if ours and state == "GOAL_REACHED":
            self._set("RETURNED", "已回到起航点")
        elif status.get("motion_mode") == BRAKE_MODE or state in ("STOPPING", "STOPPED"):
            self._set("OVERRIDDEN", "返航途中收到刹停（0332），停下（不再自动返航）")
        elif not ours and status.get("goal") is not None:
            self._set("OVERRIDDEN", "返航途中收到新任务，按新任务执行（不再自动返航）")
        elif ours and status.get("goal") is None and state == "CANCELLED":
            self._set("OVERRIDDEN", "返航被人工取消（不再自动返航）")
        elif ours and status.get("goal") is None and state in RETRY_STATES:
            self._set("LOW", f"返航任务中断（{state}），重新下发")
            self.next_try = float("-inf")

    def _set(self, state, reason):
        self.state, self.reason = state, reason
