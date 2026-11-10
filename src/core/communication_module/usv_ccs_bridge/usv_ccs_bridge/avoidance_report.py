# 把决策状态里的避碰机动换成平台要的 OSBHV（CA 开始避让、RV 开始复航）和 OSCA（避让时机、改向角、复航时机）。
"""Turn the decision's avoidance summary into OSBHV and OSCA reports.

The decision publishes its avoidance state in ``navigation_status`` (key
``avoidance``): whether a manoeuvre is active, its start time, the alteration
(degrees, starboard positive), the speed factor, the mode (``offset`` for the
turn-out / parallel leg, ``dwa_return`` for the smooth return) and the map
points where the return starts (``waypoint``) and where the route is rejoined
(``rejoin``). A new manoeuvre (new start time) is reported once as ``OSCA``
(start now, the alteration, the estimated seconds until the return starts)
followed by ``OSBHV`` CA; the return is reported once as ``OSBHV`` RV when the
mode changes to the return, the vessel reaches the return point, or the
manoeuvre ends without either.
"""
import math

from . import protocol

NORMAL, AVOIDING, RESUMING = "NN", "CA", "RV"


# 一条机动的上报状态机；update 返回这一拍要发的报文（protocol.Message 列表）。
class AvoidanceReporter:
    def __init__(self, arrive_distance=60.0, min_speed=0.5):
        self.arrive_distance = float(arrive_distance)
        self.min_speed = float(min_speed)
        self.phase = NORMAL
        self.started = None
        self.events = []

    def reset(self):
        self.phase, self.started = NORMAL, None

    # summary 为决策状态的 avoidance 段（可为 None），own 为本船地图坐标 (x, y)，speed 为对地航速（米/秒）。
    def update(self, summary, own, speed):
        out = []
        detail = (summary or {}).get("maneuver_detail") if (summary or {}).get("active") else None
        if detail is None:
            if self.phase == AVOIDING:
                out.append(self._behavior(RESUMING, "manoeuvre ended"))
            self.phase, self.started = NORMAL, None
            return out
        mode = detail.get("mode", "offset")
        started = detail.get("started")
        if mode == "dwa_return":
            # 回航线：针对这次避让的收尾（开始时刻沿用原机动）报复航；单纯偏离航线后的回归不报。
            if self.phase == AVOIDING:
                out.append(self._behavior(RESUMING, "returning to the route"))
            return out
        if started != self.started:
            self.started = started
            out.append(self._avoidance(detail, own, speed))
            out.append(self._behavior(AVOIDING, "new manoeuvre"))
            return out
        waypoint = detail.get("waypoint")
        if self.phase == AVOIDING and waypoint and own is not None and self._past(own, waypoint, detail.get("rejoin")):
            out.append(self._behavior(RESUMING, "return point reached"))
        return out

    # 已到回归起点：离它不到 arrive_distance，或已越过它（沿回归点 → 回航线点方向）。
    def _past(self, own, waypoint, rejoin):
        dx, dy = own[0] - waypoint[0], own[1] - waypoint[1]
        if math.hypot(dx, dy) <= self.arrive_distance:
            return True
        if rejoin:
            ax, ay = rejoin[0] - waypoint[0], rejoin[1] - waypoint[1]
            return ax * dx + ay * dy > 0.0 and math.hypot(ax, ay) > 1e-6
        return False

    def _avoidance(self, detail, own, speed):
        alteration = float(detail.get("offset_deg") or 0.0)
        waypoint = detail.get("waypoint")
        resume = 0.0
        if waypoint and own is not None:
            pace = max(speed * float(detail.get("speed_factor") or 1.0), self.min_speed)
            resume = math.hypot(waypoint[0] - own[0], waypoint[1] - own[1]) / pace
        self.events.append(dict(kind="OSCA", alteration=round(alteration, 1), resume=int(round(resume))))
        return protocol.encode_avoidance(0, alteration, resume)

    def _behavior(self, mode, why):
        self.phase = mode
        self.events.append(dict(kind="OSBHV", mode=mode, why=why))
        return protocol.encode_behavior(mode)
