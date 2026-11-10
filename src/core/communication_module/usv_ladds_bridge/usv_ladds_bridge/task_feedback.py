"""算法发布协议 0001、0234、0236、0237 的业务对象：裸 JSON，发到 LaDDS 前由 usv_ladds_tx 套 head；与 ROS 无关。"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime
import math
from typing import Optional, Sequence, Tuple

from .single_leg import KNOT_TO_METRES_PER_SECOND


# 0234、0236 的任务类型。
PATH_TRACKING = 2
POSITION_HOLD = 6
GUARDING = 7
BERTHING = 8
# 0234 taskstate 和 0236 taskState：执行中、已结束。
TASK_RUNNING = 1
TASK_FINISHED = 2
# 0237 里局部路径最多带这么多个点。
LOCAL_PATH_POINTS = 20
# 0236、0237 的路径点类型：区间起点、点线、区间终点。
POINT_START, POINT_LINE, POINT_END = 0, 1, 6


# 0001 任务接收回执：1 接收并开始执行，0 拒绝。
def make_receipt(accepted: bool) -> dict:
    return {"state": 1 if accepted else 0}


# 0234 航控任务执行情况：任务开始、每秒、结束各发。point_index 为正在前往的航点序号（从 0 起）。
def make_execution(finished: bool, task_type: int, point_index: int, track_error_alarm: bool,
                   avoiding: bool) -> dict:
    return {
        "taskstate": TASK_FINISHED if finished else TASK_RUNNING,
        "tasktype": task_type,
        "taskPointIndex": int(point_index),
        "trackErrorAlarm": int(bool(track_error_alarm)),
        "isAvoidingObstacle": int(bool(avoiding)),
    }


# 0236 航控任务反馈的路径跟踪形式（taskType=2）。一包带全部路径点，不分包；任务只走一遍，循环次数为 1。
def make_path_feedback(points: Sequence, cmd_num: int, platform: int, turn_radius: float, origin,
                       start_time: float) -> dict:
    items = []
    for number, point in enumerate(points, start=1):
        latitude, longitude, _ = origin.to_geographic(point.x, point.y)
        items.append({
            "id": number,
            "type": getattr(point, "point_type", POINT_LINE),
            "longitude": longitude,
            "latitude": latitude,
            "speed": round(point.speed_mps / KNOT_TO_METRES_PER_SECOND, 1),
            "precision": int(round(turn_radius)),
        })
    return {
        "taskState": TASK_RUNNING,
        "cmdNum": int(cmd_num),
        "platform": int(platform),
        "taskType": PATH_TRACKING,
        "pathTrackTime": int(start_time),
        "loopCount": 1,
        "totalCount": len(items),
        "uintCount": 1,
        "uintSeq": 1,
        "pathTrackCount": len(items),
        "pathTrackPoints": items,
    }


# 0236 航控任务反馈的阵位保持形式（taskType=6）。期望艏向不限制时填 361，与 0211 的值守艏向同一约定。
def make_hold_feedback(point, heading: Optional[float], cmd_num: int, platform: int, origin) -> dict:
    latitude, longitude, _ = origin.to_geographic(point.x, point.y)
    return {
        "taskState": TASK_RUNNING,
        "cmdNum": int(cmd_num),
        "platform": int(platform),
        "taskType": POSITION_HOLD,
        "expectedHeading": 361 if heading is None else heading,
        "expectedLongitude": longitude,
        "expectedLatitude": latitude,
    }


@dataclass(frozen=True)
class RouteRemaining:
    """Distance and time left on the current leg and on the whole route."""

    leg: int
    leg_voyage: float
    leg_time: float
    total_voyage: float
    total_time: float
    progress: int


# 船在 (x, y)、正前往第 index 个航点（从 0 起）时的剩余航程和航时；各段航速取该段终点的航速。
# 总完成度按 start（接任务时的船位）算起的总航程；没有 start 时只算航点之间的航程。
def route_remaining(points: Sequence, index: int, x: float, y: float,
                    start: Optional[Tuple[float, float]] = None) -> RouteRemaining:
    index = max(0, min(index, len(points) - 1))
    target = points[index]
    leg_voyage = math.hypot(target.x - x, target.y - y)
    leg_time = leg_voyage / target.speed_mps
    total_voyage, total_time = leg_voyage, leg_time
    for previous, point in zip(points[index:], points[index + 1:]):
        length = math.hypot(point.x - previous.x, point.y - previous.y)
        total_voyage += length
        total_time += length / point.speed_mps
    whole = sum(math.hypot(b.x - a.x, b.y - a.y) for a, b in zip(points, points[1:]))
    if start is not None:
        whole += math.hypot(points[0].x - start[0], points[0].y - start[1])
    progress = 100.0 * (1.0 - total_voyage / whole) if whole > 0.0 else 0.0
    return RouteRemaining(index, leg_voyage, leg_time, total_voyage, total_time,
                          int(max(0.0, min(100.0, progress))))


# 船离当前航段（前一航点或接任务时的船位 → 正前往的航点）的距离，米；第一段没有起点时返回 None。
def track_error(points: Sequence, index: int, x: float, y: float,
                start: Optional[Tuple[float, float]] = None) -> Optional[float]:
    index = max(0, min(index, len(points) - 1))
    target = points[index]
    if index > 0:
        ax, ay = points[index - 1].x, points[index - 1].y
    elif start is not None:
        ax, ay = start
    else:
        return None
    dx, dy = target.x - ax, target.y - ay
    length_squared = dx * dx + dy * dy
    if length_squared <= 0.0:
        return math.hypot(x - ax, y - ay)
    along = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / length_squared))
    return math.hypot(x - (ax + along * dx), y - (ay + along * dy))


# 局部路径均匀抽到 limit 个点以内，首尾保留。
def sample_path(path: Sequence[Tuple[float, float]], limit: int = LOCAL_PATH_POINTS) -> list:
    if len(path) <= limit:
        return list(path)
    step = (len(path) - 1) / (limit - 1)
    return [path[int(round(i * step))] for i in range(limit)]


# 0237 航路执行情况（路径跟踪时每秒一次）。path 为决策当前的局部路径（地图坐标），speed_knots 为当前航段航速。
def make_route_execution(remaining: RouteRemaining, now: datetime, path: Sequence[Tuple[float, float]],
                         speed_knots: float, origin) -> dict:
    today = now.hour * 3600 + now.minute * 60 + now.second
    sampled = sample_path(path)
    items = []
    for number, (x, y) in enumerate(sampled):
        latitude, longitude, _ = origin.to_geographic(x, y)
        kind = POINT_START if number == 0 else POINT_END if number == len(sampled) - 1 else POINT_LINE
        items.append({"type": kind, "longitude": longitude, "latitude": latitude,
                      "speed": round(speed_knots, 1)})
    return {
        "currentLeg": remaining.leg,
        "remainVoyage": int(round(remaining.leg_voyage)),
        "remainTime": int(round(remaining.leg_time)),
        "arriveTime": int(round(today + remaining.leg_time)),
        "totalRemainVoyage": int(round(remaining.total_voyage)),
        "totalRemainTime": int(round(remaining.total_time)),
        "totalArriveTime": int(round(today + remaining.total_time)),
        "totalProgress": remaining.progress,
        "count": len(items),
        "points": items,
    }
