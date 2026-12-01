"""算法发布协议 0001、0234、0236、0237、0612 的业务对象：裸 JSON，发到 LaDDS 前由 usv_ladds_tx 套 head；与 ROS 无关。"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime
import math
from typing import Optional, Sequence, Tuple

from .single_leg import KNOT_TO_METRES_PER_SECOND


# 0236 表里的任务类型（1110 版 0236 仍是这张旧表）；航路适配器内部用它区分任务种类，
# 发出的 0236 则按前端要求用与 0234 相同的新编码（2026-11-11 联调定）。
PATH_TRACKING = 2
TARGET_TRACKING = 5
POSITION_HOLD = 6
GUARDING = 7
BERTHING = 8
# 0234 的当前任务类型（1110 版改成与任务报文一致的编码，与 0236 不同）：0211 原样报它的 taskType
# （16 航渡、17 航渡-避碰关闭、20 时间航渡、80 定点值守等），0212 报 63 抵泊 / 64 离泊 / 65 靠泊
# （2026-11-12 前端定，64、65 与协议文档相反），0331 定点位控报 48 动力定位。
EXECUTION_TRACK_TARGET = 32
# 1123 版 0234 表新增 40 紧急停船：0332 刹停按这个类型报。
EXECUTION_EMERGENCY_STOP = 40
EXECUTION_DYNAMIC_POSITIONING = 48
EXECUTION_ARRIVE_BERTH = 63
EXECUTION_UNBERTH = 64
EXECUTION_BERTH = 65
# 0234、0236 的 taskState：执行中、已结束。0234 另有 3 异常结束（前端 2026-11-23 清单新增，带 errorInfo）。
TASK_RUNNING = 1
TASK_FINISHED = 2
TASK_FAILED = 3
# 0237 里局部路径最多带这么多个点。
LOCAL_PATH_POINTS = 5
# 0236、0237 的路径点类型：区间起点、点线、区间终点。
POINT_START, POINT_LINE, POINT_END = 0, 1, 6
# 0612 驾驶模式：1 有人、0 无人；当前控制权信息：1 驾驶台、2 紧急遥控器、3 集成显控台、4 便携式控制设备、
# 5 艇端显控模块、6 自主（艇端计算存储设备）、7 控制释放。
DRIVE_MODES = (0, 1)
PERMISSIONS = range(1, 8)


# 0001 任务接收回执：1 接收并开始执行，0 拒绝。
def make_receipt(accepted: bool) -> dict:
    return {"state": 1 if accepted else 0}


# 0612 推进设备权限状态（算法启动后每秒一次）：本系统不知道真实的控制权归属，按参数固定上报（默认无人、自主）。
def make_permission(platform: int, drive_mode: int, permission: int) -> dict:
    if drive_mode not in DRIVE_MODES or permission not in PERMISSIONS:
        raise ValueError("0612 driveMode must be 0 or 1 and currentPermission 1..7")
    return {"platform": int(platform), "driveMode": int(drive_mode), "currentPermission": int(permission)}


# 0012 平台状态里按航速估算的转速字段：柴油机、电机、螺旋桨左右各一。
PLATFORM_RPM_KEYS = ("dieselEngineRPML", "dieselEngineRPMR", "electricMotorRPML", "electricMotorRPMR",
                     "propellerRPM1", "propellerRPM2")
# 0012 里其余设备、软件状态字段（0 离线/未连接，1 正常/已连接，2 故障）；只有本系统自己（自主航控）报 1。
PLATFORM_STATE_KEYS = (
    "navigationState", "MRUState", "AISState", "anemometerState", "depthMeterState", "DPState", "powerState",
    "optoelectronicState", "navigationRadarState", "highPerformanceRadarState", "LiDARState",
    "autoNavigationState", "taskPlanningState", "optoelectronicSoftwareState", "targetFusionState",
    "visionEnhancementState", "swamnControlState", "shoreConnectionState", "localConnectionState",
    "remoteControlState")


# 0012 平台状态（1111(6) 版新增，每秒一条）：仿真没有真实的主机、电机、螺旋桨，转速一律按
# 25.5 × 航速（节）+ 600 估算（2026-11-11 用户定）；舵角、侧推、环境量没有来源，填 0；errorNum 0。
def make_platform_status(speed_knots: float) -> dict:
    rpm = int(round(25.5 * speed_knots + 600.0)) if math.isfinite(speed_knots) else 600
    status = {key: rpm for key in PLATFORM_RPM_KEYS}
    status.update(rudderL=0, rudderR=0, bowThruster=0, engineComb=0, dpCurrentSpeed=0, dpCurrentDir=0,
                  windSpeed=0, windDir=0, waterDepth=0, powerSupplyState=0)
    status.update({key: 0 for key in PLATFORM_STATE_KEYS})
    status["autoNavigationState"] = 1
    status.update(errorNum=0, errorInfo=[])
    return status


# 0234 航控任务执行情况：任务开始、每秒、结束各发。task_type 用 1110 版 0234 的编码（见 EXECUTION_*，
# 0211 的 0 修改航路原样报 0），point_index 为正在前往的航点序号（从 0 起）。
# error_info 非空表示任务异常结束：taskState 报 3，errorInfo 带异常说明；其余时候 errorInfo 为空串。
def make_execution(finished: bool, task_type: int, point_index: int, track_error_alarm: bool,
                   avoiding: bool, error_info: str = "") -> dict:
    if error_info:
        state = TASK_FAILED
    else:
        state = TASK_FINISHED if finished else TASK_RUNNING
    return {
        # 文档示例写成小写 taskstate、tasktype，前端按 taskState、taskType 解析（2026-11-10、11-11 联调定）。
        "taskState": state,
        "taskType": task_type,
        "taskPointIndex": int(point_index),
        "trackErrorAlarm": int(bool(track_error_alarm)),
        "isAvoidingObstacle": int(bool(avoiding)),
        "errorInfo": str(error_info),
    }


# 任务异常结束的原因（航路适配器记录里的 reason：决策状态名或适配器自己的说明，可带 "：" 后的决策细节）→ 0234 errorInfo 的中文说明。
ABORT_DESCRIPTIONS = {
    "CANCELLED": "导航被其他来源取消",
    "MODULE_RESTART": "感知或航控模块重启，任务中断",
    "CLOCK_RESET": "时钟回拨，任务中止",
    "SHUTDOWN": "决策节点关闭，任务中止",
    "INVALID_GOAL": "目标无效，任务中止",
    "STOPPING": "导航被刹停",
    "STOPPED": "导航被刹停",
    "BERTH_FAILED": "靠离泊失败",
    "TARGET_LOST": "跟踪目标丢失",
    "Navigation decision session changed": "决策模块重启，任务中断",
    "Decision session changed while submitting navigation": "决策模块重启，任务中断",
    "Navigation was restarted or replaced": "导航目标被其他来源替换，任务中断",
    "Navigation service and status reported different task IDs": "决策服务与状态的任务号不一致，任务中断",
}


# 把异常结束的原因换成 errorInfo：认识的原因给中文说明，决策带的细节原样附在后面；不认识的原样上报。
def describe_abort(reason: str) -> str:
    head, _, detail = str(reason or "").partition(": ")
    text = ABORT_DESCRIPTIONS.get(head)
    if text is None:
        return str(reason or "") or "任务异常结束（原因未知）"
    return f"{text}：{detail}" if detail else text


# 0236 航控任务反馈的路径跟踪形式。一包带全部路径点，不分包；loop_count 为循环次数（0211 的 loopCount，0 为一直循环）。
# task_state：受理时、0235 任务继续时为 1（执行中），0235 任务终止后为 2（结束）。
# task_type：协议 0236 表里路径跟踪是 2，但前端要求回 0211 下发的 taskType（如 16），由调用方传入（2026-11-11 联调定）。
def make_path_feedback(points: Sequence, cmd_num: int, platform: int, turn_radius: float, origin,
                       start_time: float, task_state: int = TASK_RUNNING,
                       task_type: int = PATH_TRACKING, loop_count: int = 1) -> dict:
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
        "taskState": int(task_state),
        "cmdNum": int(cmd_num),
        "platform": int(platform),
        "taskType": int(task_type),
        "pathTrackTime": int(start_time),
        "loopCount": int(loop_count),
        "totalCount": len(items),
        "uintCount": 1,
        "uintSeq": 1,
        "pathTrackCount": len(items),
        "pathTrackPoints": items,
    }


# 0236 航控任务反馈的轨迹跟踪形式（时间航渡）：start_time 为受理时刻（1970 年起的秒数），各点的 arriveTime 是
# 相对它的到达耗时（秒），不限定的点填全 1。task_type 与路径跟踪形式一样回 0211 下发的 taskType（20）。
ARRIVE_TIME_UNKNOWN = 0xFFFFFFFF


def make_trajectory_feedback(points: Sequence, cmd_num: int, platform: int, origin, start_time: float,
                             task_state: int = TASK_RUNNING, task_type: int = 20) -> dict:
    items = []
    for point in points:
        latitude, longitude, _ = origin.to_geographic(point.x, point.y)
        arrive = getattr(point, "arrive_time", None)
        items.append({
            "type": getattr(point, "point_type", POINT_LINE),
            "longitude": longitude,
            "latitude": latitude,
            "arriveTime": ARRIVE_TIME_UNKNOWN if arrive is None else int(round(arrive)),
        })
    return {
        "taskState": int(task_state),
        "cmdNum": int(cmd_num),
        "platform": int(platform),
        "taskType": int(task_type),
        "trajectoryTrackTime": int(start_time),
        "trajectoryTrackCount": len(items),
        "trajectoryTrackPoints": items,
    }


# 0236 航控任务反馈的阵位保持形式。期望艏向不限制时填 361，与 0211 的值守艏向同一约定。
# task_type：协议 0236 表里阵位保持是 6，航路适配器按与 0234 相同的新编码传 48（动力定位）。
def make_hold_feedback(point, heading: Optional[float], cmd_num: int, platform: int, origin,
                       task_state: int = TASK_RUNNING, task_type: int = POSITION_HOLD) -> dict:
    latitude, longitude, _ = origin.to_geographic(point.x, point.y)
    return {
        "taskState": int(task_state),
        "cmdNum": int(cmd_num),
        "platform": int(platform),
        "taskType": int(task_type),
        "expectedHeading": 361 if heading is None else heading,
        "expectedLongitude": longitude,
        "expectedLatitude": latitude,
    }


# 0236 航控任务反馈的目标跟踪形式：目标批号、跟踪距离（米）、跟踪方位（度，顺时针），都原样回 0221 下发的值；
# 0221 带了 directType（0 相对目标船头、1 真方位）时也原样带回，没带不加。
# task_type：协议 0236 表里目标跟踪是 5，航路适配器按与 0234 相同的新编码传 32。
def make_track_feedback(batch: int, distance: float, bearing: float, cmd_num: int, platform: int,
                        task_state: int = TASK_RUNNING, task_type: int = TARGET_TRACKING,
                        direct_type: Optional[int] = None) -> dict:
    feedback = {
        "taskState": int(task_state),
        "cmdNum": int(cmd_num),
        "platform": int(platform),
        "taskType": int(task_type),
        "batch": int(batch),
        "maintainDistance": distance,
        "relativeDirect": bearing,
    }
    if direct_type is not None:
        feedback["directType"] = int(direct_type)
    return feedback


# 0238 目标跟踪路径反馈（目标跟踪任务开始后每秒一次）：path 为决策当前的局部路径（地图坐标），抽到 LOCAL_PATH_POINTS 个点
# 以内；elapsed_ms 为最近一次重规划耗时（毫秒）。没有路径时 count 为 0。
def make_track_path(path: Sequence[Tuple[float, float]], elapsed_ms: float, origin, platform: int) -> dict:
    items = []
    for x, y in sample_path(path):
        latitude, longitude, _ = origin.to_geographic(x, y)
        items.append({"longitude": longitude, "latitude": latitude})
    elapsed = int(round(elapsed_ms)) if math.isfinite(elapsed_ms) and elapsed_ms > 0.0 else 0
    return {"platform": int(platform), "count": len(items), "points": items, "elapsedTime": elapsed}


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
# 给了 speed（米/秒）时各段都按它估航时：时间航渡的点不带航速，用决策当前给的航速。
def route_remaining(points: Sequence, index: int, x: float, y: float,
                    start: Optional[Tuple[float, float]] = None,
                    speed: Optional[float] = None) -> RouteRemaining:
    index = max(0, min(index, len(points) - 1))
    target = points[index]
    leg_voyage = math.hypot(target.x - x, target.y - y)
    leg_time = leg_voyage / (speed or target.speed_mps)
    total_voyage, total_time = leg_voyage, leg_time
    for previous, point in zip(points[index:], points[index + 1:]):
        length = math.hypot(point.x - previous.x, point.y - previous.y)
        total_voyage += length
        total_time += length / (speed or point.speed_mps)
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


# 0237 航路执行情况（路径跟踪时每秒一次）。path 为决策当前的局部路径（地图坐标），speed_knots 为当前航段航速，
# platform 为执行平台编码（1111 版新增，与 0236 同取法）。
def make_route_execution(remaining: RouteRemaining, now: datetime, path: Sequence[Tuple[float, float]],
                         speed_knots: float, origin, platform: int) -> dict:
    today = now.hour * 3600 + now.minute * 60 + now.second
    sampled = sample_path(path)
    items = []
    for number, (x, y) in enumerate(sampled):
        latitude, longitude, _ = origin.to_geographic(x, y)
        kind = POINT_START if number == 0 else POINT_END if number == len(sampled) - 1 else POINT_LINE
        items.append({"type": kind, "longitude": longitude, "latitude": latitude,
                      "speed": round(speed_knots, 1)})
    return {
        "platform": int(platform),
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
