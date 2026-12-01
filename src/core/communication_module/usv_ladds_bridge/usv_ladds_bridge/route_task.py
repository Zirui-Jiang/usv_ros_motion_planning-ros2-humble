"""Pure parsing for an ordered LaDDS multi-waypoint route."""

from __future__ import annotations

from dataclasses import dataclass
import hashlib
import json
import math
from typing import Optional, Tuple

from common.geodesy import GeoReference, heading_to_yaw

from .keepout import parse_keepouts
from .single_leg import (
    KNOT_TO_METRES_PER_SECOND,
    _required,
    _require_exact_integer,
    _require_finite_number,
)


# 0211 任务类型（算法协议 1110 版）：16 航渡、17 航渡-避碰关闭、20 航渡-轨迹跟踪（时间航渡）、80 定点值守。
# 1110 版从 0211 表里去掉的 0 修改航路、18（0x12）巡逻仍照收：0234 的任务类型表里还有这两项。
MODIFY_ROUTE, TRANSIT, TRANSIT_NO_AVOIDANCE, PATROL, TIMED_TRANSIT, GUARD = 0, 16, 17, 18, 20, 80
ROUTE_TASK_TYPES = (MODIFY_ROUTE, TRANSIT, TRANSIT_NO_AVOIDANCE, PATROL, TIMED_TRANSIT, GUARD)
# 路径点类型：直线段的点（区间起点、点线、区间终点）照常走；圆切点、弧切点（2~5）和虚点（7、8）本版本走不了，拒收。
LINE_POINT_TYPES = (0, 1, 6)
# 航点 type 为 null 时的告警开头。
UNTYPED_POINT_WARNING = "航点 type 为 null，按点线（1）处理"
# 定点值守的值守中心点，只在 0x50 任务里有效。
GUARD_CENTER_POINT = 9
# 值守艏向 361 表示不限制。
GUARD_HEADING_FREE = 361
# 值守类型（1110 版新增，只对 80 有意义）：1 绕圆值守（以值守中心为圆心、guardingRadius 为半径绕圈）、
# 2 随漂值守（到点后零推力随漂，漂出 guardingRadius 就开回值守中心）。没带或不认识时按定点值守保持位置。
GUARD_CIRCLE, GUARD_DRIFT = 1, 2
GUARD_TYPE_NAMES = {GUARD_CIRCLE: "绕圆值守", GUARD_DRIFT: "随漂值守"}
PATROL_WARNING = "巡逻任务（0x12）暂按一次性航渡执行：走完最后一个点就结束，不循环"
# 航渡结束后的行为 endType（只对航渡 16、17 有意义）：1 转随漂值守（到点后不控船，漂出 guardingRadius 就开回终点）、
# 2 转定点位控（在终点保持位置，艏向不限制）、3 正常结束。没带或不认识时按正常结束。
END_DRIFT, END_HOLD, END_NORMAL = 1, 2, 3
END_GUARD_TYPES = (END_DRIFT, END_HOLD)
END_TYPE_NAMES = {END_DRIFT: "随漂值守", END_HOLD: "定点位控"}
# 循环寻迹 loopCount（只对航渡 16 有意义）：整条航线走几遍，0 为一直循环；没带时走一遍。循环时航点数的上限（决策的必经点上限 255 减 1）。
LOOP_MAX_POINTS = 254
NO_AVOIDANCE_WARNING = "航渡-避碰关闭（17）按航渡执行：本分支没有动态避碰；0141 目标仍画进代价地图、照样绕开"
# 时间航渡（20）路径点的 time：到达耗时，相对开始时间的秒数，精度 1 秒，4 字节无符号全 1 表示未知。
# 开始时间取本系统受理任务的时刻。这类任务不看 speed，其余任务不看 time；不用的字段前端置 0（2026-11-11 用户定）。
ARRIVE_TIME_UNKNOWN = 0xFFFFFFFF
# 航路修改（0）时新航线的点离原航线同序号的点在这个距离（米）以内算没改；同一经纬度换算出的坐标完全相同。
MODIFY_MATCH_TOLERANCE = 1.0


@dataclass(frozen=True)
class RouteWaypoint:
    """One validated required point in ENU and its inbound segment speed."""

    x: float
    y: float
    speed_knots: float
    speed_mps: float
    # 报文里的路径点类型，0236 原样上报。
    point_type: int = 1
    # 时间航渡（taskType 20）的到达耗时，相对任务开始的秒数；未知（全 1、0 或没带）和其余任务为 None。
    # 时间航渡的点不看航速，speed_knots、speed_mps 为 0。
    arrive_time: Optional[float] = None


# 0212 矢量靠离泊的泊位：operation 为 BERTH（靠泊）或 UNBERTH（离泊）；x/y 为靠好时船心的 ENU 坐标（米），
# yaw 为 ROS yaw（弧度）：靠泊是靠好时的艏向，离泊是到离泊点后要转到的艏向；离泊报文没给 berthHeading 时为 None，
# 由航路适配器换成船的当前艏向（到点不转）。
# 泊前点/离泊点仍放在 RouteTask.points[0]。
@dataclass(frozen=True)
class BerthTarget:
    """Berthed pose of a 0212 task executed by vector translation."""

    operation: str
    x: float
    y: float
    yaw: float | None
    # 离泊报文不给泊位中心时为 True：x、y 无意义，航路适配器受理时换成船的当前位置。
    at_vessel: bool = False


@dataclass(frozen=True)
class RouteTask:
    """One immutable, ordered route received in a single 0211 packet."""

    travel_id: int
    sender: Optional[int]
    points: Tuple[RouteWaypoint, ...]
    fingerprint: str
    wrapped: bool
    task_type: int = 16
    # 报文头的 recvPlatform（执行平台），0236 上报；报文没带时为 None。0331 优先用报文里的 platform。
    platform: Optional[int] = None
    # 0331 定点位控：期望艏向（真北顺时针度，None 为不限制）和命令流水号。
    hold_heading: Optional[float] = None
    cmd_num: Optional[int] = None
    # 报文 areas 里的禁航区（地图坐标多边形）；执行时画进障碍栅格。
    keepouts: tuple = ()
    guard_heading: Optional[float] = None
    # 0211 的值守类型 guardingType（1 绕圆、2 随漂）；没带时为 None，按定点值守保持。
    guard_type: Optional[int] = None
    # 绕圆半径或随漂允许半径（米，取自 guardingRadius）；没带时为 None，由航路适配器换成默认值。
    guard_radius: Optional[float] = None
    # 航渡（16、17）的 endType：1 结束后转随漂值守、2 转定点位控；正常结束（3）、没带和其余任务为 None。
    end_type: Optional[int] = None
    # 循环寻迹的遍数（loopCount）：0 为一直循环，1 为只走一遍。
    loop_count: int = 1
    warnings: Tuple[str, ...] = ()
    protocol: str = "0211"
    task_finish: int = 1
    # 只有带泊位中心和泊位艏向的 0212 才有值，此时走决策的靠离泊服务而不是航路服务。
    berth: Optional[BerthTarget] = None
    # 应用端下发任务带的 taskId（任务编号）；这次任务的反馈（0001、0234、0236、0237、0052、0053）原样带回。
    # 没带时为 None，反馈不加这一项。
    echo_task_id: Optional[object] = None
    # 只有 0221 目标跟踪才有值（track_task.TrackOrder），此时走决策的目标跟踪服务；points 里是一个占位点。
    track: Optional[object] = None

    @property
    def guard_on_arrival(self) -> bool:
        return self.protocol not in ("0212", "0221") and (self.task_type == 80 or self.end_type in END_GUARD_TYPES)

    # 时间航渡：按各点的到达耗时走，不看航速。
    @property
    def timed(self) -> bool:
        return self.protocol == "0211" and self.task_type == TIMED_TRANSIT

    @property
    def identity(self) -> Tuple[Optional[int], int]:
        """Route identity only; each received command gets its own execution ID."""
        return (self.sender, self.travel_id)

    # LegBook and status formatting historically consume a single target through
    # these properties. Keep that boundary compatible while the record holds the
    # full immutable route in ``points``.
    @property
    def x(self) -> float:
        return self.points[0].x

    @property
    def y(self) -> float:
        return self.points[0].y

    @property
    def speed_knots(self) -> float:
        return self.points[0].speed_knots

    @property
    def speed_mps(self) -> float:
        return self.points[0].speed_mps


# 解开 JSON 和外壳，返回 (业务对象, 报文头或 None, 是否带外壳)；文档的 JSON 只写了 content，head 可有可无。
def _load_task(text: str, kind: str) -> Tuple[dict, Optional[dict], bool]:
    try:
        root = json.loads(text)
    except (json.JSONDecodeError, TypeError, ValueError) as exc:
        raise ValueError(f"invalid {kind} JSON: {exc}") from exc
    if type(root) is not dict:
        raise ValueError(f"{kind} JSON root must be an object")
    wrapped = "content" in root
    head = root.get("head") if wrapped else None
    if head is not None and type(head) is not dict:
        raise ValueError("task head must be an object")
    content = root["content"] if wrapped else root
    if type(content) is not dict:
        raise ValueError("task content must be an object")
    return content, head, wrapped


# 任务报文里的 taskId（任务编号，2026-11-12 前端定）：只用来在反馈里原样带回，整数或字符串都收；
# 别的类型不回传并告警，不因为它拒收任务。没带或为 null 时返回 None。
def _echo_task_id(content: dict, warnings: list):
    task_id = content.get("taskId")
    if task_id is None or type(task_id) in (int, str):
        return task_id
    warnings.append(f"taskId {task_id!r} 不是整数或字符串，反馈里不回传")
    return None


# 0235 任务终止（1111 版）：taskTerminate 1 终止当前任务，0 任务继续；返回 (是否终止, platform 或 None)。
def parse_task_terminate(text: str) -> Tuple[bool, Optional[int]]:
    """Parse one 0235 task terminate/continue command."""
    content, _, _ = _load_task(text, "0235")
    terminate = _required(content, "taskTerminate")
    _require_exact_integer("taskTerminate", terminate)
    if terminate not in (0, 1):
        raise ValueError("taskTerminate must be 0 (continue) or 1 (terminate)")
    platform = content.get("platform")
    if platform is not None:
        _require_exact_integer("platform", platform)
    return terminate == 1, platform


# 0331 定点位控：开到期望经纬度并保持在那里，艏向转到 heading（真北顺时针度；没带或 361 时不限制）。
# 报文不带航速，开过去的航速用 speed_knots。taskId 当作任务编号，没带时填 0。
def parse_position_hold(text: str, origin: GeoReference, speed_knots: float) -> RouteTask:
    """Parse one 0331 position-hold command into a single-point task."""
    content, head, wrapped = _load_task(text, "0331")
    latitude = _require_finite_number("latitude", _required(content, "latitude"))
    longitude = _require_finite_number("longitude", _required(content, "longitude"))
    if not -90.0 <= latitude <= 90.0:
        raise ValueError(f"latitude must be in [-90, 90], got {latitude!r}")
    if not -180.0 <= longitude <= 180.0:
        raise ValueError(f"longitude must be in [-180, 180], got {longitude!r}")
    heading = content.get("heading")
    if heading is not None:
        heading = _require_finite_number("heading", heading)
        if heading == GUARD_HEADING_FREE:
            heading = None
        elif not 0.0 <= heading <= 360.0:
            raise ValueError("heading must be true-north clockwise degrees in [0, 360] or 361")
    task_id = content.get("taskId", 0)
    _require_exact_integer("taskId", task_id)
    cmd_num = content.get("cmdNum")
    if cmd_num is not None:
        _require_exact_integer("cmdNum", cmd_num)
    platform = content.get("platform", head.get("recvPlatform") if head is not None else None)
    if platform is not None:
        _require_exact_integer("platform", platform)
    sender = head.get("sendPlatform") if head is not None else None
    if sender is not None:
        _require_exact_integer("head.sendPlatform", sender)
    x, y, _ = origin.to_local(latitude, longitude)
    if not math.isfinite(x) or not math.isfinite(y):
        raise ValueError("cannot convert the 0331 position to finite ENU coordinates")
    point = RouteWaypoint(x=x, y=y, speed_knots=speed_knots,
                          speed_mps=speed_knots * KNOT_TO_METRES_PER_SECOND, point_type=GUARD_CENTER_POINT)
    summary = {"latitude": latitude, "longitude": longitude, "heading": heading, "taskId": task_id}
    canonical = json.dumps(summary, ensure_ascii=False, sort_keys=True, separators=(",", ":"))
    return RouteTask(
        travel_id=task_id,
        sender=sender,
        points=(point,),
        fingerprint=hashlib.sha256(canonical.encode("utf-8")).hexdigest(),
        wrapped=wrapped,
        task_type=GUARD,
        platform=platform,
        protocol="0331",
        hold_heading=heading,
        cmd_num=cmd_num,
        guard_heading=None if heading is None else heading_to_yaw(heading),
        echo_task_id=content.get("taskId"),
    )


def parse_route(text: str, origin: GeoReference) -> RouteTask:
    """Parse and atomically validate all required points in one 0211 route."""
    if not isinstance(text, str):
        raise ValueError("route task must be JSON text")
    content, head, wrapped = _load_task(text, "route")

    sender = head.get("sendPlatform") if head is not None else None
    if sender is not None:
        _require_exact_integer("head.sendPlatform", sender)
    platform = head.get("recvPlatform") if head is not None else None
    if platform is not None:
        _require_exact_integer("head.recvPlatform", platform)

    # 1103 文档的 0211 没有 travelId；没带时回报填 0。
    travel_id = content.get("travelId", 0)
    _require_exact_integer("travelId", travel_id)
    task_type = _required(content, "taskType")
    _require_exact_integer("taskType", task_type)
    if task_type not in ROUTE_TASK_TYPES:
        raise ValueError("taskType must be 16 (transit), 17 (transit, avoidance off), 20 (timed transit), "
                         "80 (route then guard), 0 (modify route) or 18 (patrol)")

    count = _required(content, "count")
    _require_exact_integer("count", count)
    if not 1 <= count <= 255:
        raise ValueError("count must be in [1, 255]")
    point_objects = _required(content, "points")
    if type(point_objects) is not list:
        raise ValueError("points must be a list")
    if len(point_objects) != count:
        raise ValueError("count must match the number of points")

    guard_heading = None
    guard_type = guard_radius = None
    warnings = []
    keepouts, area_warnings = parse_keepouts(content, "0211", origin)
    warnings.extend(area_warnings)
    task_id = _echo_task_id(content, warnings)
    loop_count = _loop_count(content, count, task_type, warnings)
    if task_type == PATROL:
        warnings.append(PATROL_WARNING)
    end_type = None
    if task_type in (TRANSIT, TRANSIT_NO_AVOIDANCE):
        end_type = content.get('endType')
        if end_type is not None:
            _require_exact_integer('endType', end_type)
            if end_type not in (END_DRIFT, END_HOLD, END_NORMAL):
                warnings.append(f'endType {end_type}（未知）：按正常结束')
            if end_type not in END_GUARD_TYPES:
                end_type = None
        if end_type is not None and loop_count == 0:
            warnings.append(f'loopCount 0 一直循环，航渡不会结束，endType {end_type} 不会执行')
    if task_type == TRANSIT_NO_AVOIDANCE:
        warnings.append(NO_AVOIDANCE_WARNING)
    timed = task_type == TIMED_TRANSIT
    if task_type == GUARD:
        # 非值守任务里的 guardingType 不看（UDP 定长报文转来的 JSON 可能照样带着这一项）。
        guard_type = content.get('guardingType')
        if guard_type is not None:
            _require_exact_integer('guardingType', guard_type)
            if guard_type not in GUARD_TYPE_NAMES:
                warnings.append(f'guardingType {guard_type}（未知值守类型）：按定点值守保持位置')
                guard_type = None
        heading = content.get('guardingHeading')
        if heading is not None:
            heading = _require_finite_number('guardingHeading', heading)
            if heading != GUARD_HEADING_FREE and not 0 <= heading <= 360:
                raise ValueError('guardingHeading must be true-north clockwise degrees in [0, 360] or 361')
            if heading != GUARD_HEADING_FREE:
                guard_heading = heading_to_yaw(heading)
        radius = content.get('guardingRadius')
        if guard_type is None:
            if radius is not None:
                warnings.append('guardingRadius 未适配：不会用作允许漂移半径或定点控制精度')
        else:
            if radius is not None:
                # JSON 里按工程量（米）填，协议 UDP 表的 0.1 米是二进制编码的精度。
                guard_radius = _require_finite_number('guardingRadius', radius)
                if guard_radius < 0:
                    raise ValueError('guardingRadius must not be negative')
            if guard_heading is not None:
                warnings.append(f'{GUARD_TYPE_NAMES[guard_type]}不看值守艏向 guardingHeading')
                guard_heading = None
    if end_type == END_DRIFT:
        # 随漂半径取 guardingRadius；没带或为 0（定长报文的占位）时用决策的默认半径。
        guard_type = GUARD_DRIFT
        radius = content.get('guardingRadius')
        if radius is not None:
            radius = _require_finite_number('guardingRadius', radius)
            if radius < 0:
                raise ValueError('guardingRadius must not be negative')
            guard_radius = radius or None

    # Validate every protocol field before any coordinate conversion. A bad
    # later point rejects the packet without producing a partially usable task.
    normalized = []
    for index, point in enumerate(point_objects):
        label = f"points[{index}]"
        if type(point) is not dict:
            raise ValueError(f"{label} must be an object")
        point_type = _required_point(point, "type", label)
        # 前端航线编辑器发的 type 可能是 null（11-11 联调实测）：按点线（1）走，告警一次。
        if point_type is None:
            point_type = 1
            if not any(note.startswith(UNTYPED_POINT_WARNING) for note in warnings):
                warnings.append(f"{UNTYPED_POINT_WARNING}（首个是 {label}）")
        _require_exact_integer(f"{label}.type", point_type)
        allowed = LINE_POINT_TYPES + ((GUARD_CENTER_POINT,) if task_type == GUARD else ())
        if point_type not in allowed:
            raise ValueError(f"{label}.type {point_type} is not supported: only straight points {allowed}")
        latitude = _require_finite_number(
            f"{label}.latitude", _required_point(point, "latitude", label)
        )
        longitude = _require_finite_number(
            f"{label}.longitude", _required_point(point, "longitude", label)
        )
        if not -90.0 <= latitude <= 90.0:
            raise ValueError(f"{label}.latitude must be in [-90, 90]")
        if not -180.0 <= longitude <= 180.0:
            raise ValueError(f"{label}.longitude must be in [-180, 180]")
        arrive_time = None
        if timed:
            # 时间航渡不看 speed（前端置 0）；time 没带、为 0 或全 1 时这个点不限定到达时间。
            speed_knots = 0.0
            value = point.get("time")
            if value is not None:
                value = _require_finite_number(f"{label}.time", value)
                if value < 0.0:
                    raise ValueError(f"{label}.time must not be negative")
                if value not in (0.0, ARRIVE_TIME_UNKNOWN):
                    arrive_time = value
        else:
            speed_knots = _require_finite_number(
                f"{label}.speed", _required_point(point, "speed", label)
            )
            if speed_knots <= 0.0:
                raise ValueError(f"{label}.speed must be positive")
        normalized.append((latitude, longitude, speed_knots, point_type, arrive_time))
    if timed:
        known = [item[4] for item in normalized if item[4] is not None]
        if not known:
            raise ValueError("taskType 20 (timed transit) needs at least one point with a known time")
        if any(later <= earlier for earlier, later in zip(known, known[1:])):
            raise ValueError("points[].time must increase along the route")

    waypoints = []
    for index, (latitude, longitude, speed_knots, point_type, arrive_time) in enumerate(normalized):
        try:
            x, y, _ = origin.to_local(latitude, longitude)
        except (AttributeError, TypeError, ValueError) as exc:
            raise ValueError(f"cannot convert points[{index}] to ENU: {exc}") from exc
        if not math.isfinite(x) or not math.isfinite(y):
            raise ValueError(f"cannot convert points[{index}] to finite ENU coordinates")
        waypoints.append(RouteWaypoint(
            x=x,
            y=y,
            speed_knots=speed_knots,
            speed_mps=speed_knots * KNOT_TO_METRES_PER_SECOND,
            point_type=point_type,
            arrive_time=arrive_time,
        ))

    # 只有时间航渡把到达耗时写进指纹，其余任务的指纹与旧版一致。
    point_summaries = [
        {
            "latitude": latitude,
            "longitude": longitude,
            "speed": speed_knots,
            "type": point_type,
            **({"time": arrive_time} if timed else {}),
        }
        for latitude, longitude, speed_knots, point_type, arrive_time in normalized
    ]
    # Preserve the established one-point fingerprint contract. Multi-point
    # fingerprints cover the complete ordered route.
    summary = {
        "point": point_summaries[0],
        "taskType": task_type,
        "travelId": travel_id,
    } if count == 1 else {
        "points": point_summaries,
        "taskType": task_type,
        "travelId": travel_id,
    }
    if task_type == 80:
        summary['guard_heading_yaw'] = guard_heading
        # 只在带了值守类型时写进指纹，没带时与旧版指纹一致。
        if guard_type is not None:
            summary['guardingType'] = guard_type
            summary['guardingRadius'] = guard_radius
    # 只在用到时写进指纹，没带时与旧版指纹一致。
    if end_type is not None:
        summary['endType'] = end_type
        summary['guardingRadius'] = guard_radius
    if loop_count != 1:
        summary['loopCount'] = loop_count
    canonical = json.dumps(
        summary, ensure_ascii=False, sort_keys=True, separators=(",", ":")
    )
    return RouteTask(
        travel_id=travel_id,
        sender=sender,
        points=tuple(waypoints),
        fingerprint=hashlib.sha256(canonical.encode("utf-8")).hexdigest(),
        wrapped=wrapped,
        task_type=task_type,
        platform=platform,
        guard_heading=guard_heading,
        guard_type=guard_type,
        guard_radius=guard_radius,
        end_type=end_type,
        loop_count=loop_count,
        warnings=tuple(warnings),
        task_finish=2 if task_type == 80 else 1,
        keepouts=keepouts,
        echo_task_id=task_id,
    )


# 航路修改（0）从新航线的第几个点（从 0 起）接着走（2026-11-23 前端清单：下发的仍是全局航线，只有还没到的点变了）：
# 原航线已走过 passed 个点，新航线开头与这些点一致的部分算已走过。返回 (序号, 告警，没有时为空串)：
# 已走过的点被改了时从改了的那个点接着走；新航线的点都已走过时只开往最后一个点。
def modify_resume_index(old_points, new_points, passed: int) -> Tuple[int, str]:
    """Index of the first point of ``new_points`` that still has to be visited."""
    passed = max(0, min(int(passed), len(old_points)))
    same = 0
    while (same < passed and same < len(new_points) and math.hypot(
            new_points[same].x - old_points[same].x,
            new_points[same].y - old_points[same].y) <= MODIFY_MATCH_TOLERANCE):
        same += 1
    if same >= len(new_points):
        return len(new_points) - 1, f"航路修改：新航线的 {len(new_points)} 个航点都已走过，只开往最后一个点"
    if same < passed:
        return same, f"航路修改：已走过的第 {same + 1} 个航点与原航线的不同，从这个点接着走"
    return same, ""


# 0211 的 loopCount（也收全小写的 loopcount）：只认航渡（16），其余任务（17、20 时间航渡、80 值守等）带了不看、
# 只走一遍（2026-11-16 用户定）；没带时走一遍。单个航点没有可循环的航线，带了循环也只走一遍并告警；
# 循环时航点太多（决策排不下两遍的衔接）拒收。
def _loop_count(content: dict, count: int, task_type: int, warnings: list) -> int:
    value = content.get('loopCount', content.get('loopcount'))
    if value is None or task_type != TRANSIT:
        return 1
    _require_exact_integer('loopCount', value)
    if value < 0:
        raise ValueError('loopCount must not be negative (0 loops forever)')
    if value == 1:
        return 1
    if count < 2:
        warnings.append(f'只有一个航点，没有可循环的航线：loopCount {value} 不看，只走一遍')
        return 1
    if count > LOOP_MAX_POINTS:
        raise ValueError(f'a looping route (loopCount {value}) allows at most {LOOP_MAX_POINTS} points')
    return value


def _required_point(point: dict, name: str, label: str):
    try:
        return point[name]
    except KeyError as exc:
        raise ValueError(f"missing required field: {label}.{name}") from exc
