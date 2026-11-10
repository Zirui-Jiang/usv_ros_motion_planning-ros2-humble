"""Pure parsing for an ordered LaDDS multi-waypoint route."""

from __future__ import annotations

from dataclasses import dataclass
import hashlib
import json
import math
from typing import Optional, Tuple

from common.geodesy import GeoReference

from .diagnostics import coordinate_hint
from .keepout import parse_keepouts
from .single_leg import (
    KNOT_TO_METRES_PER_SECOND,
    _required,
    _require_exact_integer,
    _require_finite_number,
)


# 0211 任务类型：0 修改航路（新航路替换当前航路）、0x10 航渡、0x12 巡逻、0x50 定点值守。
MODIFY_ROUTE, TRANSIT, PATROL, GUARD = 0x00, 0x10, 0x12, 0x50
# 路径点类型：直线段的点（区间起点、点线、区间终点）照常走；圆切点、弧切点（2~5）和虚点（7、8）本版本走不了，拒收。
LINE_POINT_TYPES = (0, 1, 6)
# 定点值守的值守中心点，只在 0x50 任务里有效。
GUARD_CENTER_POINT = 9
# 值守艏向 361 表示不限制。
GUARD_HEADING_FREE = 361
PATROL_WARNING = "巡逻任务（0x12）暂按一次性航渡执行：走完最后一个点就结束，不循环"


@dataclass(frozen=True)
class RouteWaypoint:
    """One validated required point in ENU and its inbound segment speed."""

    x: float
    y: float
    speed_knots: float
    speed_mps: float
    # 报文里的路径点类型，0236 原样上报。
    point_type: int = 1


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
    warnings: Tuple[str, ...] = ()
    protocol: str = "0211"
    task_finish: int = 1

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
    if task_type not in (MODIFY_ROUTE, TRANSIT, PATROL):
        raise ValueError("taskType must be 0 (modify route), 16 (route) or 18 (patrol); "
                         "this package has no guarding (80)")

    count = _required(content, "count")
    _require_exact_integer("count", count)
    if not 1 <= count <= 255:
        raise ValueError("count must be in [1, 255]")
    point_objects = _required(content, "points")
    if type(point_objects) is not list:
        raise ValueError("points must be a list")
    if len(point_objects) != count:
        raise ValueError("count must match the number of points")

    # 值守半径、值守艏向只对值守任务有意义，其他任务带了也不看。
    warnings = []
    keepouts, area_warnings = parse_keepouts(content, "0211", origin)
    warnings.extend(area_warnings)
    if task_type == PATROL:
        warnings.append(PATROL_WARNING)

    # Validate every protocol field before any coordinate conversion. A bad
    # later point rejects the packet without producing a partially usable task.
    normalized = []
    for index, point in enumerate(point_objects):
        label = f"points[{index}]"
        if type(point) is not dict:
            raise ValueError(f"{label} must be an object")
        point_type = _required_point(point, "type", label)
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
        speed_knots = _require_finite_number(
            f"{label}.speed", _required_point(point, "speed", label)
        )
        hint = coordinate_hint(latitude, longitude)
        if not -90.0 <= latitude <= 90.0:
            raise ValueError(f"{label}.latitude must be in [-90, 90], got {latitude!r}{hint}")
        if not -180.0 <= longitude <= 180.0:
            raise ValueError(f"{label}.longitude must be in [-180, 180], got {longitude!r}{hint}")
        if speed_knots <= 0.0:
            raise ValueError(f"{label}.speed must be positive")
        normalized.append((latitude, longitude, speed_knots, point_type))

    waypoints = []
    for index, (latitude, longitude, speed_knots, point_type) in enumerate(normalized):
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
        ))

    point_summaries = [
        {
            "latitude": latitude,
            "longitude": longitude,
            "speed": speed_knots,
            "type": point_type,
        }
        for latitude, longitude, speed_knots, point_type in normalized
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
        warnings=tuple(warnings),
        keepouts=keepouts,
    )


def _required_point(point: dict, name: str, label: str):
    try:
        return point[name]
    except KeyError as exc:
        raise ValueError(f"missing required field: {label}.{name}") from exc
