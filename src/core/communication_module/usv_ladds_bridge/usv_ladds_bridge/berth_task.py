"""0212 靠离泊解析：带泊位中心和泊位艏向时按矢量平移靠离泊执行，否则只取一个导航点当成普通单点航路。"""

from __future__ import annotations

import hashlib
import json
import math
from typing import Any

from common.geodesy import GeoReference, heading_to_yaw

from .keepout import parse_keepouts
from .route_task import BerthTarget, RouteTask, RouteWaypoint, _echo_task_id, _load_task, _required_point
from .single_leg import (
    KNOT_TO_METRES_PER_SECOND,
    _required,
    _require_exact_integer,
    _require_finite_number,
)


_IGNORED_BERTH_FIELDS = (
    'heading',
    'berthHeading',
    'berthType',
    'berthingType',
    'dockId',
    'berthId',
    'pierId',
    'berthMode',
    'mode',
    'guardingHeading',
    'guardingRadius',
)
# 矢量靠离泊时仍未使用的泊位描述字段，非 null 时给出警告。
_UNUSED_VECTOR_BERTH_FIELDS = ('berthDir', 'berthLength', 'berthWidth')
# 0212 任务类型（2026-11-12 前端定，与算法协议 1110、1111 文档写的 64 靠泊、65 离泊相反）：63 抵泊、64 离泊、65 靠泊；
# 旧版协议的 2 靠泊、1 离泊和更早联调约定的 4 靠泊、3 离泊仍照收。
# 抵泊只开到抵泊点（outBerth），按单点航路执行，不看泊位中心和泊位艏向；进泊位由随后的靠泊任务做。
ARRIVE_BERTH_TASK_TYPE = 63
BERTH_TASK_TYPES = (65, 2, 4)
UNBERTH_TASK_TYPES = (64, 1, 3)
# 0052 完成码：协议只定义了 3 离泊、4 靠泊，抵泊按航渡回 1（自定，待前端确认）。
ARRIVE_BERTH_FINISH = 1


# 0212 靠离泊。联调报文用 outBerthLat/outBerthLon 和 berthSpeed 组成一个航路点；
# 没有这两个坐标时，仍接受旧的 points 单点。任务类型见 BERTH_TASK_TYPES / UNBERTH_TASK_TYPES。
# 报文另带 berthCenterLat/berthCenterLon/berthHeading 时按矢量平移靠离泊执行：outBerth 是泊前点（靠泊）或
# 离泊点（离泊），berthCenter 是靠好时的船心，berthHeading 是靠好时的艏向（真北顺时针度，协议原文"靠泊艏向"）。
# berthCenter 指船心是联调约定，协议原文只写"泊位中心点"。离泊保持船的当前艏向平移到离泊点，再原地转到 berthHeading；
# 离泊可以不给 berthHeading，到点不转（航路适配器受理时填船的当前艏向，见 route_node._resolve_unberth）。
# 泊位中心两项都为 null 时靠泊按普通单点航路执行；离泊以船的当前位置为泊位平移离泊（见 _vector_berth）。
def parse_berth(text: str, origin: GeoReference) -> RouteTask:
    """Parse a 0212 task: vector berthing when the berth pose is given, else one waypoint."""
    if not isinstance(text, str):
        raise ValueError("berth task must be JSON text")
    content, head, wrapped = _load_task(text, "berth")

    sender = head.get("sendPlatform") if head is not None else None
    if sender is not None:
        _require_exact_integer("head.sendPlatform", sender)

    # 1109 文档的 0212 没有 travelId；没带时回报填 0。
    travel_id = content.get("travelId", 0)
    _require_exact_integer("travelId", travel_id)
    task_type = _required(content, "taskType")
    _require_exact_integer("taskType", task_type)

    if "outBerthLat" in content or "outBerthLon" in content:
        if task_type not in (ARRIVE_BERTH_TASK_TYPE,) + BERTH_TASK_TYPES + UNBERTH_TASK_TYPES:
            raise ValueError("0212 taskType must be 63 (arrive at berth), 64 (departure) or 65 (berthing); "
                             "legacy 1-4 are accepted")
        latitude = _require_finite_number(
            "outBerthLat", _required(content, "outBerthLat")
        )
        longitude = _require_finite_number(
            "outBerthLon", _required(content, "outBerthLon")
        )
        speed_knots = _require_finite_number(
            "berthSpeed", _required(content, "berthSpeed")
        )
        point_type = 1
        lat_name, lon_name, speed_name = "outBerthLat", "outBerthLon", "berthSpeed"
    else:
        if task_type not in (3, 4, 63, 64, 65):
            raise ValueError("0212 taskType must be 63 (arrive at berth), 64 (departure) or 65 (berthing); "
                             "legacy 3/4 are accepted")
        latitude, longitude, speed_knots, point_type = _legacy_single_point(content)
        lat_name, lon_name, speed_name = (
            "points[0].latitude",
            "points[0].longitude",
            "points[0].speed",
        )
    if not -90.0 <= latitude <= 90.0:
        raise ValueError(f"{lat_name} must be in [-90, 90]")
    if not -180.0 <= longitude <= 180.0:
        raise ValueError(f"{lon_name} must be in [-180, 180]")
    if speed_knots <= 0.0:
        raise ValueError(f"{speed_name} must be positive")

    try:
        x, y, _ = origin.to_local(latitude, longitude)
    except (AttributeError, TypeError, ValueError) as exc:
        raise ValueError(f"cannot convert points[0] to ENU: {exc}") from exc
    if not math.isfinite(x) or not math.isfinite(y):
        raise ValueError("cannot convert points[0] to finite ENU coordinates")

    arrive = task_type == ARRIVE_BERTH_TASK_TYPE
    berth, berth_summary = (None, None) if arrive else _vector_berth(
        content, origin, task_type, lat_name == "outBerthLat")
    # 抵泊本来就只开到抵泊点，泊位字段没用上不算问题，不告警。
    warnings = [] if arrive else list(_unused_berth_field_warnings(content, berth is not None))
    task_id = _echo_task_id(content, warnings)
    keepouts, area_warnings = parse_keepouts(content, "0212", origin)
    warnings.extend(area_warnings)

    summary = {
        "point": {
            "latitude": latitude,
            "longitude": longitude,
            "speed": speed_knots,
            "type": point_type,
        },
        "protocol": "0212",
        "taskType": task_type,
        "travelId": travel_id,
    }
    if berth is not None:
        summary["berth"] = berth_summary
    canonical = json.dumps(
        summary, ensure_ascii=False, sort_keys=True, separators=(",", ":")
    )
    return RouteTask(
        travel_id=travel_id,
        sender=sender,
        points=(RouteWaypoint(
            x=x,
            y=y,
            speed_knots=speed_knots,
            speed_mps=speed_knots * KNOT_TO_METRES_PER_SECOND,
        ),),
        fingerprint=hashlib.sha256(canonical.encode("utf-8")).hexdigest(),
        wrapped=wrapped,
        task_type=task_type,
        protocol="0212",
        # 靠泊（taskType 65，旧版 2 或 4）完成回 4，离泊（64，旧版 1 或 3）回 3，抵泊（63）回 1。
        task_finish=ARRIVE_BERTH_FINISH if arrive else 4 if task_type in BERTH_TASK_TYPES else 3,
        echo_task_id=task_id,
        warnings=tuple(warnings),
        berth=berth,
        keepouts=keepouts,
    )


# 取出矢量靠离泊的泊位位姿；靠泊的泊位中心两项都为 null（或缺省）时返回 (None, None)，沿用单点航路。
# 离泊的泊位中心为 null 时（上位机的离泊报文，船就在泊位上）返回 at_vessel 的离泊目标，由航路适配器在受理时
# 换成船的当前位置；离泊点离船太远就退回单点航路。离泊不给 berthHeading 时 yaw 为 None。
def _vector_berth(content: dict[str, Any], origin: GeoReference, task_type: int, out_berth: bool):
    """Return (BerthTarget, fingerprint summary) or (None, None) for a single-point task."""
    unberth = task_type in UNBERTH_TASK_TYPES
    if content.get("berthCenterLat") is None and content.get("berthCenterLon") is None:
        if not unberth or not out_berth:
            return None, None
        heading = _berth_heading(content, required=False)
        target = BerthTarget(operation="UNBERTH", x=0.0, y=0.0, yaw=_yaw_or_none(heading), at_vessel=True)
        return target, {"heading": heading, "at_vessel": True}
    if not out_berth:
        raise ValueError("berthCenterLat/berthCenterLon/berthHeading require outBerthLat/outBerthLon")
    latitude = _require_finite_number("berthCenterLat", _required_value(content, "berthCenterLat"))
    longitude = _require_finite_number("berthCenterLon", _required_value(content, "berthCenterLon"))
    heading = _berth_heading(content, required=not unberth)
    if not -90.0 <= latitude <= 90.0:
        raise ValueError("berthCenterLat must be in [-90, 90]")
    if not -180.0 <= longitude <= 180.0:
        raise ValueError("berthCenterLon must be in [-180, 180]")
    try:
        x, y, _ = origin.to_local(latitude, longitude)
    except (AttributeError, TypeError, ValueError) as exc:
        raise ValueError(f"cannot convert berthCenter to ENU: {exc}") from exc
    if not math.isfinite(x) or not math.isfinite(y):
        raise ValueError("cannot convert berthCenter to finite ENU coordinates")
    target = BerthTarget(
        operation="UNBERTH" if unberth else "BERTH",
        x=x, y=y, yaw=_yaw_or_none(heading),
    )
    return target, {"latitude": latitude, "longitude": longitude, "heading": heading}


# 泊位艏向（真北顺时针度）：靠泊必须给；离泊可以不给，返回 None。0 度是合法艏向，只能按 None 判断缺省。
def _berth_heading(content: dict[str, Any], required: bool):
    if content.get("berthHeading") is None and not required:
        return None
    heading = _require_finite_number("berthHeading", _required_value(content, "berthHeading"))
    if not 0 <= heading <= 360:
        raise ValueError("berthHeading must be true-north clockwise degrees in [0, 360]")
    return heading


def _yaw_or_none(heading):
    return None if heading is None else heading_to_yaw(heading)


def _required_value(content: dict[str, Any], name: str):
    value = content.get(name)
    if value is None:
        raise ValueError(
            f"missing required field: {name} (vector berthing needs "
            "berthCenterLat, berthCenterLon and berthHeading together)")
    return value


def _legacy_single_point(content: dict[str, Any]) -> tuple[float, float, float, int]:
    """旧 0212：count=1 且 points 里只有一个 type=1 的导航点。"""
    count = _required(content, "count")
    _require_exact_integer("count", count)
    if count != 1:
        raise ValueError("0212 count must be exactly 1")
    point_objects = _required(content, "points")
    if type(point_objects) is not list:
        raise ValueError("points must be a list")
    if len(point_objects) != 1:
        raise ValueError("0212 points must contain exactly one point")

    point = point_objects[0]
    if type(point) is not dict:
        raise ValueError("points[0] must be an object")
    point_type = _required_point(point, "type", "points[0]")
    _require_exact_integer("points[0].type", point_type)
    if point_type != 1:
        raise ValueError("points[0].type must be 1")
    latitude = _require_finite_number(
        "points[0].latitude", _required_point(point, "latitude", "points[0]")
    )
    longitude = _require_finite_number(
        "points[0].longitude", _required_point(point, "longitude", "points[0]")
    )
    speed_knots = _require_finite_number(
        "points[0].speed", _required_point(point, "speed", "points[0]")
    )
    return latitude, longitude, speed_knots, point_type


def _unused_berth_field_warnings(content: dict[str, Any], vector: bool = False) -> tuple[str, ...]:
    warnings = []
    for name in _IGNORED_BERTH_FIELDS + (_UNUSED_VECTOR_BERTH_FIELDS if vector else ()):
        # 矢量靠离泊已经使用 berthHeading。
        if name not in content or (vector and name == 'berthHeading'):
            continue
        value = content[name]
        if _is_absent_constraint(value):
            continue
        warnings.append(
            f'未应用靠泊字段 {name}：本版本按泊前点、泊位中心和泊位艏向做矢量平移靠离泊' if vector else
            f'未应用靠泊字段 {name}：本版本将 0212 作为单点航路执行，不做真正靠离泊'
        )
    return tuple(warnings)


def _is_absent_constraint(value: object) -> bool:
    if value is None:
        return True
    if type(value) is int and value == 0:
        return True
    if type(value) is list and not value:
        return True
    return False
