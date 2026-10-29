"""0254 完整航路解析、按船位定位所在航段与下一个航点、生成 0255 回执；纯函数，不依赖 ROS。"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from typing import Optional, Tuple

from common.geodesy import GeoReference

from .diagnostics import coordinate_hint
from .route_task import _required_point
from .single_leg import _required, _require_exact_integer, _require_finite_number


# 外角区里船到相邻两条边的最近点都是同一个拐点，代价只差换算噪声；差在这个范围内按相等处理。
TIE_TOLERANCE = 1e-6


# 0254 里的一个任务段：taskNo 与按顺序换成 ENU 米制坐标的航点。
@dataclass(frozen=True)
class RouteSegment:
    """One task segment; points are (x, y) metres in the same ENU frame as 0211."""

    task_no: int
    points: Tuple[Tuple[float, float], ...]


# 一包 0254 完整航路：航次号与按 taskNo 升序排好的全部任务段。
@dataclass(frozen=True)
class FullRoute:
    """Validated 0254 route with its segments sorted by ascending taskNo."""

    travel_id: int
    segments: Tuple[RouteSegment, ...]


# 定位结果：下一个航点所在的任务段与段内序号，以及船到所在航线边的距离。
@dataclass(frozen=True)
class RouteLocation:
    """Next waypoint of the vessel on a full route.

    ``task_index`` is the 0-based index of the next point inside segment
    ``task_no``, which is also the number of that segment's points already
    passed. ``distance`` is metres from the vessel to the matched route edge.
    """

    task_no: int
    task_index: int
    distance: float


# 解析 0254：外壳可有可无；整包校验通过后才换算坐标，任何一个点出错都整包拒收。
def parse_full_route(text: str, origin: GeoReference) -> FullRoute:
    """Parse and atomically validate one 0254 full-route packet.

    Segments are ordered by ``taskNo``, not by their position in the list.
    Point fields other than latitude and longitude are ignored.
    """
    if not isinstance(text, str):
        raise ValueError("full route must be JSON text")
    try:
        root = json.loads(text)
    except (json.JSONDecodeError, TypeError, ValueError) as exc:
        raise ValueError(f"invalid full route JSON: {exc}") from exc
    if type(root) is not dict:
        raise ValueError("full route JSON root must be an object")
    if "content" in root:
        if type(root.get("head")) is not dict:
            raise ValueError("wrapped task must contain object head and content")
        content = root["content"]
    else:
        content = root
    if type(content) is not dict:
        raise ValueError("task content must be an object")

    travel_id = _required(content, "travelId")
    _require_exact_integer("travelId", travel_id)
    segment_objects = _required(content, "taskPoints")
    if type(segment_objects) is not list or not segment_objects:
        raise ValueError("taskPoints must be a non-empty list")

    normalized = []
    for index, segment in enumerate(segment_objects):
        label = f"taskPoints[{index}]"
        if type(segment) is not dict:
            raise ValueError(f"{label} must be an object")
        task_no = _required_point(segment, "taskNo", label)
        _require_exact_integer(f"{label}.taskNo", task_no)
        point_objects = _required_point(segment, "taskPoints", label)
        if type(point_objects) is not list or not point_objects:
            raise ValueError(f"{label}.taskPoints must be a non-empty list")
        points = []
        for point_index, point in enumerate(point_objects):
            point_label = f"{label}.taskPoints[{point_index}]"
            if type(point) is not dict:
                raise ValueError(f"{point_label} must be an object")
            latitude = _require_finite_number(
                f"{point_label}.latitude", _required_point(point, "latitude", point_label)
            )
            longitude = _require_finite_number(
                f"{point_label}.longitude", _required_point(point, "longitude", point_label)
            )
            hint = coordinate_hint(latitude, longitude)
            if not -90.0 <= latitude <= 90.0:
                raise ValueError(f"{point_label}.latitude must be in [-90, 90], got {latitude!r}{hint}")
            if not -180.0 <= longitude <= 180.0:
                raise ValueError(f"{point_label}.longitude must be in [-180, 180], got {longitude!r}{hint}")
            points.append((latitude, longitude))
        normalized.append((task_no, points))
    if len({task_no for task_no, _ in normalized}) != len(normalized):
        raise ValueError("taskNo must be unique within taskPoints")

    segments = tuple(
        RouteSegment(task_no, tuple(origin.to_local(latitude, longitude)[:2]
                                    for latitude, longitude in points))
        for task_no, points in sorted(normalized, key=lambda item: item[0])
    )
    return FullRoute(travel_id=travel_id, segments=segments)


# 按船位找船所在的航线边，边的终点就是下一个航点；船已进入到达半径的点算作已过。
def locate_vessel(
    route: FullRoute,
    x: float,
    y: float,
    radius: float,
    yaw: Optional[float] = None,
    heading_weight: float = 20.0,
) -> RouteLocation:
    """Locate the next waypoint by projecting the vessel onto every route edge.

    All segments are chained in taskNo order, including the edge from one
    segment's last point to the next segment's first point. The edge with the
    smallest cost wins and its end point is the next waypoint; on a tie the
    later edge wins, so a vessel beyond a corner heads for the following point.
    A vessel before the first edge heads for the first point, and points within
    ``radius`` count as passed, except the final point of the route.

    ``x``/``y`` are metres in the frame of ``route``. With ``yaw`` (ROS yaw,
    radians) every edge costs ``heading_weight * (1 - cos(angle)) / 2`` extra
    metres, which separates the outbound and return lanes of an out-and-back
    route. Pass ``yaw`` only while it reflects the course over ground.
    """
    x = _require_finite_number("x", x)
    y = _require_finite_number("y", y)
    radius = _require_finite_number("radius", radius)
    if radius <= 0.0:
        raise ValueError("radius must be positive")
    if yaw is not None:
        yaw = _require_finite_number("yaw", yaw)
    heading_weight = _require_finite_number("heading_weight", heading_weight)
    if heading_weight < 0.0:
        raise ValueError("heading_weight must not be negative")

    chain = [
        (segment.task_no, index, px - x, py - y)
        for segment in route.segments
        for index, (px, py) in enumerate(segment.points)
    ]
    best_cost, distance, following = math.inf, math.inf, 0
    first_edge = True
    for i in range(len(chain) - 1):
        ax, ay = chain[i][2:]
        dx, dy = chain[i + 1][2] - ax, chain[i + 1][3] - ay
        length2 = dx * dx + dy * dy
        if length2 < 1e-6:
            continue  # A repeated point, e.g. a segment starting where the last one ended.
        t = min(1.0, max(0.0, -(ax * dx + ay * dy) / length2))
        edge_distance = math.hypot(ax + t * dx, ay + t * dy)
        cost = edge_distance
        if yaw is not None:
            cost += heading_weight * (1.0 - math.cos(math.atan2(dy, dx) - yaw)) / 2.0
        if cost <= best_cost + TIE_TOLERANCE:
            best_cost, distance = cost, edge_distance
            following = 0 if first_edge and t == 0.0 else i + 1
        first_edge = False
    if not math.isfinite(distance):  # One point, or every point coincides.
        distance = math.hypot(chain[0][2], chain[0][3])
    final = len(chain) - 1
    while following < final and math.hypot(*chain[following][2:]) <= radius:
        following += 1
    task_no, task_index = chain[following][:2]
    return RouteLocation(task_no=task_no, task_index=task_index, distance=distance)


# 0255 船舶当前所属航线段：与 0053 一样只给 content，taskIndex 沿用 0053 的口径。
def make_segment_report(route: FullRoute, location: RouteLocation) -> dict:
    """Build the bare 0255 business object.

    ``taskIndex`` follows 0053: the number of points of segment ``taskNo``
    already passed, i.e. the 0-based index of the next point in that segment.
    """
    return {
        "taskIndex": location.task_index,
        "taskNo": location.task_no,
        "travelId": route.travel_id,
    }
