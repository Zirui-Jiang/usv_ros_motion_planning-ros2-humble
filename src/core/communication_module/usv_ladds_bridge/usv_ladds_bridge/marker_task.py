"""0153 物标接收、0154 物标列表上报（算法协议 1130 新增）：解析前端下发的浮标、禁航区，维护物标表，编 0154；与 ROS 无关。

前端添加若干物标后点下发，每个物标一条 0153。cmdType 1 添加（同一 markId 再添加时覆盖），3 按 deleteId 删除，
2 查询，按 searchType 回一条 0154。物标表在 usv_ladds_rx 里，画进 0141 的同一张障碍栅格，一直保留到删除或桥重启。
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Dict, Mapping, Optional, Tuple

from .obstacle_grid import ObstacleDisc
from .route_task import _load_task
from .single_leg import _required, _require_exact_integer, _require_finite_number

# cmdType：1 添加物标，2 查询（立刻回一条 0154），3 删除物标。
ADD, QUERY, DELETE = 1, 2, 3
# 物标类型：1 浮标（一个点加威胁半径），2 禁航区（至少 3 个点的多边形）；查询的 searchType 用 0 表示所有类型。
BUOY, KEEPOUT = 1, 2
ALL_TYPES = 0
MARKER_TYPE_NAMES = {ALL_TYPES: "所有类型", BUOY: "浮标", KEEPOUT: "禁航区"}
# 物标标识号占 8 字节。
MARK_ID_MAX = 2 ** 64 - 1


# 一个物标。points 是报文里的 (经度, 纬度)，0154 原样带回；local 是换算后的地图坐标 (x 向东, y 向北)，单位米。
# threat_radius 为报文里的威胁半径（米），浮标按它画圆，禁航区不看。
@dataclass(frozen=True)
class Marker:
    """One buoy or keep-out area received in 0153."""

    mark_id: int
    marker_type: int
    threat_radius: float
    points: Tuple[Tuple[float, float], ...]
    local: Tuple[Tuple[float, float], ...]


# 一条 0153：platform 执行平台编码（没带为 None）；command 为 ADD、QUERY 或 DELETE；添加带 marker，查询带 search_type，
# 删除带 delete_id；warnings 是不影响执行的问题（点数字段与实际不符、浮标威胁半径为 0）。
@dataclass(frozen=True)
class MarkerCommand:
    """One parsed 0153 add, query or delete command."""

    platform: Optional[int]
    command: int
    marker: Optional[Marker] = None
    search_type: int = ALL_TYPES
    delete_id: Optional[int] = None
    warnings: Tuple[str, ...] = ()


# 0153 解析：cmdType 必填；添加要 markId、type、points，浮标正好 1 个点，禁航区至少 3 个点；查询的 searchType 没带按 0；
# 删除用 deleteId（UDP 表里删除那一项叫“物标标识号”，没带 deleteId 时也认 markId）。前端可能把用不到的字段也带上（填 0），
# 各指令只看自己的字段。字段不合法抛 ValueError。
def parse_marker_command(text: str, origin) -> MarkerCommand:
    """Parse one 0153 marker command; ``origin`` converts latitude/longitude to map metres."""
    if not isinstance(text, str):
        raise ValueError("0153 command must be JSON text")
    content, _, _ = _load_task(text, "0153")
    platform = content.get("platform")
    if platform is not None:
        _require_exact_integer("platform", platform)
    command = _required(content, "cmdType")
    _require_exact_integer("cmdType", command)
    if command == ADD:
        marker, warnings = _parse_marker(content, origin)
        return MarkerCommand(platform, ADD, marker=marker, warnings=warnings)
    if command == QUERY:
        search_type = content.get("searchType")
        if search_type is None:
            search_type = ALL_TYPES
        _require_exact_integer("searchType", search_type)
        if search_type not in MARKER_TYPE_NAMES:
            raise ValueError("searchType must be 0 (all), 1 (buoy) or 2 (keep-out area)")
        return MarkerCommand(platform, QUERY, search_type=search_type)
    if command == DELETE:
        key = "markId" if content.get("deleteId") is None and content.get("markId") is not None else "deleteId"
        return MarkerCommand(platform, DELETE, delete_id=_mark_id(key, _required(content, key)))
    raise ValueError("cmdType must be 1 (add), 2 (query) or 3 (delete)")


# 添加指令里的物标。pointCount 与实际点数不符时按实际点处理并告警；经纬度用解 0411 的同一个原点换成地图坐标。
def _parse_marker(content: Mapping[str, Any], origin) -> Tuple[Marker, Tuple[str, ...]]:
    warnings = []
    mark_id = _mark_id("markId", _required(content, "markId"))
    marker_type = _required(content, "type")
    _require_exact_integer("type", marker_type)
    if marker_type not in (BUOY, KEEPOUT):
        raise ValueError("type must be 1 (buoy) or 2 (keep-out area)")
    radius = content.get("threatingRadius")
    radius = 0.0 if radius is None else _require_finite_number("threatingRadius", radius)
    if radius < 0.0:
        raise ValueError("threatingRadius must not be negative")
    points = _required(content, "points")
    if type(points) is not list:
        raise ValueError("points must be a list")
    count = content.get("pointCount")
    if count is not None:
        _require_exact_integer("pointCount", count)
        if count != len(points):
            warnings.append(f"pointCount {count} 与实际的 {len(points)} 个点不符，按实际点处理")
    received, local = [], []
    for index, point in enumerate(points):
        where = f"points[{index}]"
        if type(point) is not dict:
            raise ValueError(f"{where} must be an object")
        longitude = _require_finite_number(f"{where}.longitude", point.get("longitude"))
        latitude = _require_finite_number(f"{where}.latitude", point.get("latitude"))
        if not (-90.0 <= latitude <= 90.0 and -180.0 <= longitude <= 180.0):
            raise ValueError(f"{where} is outside WGS84 ranges")
        x, y, _ = origin.to_local(latitude, longitude)
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError(f"cannot convert {where} to map coordinates")
        received.append((longitude, latitude))
        local.append((float(x), float(y)))
    if marker_type == BUOY:
        if len(points) != 1:
            raise ValueError(f"a buoy has exactly 1 point, got {len(points)}")
        if radius == 0.0:
            warnings.append(f"浮标 markId {mark_id} 的威胁半径为 0，按默认半径画")
    elif len(points) < 3:
        raise ValueError(f"a keep-out area needs at least 3 points, got {len(points)}")
    return Marker(mark_id, marker_type, radius, tuple(received), tuple(local)), tuple(warnings)


def _mark_id(name: str, value: Any) -> int:
    _require_exact_integer(name, value)
    if not 0 <= value <= MARK_ID_MAX:
        raise ValueError(f"{name} must be in [0, 2^64 - 1]")
    return value


# 算法维护的物标表：按 markId 存，保持添加的先后顺序（覆盖时位置不变）。
class MarkerBook:
    """Markers added by 0153, keyed by ``markId``."""

    def __init__(self) -> None:
        self._markers: Dict[int, Marker] = {}

    def __len__(self) -> int:
        return len(self._markers)

    # 添加；同一 markId 已有时覆盖，返回 True。
    def add(self, marker: Marker) -> bool:
        replaced = marker.mark_id in self._markers
        self._markers[marker.mark_id] = marker
        return replaced

    # 删除；没有这个 markId 时返回 False。
    def delete(self, mark_id: int) -> bool:
        return self._markers.pop(mark_id, None) is not None

    # 按 searchType 取物标：0 全部，1 浮标，2 禁航区。
    def query(self, search_type: int = ALL_TYPES) -> Tuple[Marker, ...]:
        return tuple(marker for marker in self._markers.values()
                     if search_type == ALL_TYPES or marker.marker_type == search_type)

    # 浮标画成的圆：半径取威胁半径，为 0 时取 default_radius。
    def discs(self, default_radius: float) -> Tuple[ObstacleDisc, ...]:
        return tuple(ObstacleDisc(marker.local[0][0], marker.local[0][1], marker.threat_radius or default_radius)
                     for marker in self.query(BUOY))

    # 禁航区的地图坐标多边形。
    def polygons(self) -> Tuple[Tuple[Tuple[float, float], ...], ...]:
        return tuple(marker.local for marker in self.query(KEEPOUT))


# 0154 物标列表：字段按协议顺序，经纬度、威胁半径原样回报文里收到的值。
def make_marker_list(platform: int, markers) -> dict:
    return {
        "platform": int(platform),
        "targetCount": len(markers),
        "targets": [
            {
                "markId": marker.mark_id,
                "type": marker.marker_type,
                "threatingRadius": _plain_number(marker.threat_radius),
                "pointCount": len(marker.points),
                "points": [{"longitude": longitude, "latitude": latitude} for longitude, latitude in marker.points],
            }
            for marker in markers
        ],
    }


# 整数值的威胁半径按整数回（协议是 1 字节整数米），带小数的原样回。
def _plain_number(value: float):
    return int(value) if float(value).is_integer() else value


# 日志里的物标说明，例如“浮标，半径 10 米”“禁航区，4 个点”。
def describe_marker(marker: Marker, default_radius: float) -> str:
    if marker.marker_type == BUOY:
        if marker.threat_radius:
            return f"浮标，半径 {marker.threat_radius:g} 米"
        return f"浮标，威胁半径 0，按默认 {default_radius:g} 米画"
    return f"禁航区，{len(marker.points)} 个点"
