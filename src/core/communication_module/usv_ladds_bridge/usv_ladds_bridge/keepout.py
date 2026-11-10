"""任务报文 areas 里的禁航区：按报文区分 funcId，换成地图坐标的多边形，判断点是否在里面，画进障碍栅格；与 ROS 无关。"""

from __future__ import annotations

import math
from typing import Any, Mapping, Sequence, Tuple

import numpy as np

from .single_leg import _require_exact_integer, _require_finite_number

Polygon = Tuple[Tuple[float, float], ...]

# 各报文里区域功能的取值（算法协议 1109）：禁航区在 0211 是 0，在 0212、0221 是 4，协议方确认两边定义不同。
AREA_FUNCTIONS = {
    "0211": {0: "禁航区", 1: "入场区", 2: "退场区", 3: "任务区域", 5: "靠泊区", 6: "离泊区", 7: "极狭窄水域", 8: "备用2"},
    "0212": {1: "入场区", 2: "退场区", 3: "任务区域", 4: "禁航区", 5: "靠泊区", 6: "离泊区", 7: "备用1", 8: "备用2"},
    "0221": {1: "入场区", 2: "退场区", 3: "任务区域", 4: "禁航区", 5: "靠泊区", 6: "离泊区", 7: "备用1", 8: "备用2"},
}
KEEPOUT_FUNC_ID = {"0211": 0, "0212": 4, "0221": 4}


# 解析 areas：返回 (禁航区多边形, 告警)。禁航区以外的区域本版本不执行，告警里写明是哪种，也不校验它们的多边形。
# areasCount、polygonCount 与实际个数对不上时按实际列表处理并告警；禁航区的点不足 3 个或经纬度无效时整包拒收，
# 免得把一个禁航区漏掉。
def parse_keepouts(content: Mapping[str, Any], protocol: str, origin) -> Tuple[Tuple[Polygon, ...], Tuple[str, ...]]:
    """Return the keep-out polygons of a task in map metres and warnings for unsupported areas."""
    areas = content.get("areas")
    if areas is None:
        areas = []
    if type(areas) is not list:
        raise ValueError("areas must be a list")
    notes = []
    count = content.get("areasCount")
    if count is not None:
        _require_exact_integer("areasCount", count)
        if count != len(areas):
            notes.append(f"areasCount {count} 与实际的 {len(areas)} 个区域不符，按实际区域处理")
    names = AREA_FUNCTIONS[protocol]
    keepouts, ignored = [], []
    for index, area in enumerate(areas):
        label = f"areas[{index}]"
        if type(area) is not dict:
            raise ValueError(f"{label} must be an object")
        function = area.get("funcId")
        _require_exact_integer(f"{label}.funcId", function)
        if function != KEEPOUT_FUNC_ID[protocol]:
            ignored.append(names.get(function, f"funcId {function}"))
            continue
        points = area.get("polygon")
        if type(points) is not list:
            raise ValueError(f"{label}.polygon must be a list")
        point_count = area.get("polygonCount")
        if point_count is not None:
            _require_exact_integer(f"{label}.polygonCount", point_count)
            if point_count != len(points):
                notes.append(f"{label}.polygonCount {point_count} 与实际的 {len(points)} 个点不符，按实际点处理")
        polygon = []
        for number, point in enumerate(points):
            where = f"{label}.polygon[{number}]"
            if type(point) is not dict:
                raise ValueError(f"{where} must be an object")
            longitude = _require_finite_number(f"{where}.areaLongitude", point.get("areaLongitude"))
            latitude = _require_finite_number(f"{where}.areaLatitude", point.get("areaLatitude"))
            if not (-90.0 <= latitude <= 90.0 and -180.0 <= longitude <= 180.0):
                raise ValueError(f"{where} is outside WGS84 ranges")
            x, y, _ = origin.to_local(latitude, longitude)
            if not (math.isfinite(x) and math.isfinite(y)):
                raise ValueError(f"cannot convert {where} to map coordinates")
            polygon.append((float(x), float(y)))
        if len(polygon) < 3:
            raise ValueError(f"{label} is a keep-out area with {len(polygon)} points; a polygon needs at least 3")
        keepouts.append(tuple(polygon))
    if ignored:
        notes.append("未应用区域约束（areas）：" + "、".join(sorted(set(ignored))) + " 本版本不执行，只执行禁航区")
    return tuple(keepouts), tuple(notes)


# 点在多边形内（射线法，奇偶规则）。
def point_in_polygon(x: float, y: float, polygon: Sequence[Tuple[float, float]]) -> bool:
    inside = False
    count = len(polygon)
    for index in range(count):
        x1, y1 = polygon[index]
        x2, y2 = polygon[(index + 1) % count]
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            inside = not inside
    return inside


# 点到多边形的距离（米）；在多边形里为 0。
def distance_to_polygon(x: float, y: float, polygon: Sequence[Tuple[float, float]]) -> float:
    if point_in_polygon(x, y, polygon):
        return 0.0
    best = math.inf
    count = len(polygon)
    for index in range(count):
        ax, ay = polygon[index]
        bx, by = polygon[(index + 1) % count]
        dx, dy = bx - ax, by - ay
        length = dx * dx + dy * dy
        t = 0.0 if length <= 0.0 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / length))
        best = min(best, math.hypot(x - (ax + t * dx), y - (ay + t * dy)))
    return best


# 离哪个禁航区不到 margin 米（在里面也算）：返回第一个的序号，都不近时为 None。
def keepout_containing(x: float, y: float, keepouts: Sequence[Polygon], margin: float = 0.0):
    for index, polygon in enumerate(keepouts):
        if distance_to_polygon(x, y, polygon) <= margin:
            return index
    return None


# 线段 a→b 是否穿过（或擦过 margin 以内的）任一禁航区；按 step 米取点检查。
def segment_hits_keepouts(a, b, keepouts: Sequence[Polygon], margin: float = 0.0, step: float = 5.0) -> bool:
    if not keepouts:
        return False
    length = math.hypot(b[0] - a[0], b[1] - a[1])
    samples = max(1, math.ceil(length / step))
    for number in range(samples + 1):
        t = number / samples
        if keepout_containing(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), keepouts, margin) is not None:
            return True
    return False


# 多边形的外接框 (最小 x, 最小 y, 最大 x, 最大 y)，向外扩 margin。
def bounds(polygon: Sequence[Tuple[float, float]], margin: float = 0.0) -> Tuple[float, float, float, float]:
    xs = [point[0] for point in polygon]
    ys = [point[1] for point in polygon]
    return min(xs) - margin, min(ys) - margin, max(xs) + margin, max(ys) + margin


# 格心落在多边形内的格子标为 value（逐行扫描线，每行按交点成对填充）。cells 为按行排列的 (height, width) 数组。
def fill_polygon(cells: np.ndarray, origin_x: float, origin_y: float, resolution: float,
                 polygon: Sequence[Tuple[float, float]], value: int) -> None:
    height, width = cells.shape
    points = np.asarray(polygon, dtype=float)
    x1, y1 = points[:, 0], points[:, 1]
    x2, y2 = np.roll(x1, -1), np.roll(y1, -1)
    low, high = max(0, math.floor((y1.min() - origin_y) / resolution)), min(height - 1, math.ceil(
        (y1.max() - origin_y) / resolution))
    if low > high:
        return
    rows = np.arange(low, high + 1)
    centres = origin_y + (rows + 0.5) * resolution
    yc = centres[:, None]
    crossing = (y1[None, :] > yc) != (y2[None, :] > yc)
    with np.errstate(divide="ignore", invalid="ignore"):
        xs = x1[None, :] + (yc - y1[None, :]) * (x2 - x1)[None, :] / (y2 - y1)[None, :]
    xs = np.where(crossing, xs, np.inf)
    xs.sort(axis=1)
    for offset, row in enumerate(rows):
        hits = xs[offset]
        hits = hits[np.isfinite(hits)]
        for start, stop in zip(hits[0::2], hits[1::2]):
            first = max(0, math.ceil((start - origin_x) / resolution - 0.5))
            last = min(width - 1, math.floor((stop - origin_x) / resolution - 0.5))
            if first <= last:
                cells[row, first:last + 1] = value


# 画一块外扩 margin 米的禁航区：多边形本身，加每条边两侧各 margin 宽的长条，加每个顶点上半径 margin 的圆，
# 合起来就是多边形与圆的闵可夫斯基和（转角是圆角）。
def fill_keepout(cells: np.ndarray, origin_x: float, origin_y: float, resolution: float,
                 polygon: Sequence[Tuple[float, float]], margin: float, value: int) -> None:
    fill_polygon(cells, origin_x, origin_y, resolution, polygon, value)
    if margin <= 0.0:
        return
    count = len(polygon)
    height, width = cells.shape
    for index in range(count):
        ax, ay = polygon[index]
        bx, by = polygon[(index + 1) % count]
        length = math.hypot(bx - ax, by - ay)
        if length > 0.0:
            nx, ny = -(by - ay) / length * margin, (bx - ax) / length * margin
            fill_polygon(cells, origin_x, origin_y, resolution,
                         ((ax + nx, ay + ny), (bx + nx, by + ny), (bx - nx, by - ny), (ax - nx, ay - ny)), value)
        first_column = max(0, math.floor((ax - margin - origin_x) / resolution))
        last_column = min(width - 1, math.floor((ax + margin - origin_x) / resolution))
        first_row = max(0, math.floor((ay - margin - origin_y) / resolution))
        last_row = min(height - 1, math.floor((ay + margin - origin_y) / resolution))
        if first_column > last_column or first_row > last_row:
            continue
        xs = origin_x + (np.arange(first_column, last_column + 1) + 0.5) * resolution - ax
        ys = origin_y + (np.arange(first_row, last_row + 1) + 0.5) * resolution - ay
        inside = xs[None, :] ** 2 + ys[:, None] ** 2 <= margin * margin
        block = cells[first_row:last_row + 1, first_column:last_column + 1]
        block[inside] = value
