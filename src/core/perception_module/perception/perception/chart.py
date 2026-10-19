# 已知地图读取与栅格化：把形状任意的不可通行区域转成地图坐标系下的栅格，不依赖 ROS。
"""Known-map (chart) loading and rasterization, independent of ROS.

Every input format ends in one representation: a ``ChartGrid`` in the map
frame whose cells are 100 (no-go), 0 (free) or -1 (unknown, from raster maps
only). Polygons come from GeoJSON, either in WGS84 longitude/latitude (an
origin converts them to the local ENU map frame) or directly in map metres.
Raster maps use the Nav2 ``map_server`` YAML + image format.

Rasterization is conservative: a cell is no-go when its centre lies inside a
polygon (even-odd rule, so interior rings are holes) or when a polygon edge
passes through it, so slivers narrower than one cell are never dropped.
"""

from dataclasses import dataclass
import json
import math
from pathlib import Path

import numpy as np

NO_GO, FREE, UNKNOWN = 100, 0, -1
DEFAULT_MAX_CELLS = 50_000_000


# 栅格行号对应 y、列号对应 x，原点是第 0 行第 0 列单元的左下角，与 OccupancyGrid 一致。
@dataclass(frozen=True)
class ChartGrid:
    data: np.ndarray
    resolution: float
    origin_x: float
    origin_y: float

    def __post_init__(self):
        values = np.asarray(self.data)
        if values.ndim != 2 or not values.size or values.dtype != np.int8:
            raise ValueError("chart data must be a nonempty 2-D int8 array")
        if not np.isin(values, (NO_GO, FREE, UNKNOWN)).all():
            raise ValueError("chart cells must be 100, 0 or -1")
        if not math.isfinite(self.resolution) or self.resolution <= 0:
            raise ValueError("chart resolution must be finite and positive")
        if not all(math.isfinite(v) for v in (self.origin_x, self.origin_y)):
            raise ValueError("chart origin must be finite")

    @property
    def width(self):
        return int(self.data.shape[1])

    @property
    def height(self):
        return int(self.data.shape[0])


def _check_cells(width, height, max_cells):
    if width * height > max_cells:
        raise ValueError(f"chart would need {width}x{height} cells (limit {max_cells}); "
                         "use a coarser resolution")


# ---------------------------------------------------------------- GeoJSON

# 把一个线性环整理成 N×2 米制坐标；去掉首尾重复点，少于三个不同点的环无法围成面积。
def _ring(coordinates, to_local):
    points = []
    for position in coordinates:
        if not isinstance(position, (list, tuple)) or len(position) < 2:
            raise ValueError("GeoJSON positions must be [x, y] or [longitude, latitude]")
        a, b = float(position[0]), float(position[1])
        if not (math.isfinite(a) and math.isfinite(b)):
            raise ValueError("GeoJSON positions must be finite")
        # GeoJSON 按 [经度, 纬度] 排列；to_local 接收 (纬度, 经度)。
        points.append(to_local(b, a)[:2] if to_local else (a, b))
    ring = np.asarray(points, dtype=float).reshape(-1, 2)
    if len(ring) > 1 and np.array_equal(ring[0], ring[-1]):
        ring = ring[:-1]
    if len(np.unique(ring, axis=0)) < 3:
        raise ValueError("GeoJSON polygon rings need at least three distinct positions")
    return ring


# 递归展开 FeatureCollection / Feature / GeometryCollection，只收集 Polygon 与 MultiPolygon。
def _collect(node, to_local, polygons, ignored):
    if not isinstance(node, dict):
        raise ValueError("GeoJSON objects must be JSON objects")
    kind = node.get("type")
    if kind == "FeatureCollection":
        for feature in node.get("features") or ():
            _collect(feature, to_local, polygons, ignored)
    elif kind == "Feature":
        if node.get("geometry") is not None:
            _collect(node["geometry"], to_local, polygons, ignored)
    elif kind == "GeometryCollection":
        for geometry in node.get("geometries") or ():
            _collect(geometry, to_local, polygons, ignored)
    elif kind == "Polygon":
        rings = node.get("coordinates") or ()
        if rings:
            polygons.append([_ring(ring, to_local) for ring in rings])
    elif kind == "MultiPolygon":
        for rings in node.get("coordinates") or ():
            if rings:
                polygons.append([_ring(ring, to_local) for ring in rings])
    elif kind in ("Point", "MultiPoint", "LineString", "MultiLineString"):
        ignored.append(kind)
    else:
        raise ValueError(f"unsupported GeoJSON type: {kind!r}")


# 解析 GeoJSON 中的多边形：to_local 为 None 表示坐标已是地图米制 x/y，否则把经纬度换算到地图坐标。
def polygons_from_geojson(geojson, to_local=None):
    """Return ``(polygons, ignored)`` from a GeoJSON object or text.

    Each polygon is a list of (N, 2) rings in map metres: the exterior first,
    then holes. ``ignored`` names the non-polygon geometries that were skipped.
    """
    data = json.loads(geojson) if isinstance(geojson, (str, bytes)) else geojson
    polygons, ignored = [], []
    _collect(data, to_local, polygons, ignored)
    return polygons, ignored


# 把各段 [first, first+count) 展开成一个连续的下标数组，并给出每个元素所属的段号。
def _expand(first, count):
    owner = np.repeat(np.arange(len(count)), count)
    offset = np.arange(int(count.sum())) - np.repeat(np.cumsum(count) - count, count)
    return owner, first[owner] + offset


# 环的全部边：起点、终点两个 N×2 数组。
def _edges(rings):
    start = np.vstack(rings)
    end = np.vstack([np.roll(ring, -1, axis=0) for ring in rings])
    return start, end


# 求一组环与每行单元中心横线的交点；半开区间 [ymin, ymax) 保证顶点只被计一次。
def _row_crossings(rings, origin_y, resolution, height):
    start, end = _edges(rings)
    y0, y1 = start[:, 1], end[:, 1]
    ymin, ymax = np.minimum(y0, y1), np.maximum(y0, y1)
    first = np.clip(np.ceil((ymin - origin_y) / resolution - 0.5), 0, height).astype(int)
    last = np.clip(np.ceil((ymax - origin_y) / resolution - 0.5), 0, height).astype(int)
    count = np.where(ymax > ymin, np.maximum(last - first, 0), 0)
    edge, rows = _expand(first, count)
    yc = origin_y + (rows + 0.5) * resolution
    t = (yc - y0[edge]) / (y1[edge] - y0[edge])
    return rows, start[edge, 0] + t * (end[edge, 0] - start[edge, 0])


# 单个多边形（外环加内洞）按奇偶规则得到每行的覆盖区间，返回 (行, 起列, 止列+1)。
def _polygon_spans(rings, origin_x, origin_y, resolution, width, height):
    rows, xs = _row_crossings(rings, origin_y, resolution, height)
    if not len(rows):
        return np.empty((0, 3), dtype=int)
    order = np.lexsort((xs, rows))
    rows, xs = rows[order], xs[order]
    # 每行交点数为偶数（闭合环 + 半开规则），全局按行、x 排序后两两成对即为填充区间。
    if len(rows) % 2:
        raise ValueError("polygon crossing count is odd; ring is malformed")
    left, right = xs[0::2], xs[1::2]
    row = rows[0::2]
    first = np.ceil((left - origin_x) / resolution - 0.5).astype(int)
    stop = np.ceil((right - origin_x) / resolution - 0.5).astype(int)
    first, stop = np.clip(first, 0, width), np.clip(stop, 0, width)
    keep = stop > first
    return np.column_stack((row[keep], first[keep], stop[keep]))


# 沿每条边按四分之一格步长取样，把边经过的格子标为不可通行，保证窄条不会漏掉。
def _mark_edges(occupied, rings, origin_x, origin_y, resolution):
    height, width = occupied.shape
    start, end = _edges(rings)
    count = np.maximum(2, np.ceil(np.hypot(*(end - start).T) / (0.25 * resolution)).astype(int) + 1)
    edge, index = _expand(np.zeros(len(count), dtype=int), count)
    t = (index / (count[edge] - 1))[:, None]
    points = start[edge] + t * (end[edge] - start[edge])
    ix = np.floor((points[:, 0] - origin_x) / resolution).astype(int)
    iy = np.floor((points[:, 1] - origin_y) / resolution).astype(int)
    inside = (ix >= 0) & (ix < width) & (iy >= 0) & (iy < height)
    occupied[iy[inside], ix[inside]] = True


# 把多边形画进栅格；默认范围取全部多边形的外接矩形外扩 margin 格，原点对齐到分辨率整数倍。
def rasterize_polygons(polygons, resolution, *, bounds=None, margin=2, max_cells=DEFAULT_MAX_CELLS):
    """Rasterize no-go polygons into a ``ChartGrid`` (100 inside, 0 elsewhere).

    ``bounds`` is ``(min_x, min_y, max_x, max_y)`` in map metres; by default
    it is the polygons' bounding box grown by ``margin`` cells.
    """
    resolution = float(resolution)
    if not math.isfinite(resolution) or resolution <= 0:
        raise ValueError("resolution must be finite and positive")
    if not polygons:
        raise ValueError("no polygons to rasterize")
    if bounds is None:
        points = np.vstack([ring for polygon in polygons for ring in polygon])
        pad = margin * resolution
        min_x, min_y = points.min(axis=0) - pad
        max_x, max_y = points.max(axis=0) + pad
    else:
        min_x, min_y, max_x, max_y = map(float, bounds)
        if not all(math.isfinite(v) for v in (min_x, min_y, max_x, max_y)) or max_x <= min_x or max_y <= min_y:
            raise ValueError("bounds must be finite (min_x, min_y, max_x, max_y) with max > min")
    origin_x = math.floor(min_x / resolution) * resolution
    origin_y = math.floor(min_y / resolution) * resolution
    width = max(1, int(math.ceil((max_x - origin_x) / resolution)))
    height = max(1, int(math.ceil((max_y - origin_y) / resolution)))
    _check_cells(width, height, max_cells)
    # 各多边形的区间累加到差分数组，覆盖次数大于零即为并集；内洞已在单个多边形内按奇偶扣除。
    cover = np.zeros((height, width + 1), dtype=np.int32)
    occupied = np.zeros((height, width), dtype=bool)
    for rings in polygons:
        spans = _polygon_spans(rings, origin_x, origin_y, resolution, width, height)
        if len(spans):
            np.add.at(cover, (spans[:, 0], spans[:, 1]), 1)
            np.add.at(cover, (spans[:, 0], spans[:, 2]), -1)
        _mark_edges(occupied, rings, origin_x, origin_y, resolution)
    occupied |= np.cumsum(cover, axis=1, dtype=np.int32)[:, :width] > 0
    data = np.where(occupied, NO_GO, FREE).astype(np.int8)
    return ChartGrid(data, resolution, origin_x, origin_y)


# ---------------------------------------------------------------- 栅格地图

# 读取 PGM（P5 二进制或 P2 文本），返回按图片行序（第 0 行在最上方）的整数灰度和最大灰度值。
def _read_pgm(path):
    raw = Path(path).read_bytes()
    tokens, index = [], 0
    while len(tokens) < 4:
        while index < len(raw) and raw[index:index + 1].isspace():
            index += 1
        if raw[index:index + 1] == b"#":
            while index < len(raw) and raw[index:index + 1] not in (b"\n", b"\r"):
                index += 1
            continue
        start = index
        while index < len(raw) and not raw[index:index + 1].isspace():
            index += 1
        if start == index:
            raise ValueError(f"truncated PGM header: {path}")
        tokens.append(raw[start:index])
    magic, width, height, maxval = tokens[0], int(tokens[1]), int(tokens[2]), int(tokens[3])
    if width <= 0 or height <= 0 or not 0 < maxval < 65536:
        raise ValueError(f"invalid PGM size or maximum value: {path}")
    if magic == b"P5":
        dtype = np.uint8 if maxval < 256 else np.dtype(">u2")
        count = width * height
        pixels = np.frombuffer(raw, dtype=dtype, count=count, offset=index + 1)
    elif magic == b"P2":
        pixels = np.array(raw[index:].split()[:width * height], dtype=np.int64)
        if len(pixels) != width * height:
            raise ValueError(f"truncated PGM data: {path}")
    else:
        raise ValueError(f"only P5/P2 PGM images are read natively: {path}")
    return pixels.reshape(height, width).astype(np.int64), maxval


# 非 PGM 图片交给 Pillow 读成 8 位灰度；没有 Pillow 时明确报错。
def _read_image(path):
    if Path(path).suffix.lower() == ".pgm":
        return _read_pgm(path)
    try:
        from PIL import Image
    except ImportError as error:
        raise ValueError(f"reading {Path(path).suffix} images needs Pillow; use PGM instead") from error
    with Image.open(path) as image:
        return np.asarray(image.convert("L"), dtype=np.int64), 255


# 按 Nav2 map_server 的 YAML 读栅格地图：trinary/scale 两种模式取占用阈值，图片上下翻转到 y 向上。
def load_map_yaml(path, *, max_cells=DEFAULT_MAX_CELLS):
    """Load a Nav2 ``map_server`` map (YAML + image) as a ``ChartGrid``.

    Occupied pixels become 100, free pixels 0 and the band between the two
    thresholds -1. Rotated origins are rejected, as the costmap rejects them.
    """
    import yaml
    path = Path(path)
    meta = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(meta, dict) or "image" not in meta or "resolution" not in meta:
        raise ValueError(f"map YAML needs image and resolution: {path}")
    mode = str(meta.get("mode", "trinary"))
    if mode not in ("trinary", "scale"):
        raise ValueError(f"unsupported map mode {mode!r}; use trinary or scale")
    origin = meta.get("origin", [0.0, 0.0, 0.0])
    if len(origin) < 2 or (len(origin) > 2 and abs(float(origin[2])) > 1e-9):
        raise ValueError("map origin must be [x, y, 0]; rotated maps are unsupported")
    resolution = float(meta["resolution"])
    occupied_thresh = float(meta.get("occupied_thresh", 0.65))
    free_thresh = float(meta.get("free_thresh", 0.196))
    image = Path(meta["image"])
    pixels, maxval = _read_image(image if image.is_absolute() else path.parent / image)
    _check_cells(pixels.shape[1], pixels.shape[0], max_cells)
    value = pixels / float(maxval)
    occupancy = value if int(meta.get("negate", 0)) else 1.0 - value
    data = np.full(pixels.shape, UNKNOWN, dtype=np.int8)
    data[occupancy > occupied_thresh] = NO_GO
    data[occupancy < free_thresh] = FREE
    # 图片第 0 行在最上方，OccupancyGrid 第 0 行在最下方。
    return ChartGrid(np.ascontiguousarray(data[::-1]), resolution, float(origin[0]), float(origin[1]))


# ---------------------------------------------------------------- 统一入口

# 按扩展名选读法：.geojson/.json 走多边形，.yaml/.yml 走栅格图；经纬度需要 origin（纬度, 经度）。
def load_chart(path, *, coordinates="wgs84", origin=None, resolution=1.0, max_cells=DEFAULT_MAX_CELLS):
    """Load any supported map file as a ``ChartGrid`` in the map frame.

    ``coordinates`` applies to GeoJSON only: ``"wgs84"`` (longitude, latitude;
    needs ``origin=(latitude, longitude)`` matching the LaDDS bridge origin) or
    ``"map"`` (x, y metres). Returns ``(chart, ignored_geometry_types)``.
    """
    path = Path(path)
    suffix = path.suffix.lower()
    if suffix in (".yaml", ".yml"):
        return load_map_yaml(path, max_cells=max_cells), []
    if suffix not in (".geojson", ".json"):
        raise ValueError(f"unsupported map file type {suffix!r}; use .geojson/.json or .yaml")
    if coordinates == "map":
        to_local = None
    elif coordinates == "wgs84":
        if origin is None:
            raise ValueError("WGS84 GeoJSON needs origin=(latitude, longitude)")
        from common.geodesy import GeoReference
        to_local = GeoReference(float(origin[0]), float(origin[1])).to_local
    else:
        raise ValueError("coordinates must be 'wgs84' or 'map'")
    polygons, ignored = polygons_from_geojson(path.read_text(encoding="utf-8"), to_local)
    return rasterize_polygons(polygons, resolution, max_cells=max_cells), ignored
