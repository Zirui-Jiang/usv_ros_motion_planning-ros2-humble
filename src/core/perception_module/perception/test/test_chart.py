# 已知地图栅格化回归：GeoJSON 多边形（含内洞、经纬度）与 map_server 栅格图都转成同一种不可通行栅格。
import json
import math

import numpy as np
import pytest

from common.geodesy import GeoReference
from perception.chart import (FREE, NO_GO, UNKNOWN, ChartGrid, load_chart, load_map_yaml,
                              polygons_from_geojson, rasterize_polygons)


def square(x0, y0, x1, y1):
    return [[x0, y0], [x1, y0], [x1, y1], [x0, y1], [x0, y0]]


def cell(chart, x, y):
    return int(chart.data[int(math.floor((y - chart.origin_y) / chart.resolution)),
                          int(math.floor((x - chart.origin_x) / chart.resolution))])


def polygon_feature(*rings):
    return {"type": "Feature", "properties": {}, "geometry": {"type": "Polygon", "coordinates": list(rings)}}


# 验证：多边形内部为 100，离边界超过一格的外部为 0；原点对齐到分辨率整数倍并外扩两格。
def test_square_polygon_in_map_coordinates():
    polygons, ignored = polygons_from_geojson(polygon_feature(square(0.3, 0.3, 10.3, 4.3)))
    chart = rasterize_polygons(polygons, 1.0)
    assert ignored == [] and chart.data.dtype == np.int8
    assert (chart.origin_x, chart.origin_y) == (-2.0, -2.0)
    for x in np.arange(0.8, 10.0, 1.0):
        for y in np.arange(0.8, 4.0, 1.0):
            assert cell(chart, x, y) == NO_GO
    for x, y in ((-1.5, 2.0), (12.0, 2.0), (5.0, -1.5), (5.0, 6.0)):
        assert cell(chart, x, y) == FREE


# 验证：内环是洞；另一个多边形盖住洞时按并集仍不可通行。
def test_holes_and_union_of_polygons():
    outer, hole = square(0, 0, 20, 20), square(5, 5, 15, 15)
    chart = rasterize_polygons(polygons_from_geojson(polygon_feature(outer, hole))[0], 1.0)
    assert cell(chart, 2.5, 2.5) == NO_GO and cell(chart, 10.5, 10.5) == FREE
    covered = {"type": "FeatureCollection", "features": [
        polygon_feature(outer, hole), polygon_feature(square(8, 8, 12, 12))]}
    chart = rasterize_polygons(polygons_from_geojson(covered)[0], 1.0)
    assert cell(chart, 10.5, 10.5) == NO_GO and cell(chart, 6.5, 6.5) == FREE


# 验证：比一格还窄的长条不会因为单元中心落在外面而漏掉，边经过的格子都算不可通行。
def test_slivers_narrower_than_a_cell_are_kept():
    sliver = [[0.0, 0.4], [10.0, 0.4], [10.0, 0.5], [0.0, 0.5], [0.0, 0.4]]
    chart = rasterize_polygons(polygons_from_geojson(polygon_feature(sliver))[0], 1.0)
    assert all(cell(chart, x, 0.45) == NO_GO for x in np.arange(0.5, 10.0, 1.0))


# 验证：MultiPolygon、GeometryCollection 都收集；点、线等非面要素跳过并报告类型。
def test_collections_and_ignored_geometries():
    data = {"type": "FeatureCollection", "features": [
        {"type": "Feature", "geometry": {"type": "MultiPolygon", "coordinates": [
            [square(0, 0, 2, 2)], [square(10, 0, 12, 2)]]}},
        {"type": "Feature", "geometry": {"type": "GeometryCollection", "geometries": [
            {"type": "Point", "coordinates": [5, 5]}, {"type": "LineString", "coordinates": [[0, 0], [1, 1]]},
            {"type": "Polygon", "coordinates": [square(20, 0, 22, 2)]}]}},
        {"type": "Feature", "geometry": None}]}
    polygons, ignored = polygons_from_geojson(json.dumps(data))
    assert len(polygons) == 3 and ignored == ["Point", "LineString"]


# 验证：经纬度多边形按原点换算到地图坐标，落在正确位置（与 LaDDS 桥同一套 ENU 换算）。
def test_wgs84_polygon_is_placed_by_the_origin(tmp_path):
    origin = GeoReference(30.5453, 114.392931)
    corners = [origin.to_geographic(x, y)[:2] for x, y in ((100, 50), (120, 50), (120, 70), (100, 70), (100, 50))]
    data = polygon_feature([[lon, lat] for lat, lon in corners])
    chart = rasterize_polygons(polygons_from_geojson(data, origin.to_local)[0], 1.0)
    assert cell(chart, 110, 60) == NO_GO and cell(chart, 101.5, 51.5) == NO_GO
    assert cell(chart, 98.5, 60) == FREE and cell(chart, 110, 71.5) == FREE
    path = tmp_path / "nogo.geojson"
    path.write_text(json.dumps(data), encoding="utf-8")
    loaded, ignored = load_chart(path, origin=(30.5453, 114.392931), resolution=2.0)
    assert ignored == [] and loaded.resolution == 2.0 and cell(loaded, 110, 60) == NO_GO


# 验证：明显错误的输入直接报错，而不是悄悄生成空地图或巨型地图。
def test_invalid_inputs_are_rejected(tmp_path):
    path = tmp_path / "nogo.geojson"
    path.write_text(json.dumps(polygon_feature(square(0, 0, 1, 1))), encoding="utf-8")
    with pytest.raises(ValueError, match="origin"):
        load_chart(path)
    with pytest.raises(ValueError, match="coordinates"):
        load_chart(path, coordinates="utm")
    with pytest.raises(ValueError, match="file type"):
        load_chart(tmp_path / "nogo.shp")
    with pytest.raises(ValueError, match="three distinct"):
        polygons_from_geojson(polygon_feature([[0, 0], [1, 1], [0, 0]]))
    with pytest.raises(ValueError, match="unsupported GeoJSON type"):
        polygons_from_geojson({"type": "Circle"})
    with pytest.raises(ValueError, match="coarser resolution"):
        rasterize_polygons(polygons_from_geojson(polygon_feature(square(0, 0, 1000, 1000)))[0], 0.1,
                           max_cells=10_000)
    with pytest.raises(ValueError, match="no polygons"):
        rasterize_polygons([], 1.0)
    with pytest.raises(ValueError, match="100, 0 or -1"):
        ChartGrid(np.full((2, 2), 7, dtype=np.int8), 1.0, 0.0, 0.0)


def write_map(tmp_path, pixels, *, binary=True, **meta):
    pixels = np.asarray(pixels, dtype=np.uint8)
    height, width = pixels.shape
    image = tmp_path / "map.pgm"
    if binary:
        image.write_bytes(b"P5\n# test\n%d %d\n255\n" % (width, height) + pixels.tobytes())
    else:
        rows = "\n".join(" ".join(str(v) for v in row) for row in pixels)
        image.write_text(f"P2\n{width} {height}\n255\n{rows}\n", encoding="ascii")
    values = dict(image="map.pgm", resolution=0.5, origin=[-1.0, 2.0, 0.0], negate=0,
                  occupied_thresh=0.65, free_thresh=0.196, mode="trinary")
    values.update(meta)
    path = tmp_path / "map.yaml"
    path.write_text("\n".join(f"{k}: {json.dumps(v)}" for k, v in values.items()), encoding="utf-8")
    return path


# 黑色占用、白色可通行、中间灰色未知；图片第 0 行是最上方，对应地图 y 最大的一行。
PIXELS = [[0, 254, 205],
          [254, 254, 254]]


# 验证：map_server 栅格图按阈值转成 100/0/-1，上下翻转到 y 向上，原点和分辨率照搬。
@pytest.mark.parametrize("binary", [True, False])
def test_map_server_yaml_and_pgm(tmp_path, binary):
    chart = load_map_yaml(write_map(tmp_path, PIXELS, binary=binary))
    assert (chart.resolution, chart.origin_x, chart.origin_y) == (0.5, -1.0, 2.0)
    assert chart.data.tolist() == [[FREE, FREE, FREE], [NO_GO, FREE, UNKNOWN]]
    assert cell(chart, -0.75, 2.75) == NO_GO
    loaded, ignored = load_chart(tmp_path / "map.yaml")
    assert ignored == [] and np.array_equal(loaded.data, chart.data)


def test_map_server_negate_and_rotation(tmp_path):
    # 取反后占用率等于灰度：0 可通行，254 与 205（0.804）都超过 0.65。
    chart = load_map_yaml(write_map(tmp_path, PIXELS, negate=1))
    assert chart.data[1].tolist() == [FREE, NO_GO, NO_GO]
    with pytest.raises(ValueError, match="rotated"):
        load_map_yaml(write_map(tmp_path, PIXELS, origin=[0.0, 0.0, 0.5]))
    with pytest.raises(ValueError, match="mode"):
        load_map_yaml(write_map(tmp_path, PIXELS, mode="raw"))


def test_png_maps_are_read_through_pillow(tmp_path):
    image_module = pytest.importorskip("PIL.Image")
    image_module.fromarray(np.asarray(PIXELS, dtype=np.uint8)).save(tmp_path / "map.png")
    path = write_map(tmp_path, PIXELS)
    path.write_text(path.read_text(encoding="utf-8").replace("map.pgm", "map.png"), encoding="utf-8")
    assert load_map_yaml(path).data.tolist() == [[FREE, FREE, FREE], [NO_GO, FREE, UNKNOWN]]
