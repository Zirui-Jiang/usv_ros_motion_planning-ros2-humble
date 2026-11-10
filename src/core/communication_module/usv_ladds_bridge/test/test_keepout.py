"""禁航区：解析、点在多边形内、画进障碍栅格。"""
import json
import time

import numpy as np
import pytest

from common.geodesy import GeoReference
from usv_ladds_bridge.keepout import (distance_to_polygon, keepout_containing, parse_keepouts, point_in_polygon,
                                      segment_hits_keepouts)
from usv_ladds_bridge.obstacle_grid import OCCUPIED, ObstacleDisc, rasterize

ORIGIN = GeoReference(30.5, 114.4)


def area(func_id, corners, **fields):
    polygon = []
    for x, y in corners:
        latitude, longitude, _ = ORIGIN.to_geographic(x, y)
        polygon.append({"areaLongitude": longitude, "areaLatitude": latitude})
    return dict(funcId=func_id, polygonCount=len(polygon), polygon=polygon, **fields)


SQUARE = ((100.0, 100.0), (200.0, 100.0), (200.0, 200.0), (100.0, 200.0))


def cell(grid, x, y):
    column = int((x - grid.origin_x) // grid.resolution)
    row = int((y - grid.origin_y) // grid.resolution)
    assert 0 <= column < grid.width and 0 <= row < grid.height
    return grid.data[row * grid.width + column]


# 禁航区在 0211 是 funcId 0，在 0212 是 4；其他区域只告警，写明是哪种。
def test_func_id_depends_on_the_message():
    keepouts, warnings = parse_keepouts({"areasCount": 2, "areas": [area(0, SQUARE), area(1, SQUARE)]}, "0211", ORIGIN)
    assert len(keepouts) == 1 and "入场区" in warnings[-1]
    assert keepouts[0][0] == (pytest.approx(100.0, abs=0.01), pytest.approx(100.0, abs=0.01))
    keepouts, warnings = parse_keepouts({"areas": [area(4, SQUARE), area(0, SQUARE)]}, "0212", ORIGIN)
    assert len(keepouts) == 1 and "funcId 0" in warnings[0]
    assert parse_keepouts({}, "0211", ORIGIN) == ((), ())
    assert parse_keepouts({"areasCount": 0, "areas": []}, "0212", ORIGIN) == ((), ())


# 个数对不上按实际列表处理并告警；非禁航区不校验多边形。
def test_count_mismatches_only_warn():
    keepouts, warnings = parse_keepouts({"areasCount": 0, "areas": [dict(area(0, SQUARE), polygonCount=3),
                                                                     {"funcId": 5}]}, "0211", ORIGIN)
    assert len(keepouts) == 1 and len(warnings) == 3
    assert "areasCount" in warnings[0] and "polygonCount" in warnings[1] and "靠泊区" in warnings[2]


@pytest.mark.parametrize("content", [
    {"areas": [area(0, SQUARE[:2])]},
    {"areas": [{"funcId": 0}]},
    {"areas": [dict(area(0, SQUARE), polygon=[{"areaLongitude": 200.0, "areaLatitude": 30.0}] * 3)]},
    {"areas": [{"funcId": "0", "polygon": []}]},
    {"areas": "none"},
])
def test_malformed_areas_are_refused(content):
    with pytest.raises(ValueError):
        parse_keepouts(content, "0211", ORIGIN)


def test_point_in_polygon():
    assert point_in_polygon(150.0, 150.0, SQUARE) and not point_in_polygon(250.0, 150.0, SQUARE)
    # 凹多边形：缺口里的点不算在内。
    notch = ((0.0, 0.0), (100.0, 0.0), (100.0, 100.0), (50.0, 40.0), (0.0, 100.0))
    assert point_in_polygon(50.0, 20.0, notch) and not point_in_polygon(50.0, 80.0, notch)
    assert keepout_containing(150.0, 150.0, (notch, SQUARE)) == 1 and keepout_containing(-5.0, 0.0, (SQUARE,)) is None


# 格心在多边形里的格子占用，外面的空闲；与 0141 的圆画在同一张栅格里。
def test_rasterize_fills_keepouts_and_discs():
    grid = rasterize([ObstacleDisc(0.0, 0.0, 5.0)], resolution=2.0, max_size=1000.0, anchor=(0.0, 0.0),
                     keepouts=(SQUARE,))
    assert cell(grid, 150.0, 150.0) == OCCUPIED and cell(grid, 101.0, 199.0) == OCCUPIED
    assert cell(grid, 0.0, 0.0) == OCCUPIED and cell(grid, 50.0, 50.0) == 0
    assert grid.origin_x <= -5.0 and grid.origin_x + grid.width * grid.resolution >= 200.0


# 只裁到窗口里的部分；整个在窗口外的不画。
def test_keepouts_are_clipped_to_the_window():
    big = ((-5000.0, -100.0), (5000.0, -100.0), (5000.0, 100.0), (-5000.0, 100.0))
    grid = rasterize([], resolution=5.0, max_size=1000.0, anchor=(0.0, 0.0), keepouts=(big,))
    assert grid.width * grid.resolution <= 1000.0 + 5.0 and cell(grid, 400.0, 0.0) == OCCUPIED
    far = tuple((x + 10000.0, y) for x, y in SQUARE)
    assert rasterize([], resolution=5.0, max_size=1000.0, anchor=(0.0, 0.0), keepouts=(far,)).width == 1


# 盖满 1500 米窗口、1 米一格的禁航区也要快：接收节点每包 0141 都要重画。
def test_large_keepout_is_fast():
    big = ((-2000.0, -2000.0), (2000.0, -2000.0), (0.0, 2000.0))
    started = time.perf_counter()
    grid = rasterize([], resolution=1.0, max_size=1500.0, anchor=(0.0, 0.0), keepouts=(big,))
    assert time.perf_counter() - started < 0.5
    occupied = np.frombuffer(grid.data, dtype=np.int8) == OCCUPIED
    assert 0.5 < occupied.mean() < 1.0


# 外扩：离边不到 margin 的点算近；线段擦过外扩范围也算穿过。
def test_margin_distance_and_segments():
    assert distance_to_polygon(150.0, 150.0, SQUARE) == 0.0
    assert distance_to_polygon(210.0, 150.0, SQUARE) == pytest.approx(10.0)
    assert distance_to_polygon(203.0, 204.0, SQUARE) == pytest.approx(5.0)
    assert keepout_containing(210.0, 150.0, (SQUARE,)) is None and keepout_containing(210.0, 150.0, (SQUARE,), 10.0) == 0
    assert segment_hits_keepouts((0.0, 150.0), (300.0, 150.0), (SQUARE,))
    assert not segment_hits_keepouts((0.0, 220.0), (300.0, 220.0), (SQUARE,), 10.0)
    assert segment_hits_keepouts((0.0, 205.0), (300.0, 205.0), (SQUARE,), 10.0)


# 栅格按外扩画：边外 margin 以内占用，转角是圆角。
def test_rasterize_buffers_keepouts():
    grid = rasterize([], resolution=1.0, max_size=1000.0, anchor=(150.0, 150.0), keepouts=(SQUARE,), keepout_margin=20.0)
    assert cell(grid, 215.0, 150.0) == OCCUPIED and cell(grid, 150.0, 85.0) == OCCUPIED
    assert cell(grid, 212.0, 212.0) == OCCUPIED and cell(grid, 217.0, 217.0) == 0
