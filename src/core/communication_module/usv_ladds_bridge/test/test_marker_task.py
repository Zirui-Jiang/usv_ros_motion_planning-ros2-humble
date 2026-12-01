"""0153 物标接收、0154 物标列表（算法协议 1130）：解析、物标表、回复编码，以及物标画进障碍栅格。"""

import json
import math

import pytest

from common.geodesy import GeoReference
from usv_ladds_bridge.marker_task import (
    ADD,
    ALL_TYPES,
    BUOY,
    DELETE,
    KEEPOUT,
    QUERY,
    MarkerBook,
    make_marker_list,
    parse_marker_command,
)
from usv_ladds_bridge.obstacle_grid import FREE, OCCUPIED, ObstacleDisc, rasterize


ORIGIN = GeoReference(30.5264399537, 114.4201784429, 0.0)


def _point(east, north):
    latitude, longitude, _ = ORIGIN.to_geographic(east, north)
    return {"longitude": longitude, "latitude": latitude}


def _frame(content, wrapped=True):
    body = {"head": {"sendPlatform": 1000, "recvPlatform": 1001}, "content": content} if wrapped else content
    return json.dumps(body)


def _buoy(mark_id, east, north, radius=10):
    return {"platform": 1001, "cmdType": ADD, "markId": mark_id, "type": BUOY, "threatingRadius": radius,
            "pointCount": 1, "points": [_point(east, north)], "searchType": 0, "deleteId": 0}


def _area(mark_id, corners):
    return {"platform": 1001, "cmdType": ADD, "markId": mark_id, "type": KEEPOUT, "threatingRadius": 0,
            "pointCount": len(corners), "points": [_point(*corner) for corner in corners]}


def _cell(grid, x, y):
    column = math.floor((x - grid.origin_x) / grid.resolution)
    row = math.floor((y - grid.origin_y) / grid.resolution)
    if not (0 <= column < grid.width and 0 <= row < grid.height):
        return None
    return grid.data[row * grid.width + column]


# 添加浮标：经纬度按 0411 的原点换成地图坐标，报文里的经纬度原样留着回 0154；不带外壳的也收。
@pytest.mark.parametrize("wrapped", [True, False])
def test_add_buoy_converts_to_map_metres(wrapped):
    command = parse_marker_command(_frame(_buoy(7, 120.0, -45.0), wrapped), ORIGIN)
    assert (command.platform, command.command, command.warnings) == (1001, ADD, ())
    marker = command.marker
    assert (marker.mark_id, marker.marker_type, marker.threat_radius) == (7, BUOY, 10.0)
    assert marker.local[0] == pytest.approx((120.0, -45.0), abs=1e-3)
    point = _point(120.0, -45.0)
    assert marker.points == ((point["longitude"], point["latitude"]),)


def test_add_keepout_area_and_point_count_mismatch_warns():
    content = _area(3, [(0, 0), (50, 0), (50, 50), (0, 50)])
    content["pointCount"] = 5
    command = parse_marker_command(_frame(content), ORIGIN)
    assert command.marker.marker_type == KEEPOUT and len(command.marker.local) == 4
    assert command.warnings and "pointCount 5" in command.warnings[0]


def test_buoy_without_threat_radius_warns():
    content = _buoy(1, 0, 0, radius=0)
    command = parse_marker_command(_frame(content), ORIGIN)
    assert command.marker.threat_radius == 0.0
    assert "威胁半径为 0" in command.warnings[0]
    del content["threatingRadius"]
    assert parse_marker_command(_frame(content), ORIGIN).marker.threat_radius == 0.0


# 查询：searchType 没带按 0（所有）；删除用 deleteId，没带 deleteId 时认 markId。
def test_query_and_delete_fields():
    assert parse_marker_command(_frame({"cmdType": QUERY}), ORIGIN).search_type == ALL_TYPES
    query = parse_marker_command(_frame({"platform": 1001, "cmdType": QUERY, "searchType": 2, "markId": 0}), ORIGIN)
    assert (query.platform, query.command, query.search_type) == (1001, QUERY, KEEPOUT)
    delete = parse_marker_command(_frame({"cmdType": DELETE, "deleteId": 9, "markId": 0}), ORIGIN)
    assert (delete.command, delete.delete_id) == (DELETE, 9)
    assert parse_marker_command(_frame({"cmdType": DELETE, "markId": 4}), ORIGIN).delete_id == 4


@pytest.mark.parametrize("content, message", [
    ({"markId": 1}, "cmdType"),
    ({"cmdType": 4}, "cmdType must be"),
    ({"cmdType": "1"}, "cmdType must be an integer"),
    ({"cmdType": ADD, "type": BUOY, "points": []}, "markId"),
    ({"cmdType": ADD, "markId": -1, "type": BUOY, "points": []}, "markId must be in"),
    ({"cmdType": ADD, "markId": 1, "type": 3, "points": []}, "type must be"),
    ({"cmdType": ADD, "markId": 1, "type": BUOY, "points": []}, "exactly 1 point"),
    ({"cmdType": ADD, "markId": 1, "type": KEEPOUT, "points": [{"longitude": 114.4, "latitude": 30.5}] * 2},
     "at least 3 points"),
    ({"cmdType": ADD, "markId": 1, "type": BUOY, "points": [{"longitude": 214.4, "latitude": 30.5}]}, "WGS84"),
    ({"cmdType": ADD, "markId": 1, "type": BUOY, "points": [{"longitude": 114.4}]}, "latitude"),
    ({"cmdType": ADD, "markId": 1, "type": BUOY, "threatingRadius": -1,
      "points": [{"longitude": 114.4, "latitude": 30.5}]}, "threatingRadius"),
    ({"cmdType": QUERY, "searchType": 5}, "searchType"),
    ({"cmdType": DELETE}, "deleteId"),
])
def test_invalid_commands_are_rejected(content, message):
    with pytest.raises(ValueError, match=message):
        parse_marker_command(_frame(content), ORIGIN)
    with pytest.raises(ValueError, match="0153"):
        parse_marker_command("not json", ORIGIN)


# 物标表：同一 markId 再添加时覆盖、位置不变；按类型查询；浮标的圆半径取威胁半径，为 0 时取默认半径。
def test_marker_book_add_replace_query_delete():
    book = MarkerBook()
    buoy = parse_marker_command(_frame(_buoy(1, 10, 20, radius=8)), ORIGIN).marker
    area = parse_marker_command(_frame(_area(2, [(0, 0), (30, 0), (30, 30)])), ORIGIN).marker
    bare = parse_marker_command(_frame(_buoy(3, -10, -20, radius=0)), ORIGIN).marker
    assert not book.add(buoy) and not book.add(area) and not book.add(bare)
    moved = parse_marker_command(_frame(_buoy(1, 40, 20, radius=12)), ORIGIN).marker
    assert book.add(moved)
    assert [marker.mark_id for marker in book.query()] == [1, 2, 3]
    assert [marker.mark_id for marker in book.query(BUOY)] == [1, 3]
    assert [marker.mark_id for marker in book.query(KEEPOUT)] == [2]
    discs = book.discs(default_radius=5.0)
    assert [disc.radius for disc in discs] == [12.0, 5.0]
    assert (discs[0].x, discs[0].y) == pytest.approx((40.0, 20.0), abs=1e-3)
    assert len(book.polygons()) == 1
    assert book.delete(2) and not book.delete(2)
    assert len(book) == 2 and book.polygons() == ()


# 0154：字段按协议，经纬度、威胁半径原样回；没有物标时 targetCount 0。
def test_marker_list_reply():
    book = MarkerBook()
    content = _buoy(11, 5, 6, radius=15)
    book.add(parse_marker_command(_frame(content), ORIGIN).marker)
    book.add(parse_marker_command(_frame(_area(12, [(0, 0), (30, 0), (30, 30)])), ORIGIN).marker)
    reply = make_marker_list(1001, book.query(BUOY))
    assert reply == {"platform": 1001, "targetCount": 1, "targets": [
        {"markId": 11, "type": BUOY, "threatingRadius": 15, "pointCount": 1, "points": content["points"]}]}
    assert make_marker_list(1001, book.query())["targetCount"] == 2
    assert make_marker_list(1001, ()) == {"platform": 1001, "targetCount": 0, "targets": []}


# 物标与 0141 目标画进同一张栅格：禁航区按 marker_margin 外扩；窗口外的物标不算进 0141 的 dropped。
def test_markers_are_rasterized_without_counting_as_dropped():
    grid = rasterize(
        [ObstacleDisc(0.0, 0.0, 2.0)],
        resolution=1.0, max_size=400.0, anchor=(0.0, 0.0),
        marker_discs=[ObstacleDisc(50.0, 0.0, 5.0), ObstacleDisc(5000.0, 0.0, 5.0)],
        marker_keepouts=[((100.0, 100.0), (150.0, 100.0), (150.0, 150.0), (100.0, 150.0))],
        marker_margin=5.0,
    )
    assert grid.dropped == 0
    assert _cell(grid, 0.5, 0.5) == OCCUPIED
    assert _cell(grid, 50.5, 0.5) == OCCUPIED
    assert _cell(grid, 125.5, 125.5) == OCCUPIED
    # 外扩 5 米：多边形外 3 米处占用，8 米处空闲。
    assert _cell(grid, 97.5, 125.5) == OCCUPIED
    assert _cell(grid, 92.5, 125.5) == FREE
    alone = rasterize([], resolution=1.0, max_size=400.0, marker_discs=[ObstacleDisc(30.0, 40.0, 3.0)])
    assert _cell(alone, 30.5, 40.5) == OCCUPIED
