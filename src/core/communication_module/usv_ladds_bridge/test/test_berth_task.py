import json
import math
from copy import deepcopy

import pytest

from common.geodesy import GeoReference
from usv_ladds_bridge.berth_task import parse_berth
from usv_ladds_bridge.single_leg import make_completion


ORIGIN = GeoReference(30.5453, 114.392931)
POINT = {"type": 1, "latitude": 30.546127, "longitude": 114.3938, "speed": 4}


def _content(**changes):
    content = {
        "travelId": 53,
        "taskType": 3,
        "count": 1,
        "points": [deepcopy(POINT)],
        "areasCount": 0,
        "areas": [],
        "guardingHeading": None,
        "guardingRadius": None,
    }
    content.update(changes)
    return content


def test_parse_berth_converts_one_point_and_sets_0212_completion_code():
    message = {
        "head": {"sendPlatform": 1000, "packageSeq": 3},
        "content": _content(),
    }

    route = parse_berth(json.dumps(message), ORIGIN)

    assert route.protocol == "0212"
    assert route.task_type == 3
    assert route.task_finish == 3
    assert route.travel_id == 53
    assert route.sender == 1000
    assert route.wrapped is True
    assert len(route.points) == 1
    assert route.x == pytest.approx(83.38367674866956, abs=1e-9)
    assert route.y == pytest.approx(91.682939134985, abs=1e-9)
    assert route.speed_knots == 4.0
    assert route.speed_mps == pytest.approx(2.057777777777778, abs=1e-15)
    assert route.guard_on_arrival is False
    assert make_completion(route) == {"travelId": 53, "taskType": 3, "taskFinish": 3}


def _out_berth_message(task_type):
    content = {
        "areas": None,
        "areasCount": None,
        "berthCenterLat": None,
        "berthCenterLon": None,
        "berthDir": None,
        "berthHeading": None,
        "berthLength": None,
        "berthSpeed": 1,
        "berthType": None,
        "berthWidth": None,
        "outBerthLat": 30.5472,
        "outBerthLon": 114.3891,
        "taskType": task_type,
        "travelId": 8,
    }
    return json.dumps({"content": content, "head": {"sendPlatform": 1000}})


# 协议原文 1 离泊、2 靠泊；联调约定 3 离泊、4 靠泊。
@pytest.mark.parametrize("task_type, task_finish", [(1, 3), (2, 4), (3, 3), (4, 4)])
def test_parse_berth_uses_out_berth_lat_lon_as_one_waypoint(task_type, task_finish):
    route = parse_berth(_out_berth_message(task_type), ORIGIN)
    expected_x, expected_y, _ = ORIGIN.to_local(30.5472, 114.3891)

    assert len(route.points) == 1
    assert route.travel_id == 8
    assert route.task_type == task_type
    assert route.task_finish == task_finish
    assert route.speed_knots == 1.0
    assert route.x == pytest.approx(expected_x)
    assert route.y == pytest.approx(expected_y)
    assert route.warnings == ()
    assert make_completion(route) == {
        "travelId": 8, "taskType": task_type, "taskFinish": task_finish}


@pytest.mark.parametrize("task_type", [0, 5, 16, 80, True, 2.0])
def test_parse_berth_out_berth_rejects_other_task_types(task_type):
    with pytest.raises(ValueError, match="taskType"):
        parse_berth(_out_berth_message(task_type), ORIGIN)


def test_parse_berth_rejects_multi_point_packet_without_using_first_point():
    points = [deepcopy(POINT), deepcopy(POINT)]
    with pytest.raises(ValueError, match="exactly 1"):
        parse_berth(json.dumps(_content(count=2, points=points)), ORIGIN)
    with pytest.raises(ValueError, match="exactly one point"):
        parse_berth(json.dumps(_content(count=1, points=points)), ORIGIN)


@pytest.mark.parametrize(
    "invalid_point",
    [
        {"type": 2, "latitude": 30.546127, "longitude": 114.3938, "speed": 4},
        {"type": 1, "latitude": 91, "longitude": 114.3938, "speed": 4},
        {"type": 1, "latitude": 30.546127, "longitude": 181, "speed": 4},
        {"type": 1, "latitude": 30.546127, "longitude": 114.3938, "speed": 0},
    ],
)
def test_parse_berth_rejects_invalid_single_point(invalid_point):
    with pytest.raises(ValueError, match=r"points\[0\]"):
        parse_berth(json.dumps(_content(points=[invalid_point])), ORIGIN)


def test_parse_berth_ignores_unused_berth_fields_with_warning():
    route = parse_berth(json.dumps(_content(
        heading=90, berthType=1, dockId=7, areas=[{"funcId": 5}],
    )), ORIGIN)

    assert route.protocol == "0212"
    assert route.task_finish == 3
    assert any("heading" in warning for warning in route.warnings)
    assert any("berthType" in warning for warning in route.warnings)
    assert any("dockId" in warning for warning in route.warnings)
    assert any("areas" in warning for warning in route.warnings)


@pytest.mark.parametrize("task_type", [0, 1, 16, 80, True, 3.0])
def test_parse_berth_rejects_task_type_other_than_departure_or_berthing(task_type):
    with pytest.raises(ValueError, match="taskType"):
        parse_berth(json.dumps(_content(taskType=task_type)), ORIGIN)


def test_parse_berth_berthing_completion_uses_task_type_4():
    route = parse_berth(json.dumps(_content(taskType=4)), ORIGIN)

    assert route.task_type == 4
    assert route.task_finish == 4
    assert route.guard_on_arrival is False
    assert make_completion(route) == {"travelId": 53, "taskType": 4, "taskFinish": 4}


# ---- 带泊位中心和泊位艏向的 0212：矢量平移靠离泊 ----

BERTH_CENTER = (30.54728, 114.3891)


def _vector_message(task_type=4, **changes):
    content = json.loads(_out_berth_message(task_type))["content"]
    content.update(berthCenterLat=BERTH_CENTER[0], berthCenterLon=BERTH_CENTER[1], berthHeading=90)
    content.update(changes)
    return json.dumps({"content": content, "head": {"sendPlatform": 1000}})


# outBerth 仍是唯一的航路点（泊前点/离泊点），berthCenter 和 berthHeading 给出靠好位姿；完成码不变。
@pytest.mark.parametrize("task_type, operation, task_finish", [
    (1, "UNBERTH", 3), (2, "BERTH", 4), (3, "UNBERTH", 3), (4, "BERTH", 4)])
def test_parse_berth_with_berth_pose_gives_vector_berthing(task_type, operation, task_finish):
    route = parse_berth(_vector_message(task_type), ORIGIN)
    out_x, out_y, _ = ORIGIN.to_local(30.5472, 114.3891)
    berth_x, berth_y, _ = ORIGIN.to_local(*BERTH_CENTER)

    assert route.protocol == "0212" and route.task_type == task_type and route.task_finish == task_finish
    assert len(route.points) == 1
    assert (route.x, route.y) == pytest.approx((out_x, out_y))
    assert route.speed_knots == 1.0
    assert route.berth.operation == operation
    assert (route.berth.x, route.berth.y) == pytest.approx((berth_x, berth_y))
    # 真北顺时针 90 度是正东，ROS yaw 为 0。
    assert route.berth.yaw == pytest.approx(0.0)
    assert route.guard_on_arrival is False
    assert route.warnings == ()
    assert make_completion(route) == {"travelId": 8, "taskType": task_type, "taskFinish": task_finish}


# 泊位艏向是真北顺时针度；0 度（正北）是合法值，不能当成没填。
@pytest.mark.parametrize("heading, yaw", [(0, math.pi / 2), (180, -math.pi / 2), (45, math.pi / 4), (360, math.pi / 2)])
def test_berth_heading_is_converted_from_true_north_degrees(heading, yaw):
    route = parse_berth(_vector_message(berthHeading=heading), ORIGIN)
    assert route.berth is not None and route.berth.yaw == pytest.approx(yaw)


def test_berth_heading_270_is_west():
    assert abs(parse_berth(_vector_message(berthHeading=270), ORIGIN).berth.yaw) == pytest.approx(math.pi)


# 三个字段要么都给、要么都不给；给了一部分或数值越界都拒收，不退回单点航路。
@pytest.mark.parametrize("changes, message", [
    ({"berthHeading": None}, "berthHeading"),
    ({"berthCenterLat": None}, "berthCenterLat"),
    ({"berthCenterLon": None}, "berthCenterLon"),
    ({"berthCenterLat": None, "berthCenterLon": None}, "berthCenterLat"),
    ({"berthHeading": 361}, "berthHeading"),
    ({"berthHeading": -1}, "berthHeading"),
    ({"berthHeading": "90"}, "berthHeading"),
    ({"berthCenterLat": 91}, "berthCenterLat"),
    ({"berthCenterLon": 181}, "berthCenterLon"),
])
def test_incomplete_or_invalid_berth_pose_is_rejected(changes, message):
    with pytest.raises(ValueError, match=message):
        parse_berth(_vector_message(**changes), ORIGIN)


# 旧的 points 单点格式没有泊前点字段，不能带泊位位姿。
def test_legacy_points_format_cannot_carry_a_berth_pose():
    with pytest.raises(ValueError, match="outBerthLat"):
        parse_berth(json.dumps(_content(
            berthCenterLat=BERTH_CENTER[0], berthCenterLon=BERTH_CENTER[1], berthHeading=90)), ORIGIN)


# 三个字段都为 null 的联调报文仍是单点航路。
def test_null_berth_pose_keeps_single_point_route():
    assert parse_berth(_out_berth_message(4), ORIGIN).berth is None
    assert parse_berth(json.dumps(_content()), ORIGIN).berth is None


# 泊位位姿进入指纹：同一个泊前点换了泊位或艏向就是不同的任务内容。
def test_berth_pose_is_part_of_the_fingerprint():
    base = parse_berth(_vector_message(), ORIGIN).fingerprint
    assert parse_berth(_vector_message(), ORIGIN).fingerprint == base
    assert parse_berth(_vector_message(berthHeading=91), ORIGIN).fingerprint != base
    assert parse_berth(_vector_message(berthCenterLat=30.54729), ORIGIN).fingerprint != base
    assert parse_berth(_out_berth_message(4), ORIGIN).fingerprint != base


# 矢量靠离泊用上了泊位艏向；其余泊位描述字段仍未使用，有值时给出警告。
def test_vector_berthing_warns_about_unused_berth_description_fields():
    route = parse_berth(_vector_message(berthDir=1, berthLength=12.0, berthWidth=8.0, berthType=2), ORIGIN)
    for name in ("berthDir", "berthLength", "berthWidth", "berthType"):
        assert any(name in warning and "矢量平移" in warning for warning in route.warnings), name
    assert not any("berthHeading" in warning for warning in route.warnings)
