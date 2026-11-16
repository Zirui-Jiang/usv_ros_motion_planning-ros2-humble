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


# 2026-11-12 前端定 64 离泊、65 靠泊、63 抵泊；旧版协议 1 离泊、2 靠泊，更早联调约定 3 离泊、4 靠泊，都照收。
@pytest.mark.parametrize("task_type, task_finish", [(64, 3), (65, 4), (63, 1), (1, 3), (2, 4), (3, 3), (4, 4)])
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


@pytest.mark.parametrize("task_type", [0, 5, 16, 62, 66, 80, True, 2.0])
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
    (64, "UNBERTH", 3), (65, "BERTH", 4), (1, "UNBERTH", 3), (2, "BERTH", 4), (3, "UNBERTH", 3), (4, "BERTH", 4)])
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


# 给了泊位中心就按矢量平移执行，三个字段缺一个或数值越界都拒收，不退回单点航路。
@pytest.mark.parametrize("changes, message", [
    ({"berthHeading": None}, "berthHeading"),
    ({"berthCenterLat": None}, "berthCenterLat"),
    ({"berthCenterLon": None}, "berthCenterLon"),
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


# 上位机 2026-10-15 联调发来的离泊报文原样：泊位中心为 null、只给离泊点和艏向（船就在泊位上）。
# 解析成"以船位为泊位"的离泊目标，艏向取 berthHeading；船位由航路适配器受理时填，完成回离泊码 3。
UPPER_COMPUTER_UNBERTH = {
    "content": {
        "areas": None, "areasCount": None, "berthCenterLat": None, "berthCenterLon": None,
        "berthDir": None, "berthHeading": 90, "berthLength": None, "berthSpeed": 16,
        "berthType": None, "berthWidth": None, "outBerthLat": 39.941483710845375,
        "outBerthLon": 116.33994070434356, "taskType": 1, "travelId": 12,
    },
    "head": {"packageSeq": 119, "packageType": 0, "recvPlatform": 1000, "sendPlatform": 1000,
             "time": "2026-10-15 20:45:23.680"},
}


def test_unberth_without_berth_center_unberths_from_the_vessel_position():
    route = parse_berth(json.dumps(UPPER_COMPUTER_UNBERTH), ORIGIN)
    assert route.berth.operation == "UNBERTH" and route.berth.at_vessel
    assert route.berth.yaw == pytest.approx(0.0)
    assert (route.travel_id, route.task_type, route.task_finish) == (12, 1, 3)
    assert len(route.points) == 1 and route.points[0].speed_knots == 16
    assert not any("berthHeading" in warning for warning in route.warnings)


# 只有离泊才以船位为泊位；靠泊不给泊位中心时仍按单点航路开到 outBerth。
@pytest.mark.parametrize("changes", [{"taskType": 65}, {"taskType": 2}, {"taskType": 4}])
def test_berth_center_null_otherwise_keeps_single_point_route(changes):
    message = deepcopy(UPPER_COMPUTER_UNBERTH)
    message["content"].update(changes)
    assert parse_berth(json.dumps(message), ORIGIN).berth is None


# 离泊可以不给 berthHeading（航路适配器填船的当前艏向，到点不转）；靠泊仍必须给。
@pytest.mark.parametrize("task_type, berth_type", [(64, 65), (1, 2), (3, 4)])
def test_unberth_berth_heading_is_optional(task_type, berth_type):
    message = deepcopy(UPPER_COMPUTER_UNBERTH)
    message["content"].update(taskType=task_type, berthHeading=None)
    at_vessel = parse_berth(json.dumps(message), ORIGIN).berth
    assert at_vessel.operation == "UNBERTH" and at_vessel.at_vessel and at_vessel.yaw is None
    centered = parse_berth(_vector_message(task_type, berthHeading=None), ORIGIN)
    assert centered.berth.operation == "UNBERTH" and centered.berth.yaw is None
    assert not any("berthHeading" in warning for warning in centered.warnings)
    with pytest.raises(ValueError, match="berthHeading"):
        parse_berth(_vector_message(task_type, berthHeading=400), ORIGIN)
    with pytest.raises(ValueError, match="berthHeading"):
        parse_berth(_vector_message(berth_type, berthHeading=None), ORIGIN)


def test_unberth_without_berth_center_rejects_invalid_heading():
    message = deepcopy(UPPER_COMPUTER_UNBERTH)
    message["content"]["berthHeading"] = 400
    with pytest.raises(ValueError, match="berthHeading"):
        parse_berth(json.dumps(message), ORIGIN)


def _resolve_unberth(leg, vessel_pose, age=0.0):
    import time
    from types import SimpleNamespace
    from usv_ladds_bridge.route_node import RouteNode

    node = SimpleNamespace(vessel_pose=vessel_pose, vessel_pose_at=time.monotonic() - age)
    return RouteNode._resolve_unberth(node, leg)


# 航路适配器受理时：离泊点在船 0.5～30 米内就换成以当前船位为泊位的平移离泊，否则退回单点航路并告警。
def test_route_node_resolves_unberth_at_vessel_position():
    pytest.importorskip("rclpy")
    leg = parse_berth(json.dumps(UPPER_COMPUTER_UNBERTH), ORIGIN)
    point = leg.points[0]

    # 船头朝北（yaw π/2）时向右舷横移；报文的 berthHeading 90（正东，yaw 0）是到点后要转到的艏向，原样传给决策。
    near = _resolve_unberth(leg, (point.x - 10.0, point.y, math.pi / 2))
    assert near.berth.operation == "UNBERTH" and not near.berth.at_vessel
    assert (near.berth.x, near.berth.y) == pytest.approx((point.x - 10.0, point.y))
    assert near.berth.yaw == pytest.approx(0.0) and near.warnings == leg.warnings
    # 不给 berthHeading 时离泊后的艏向取船的当前艏向，到点不转。
    message = deepcopy(UPPER_COMPUTER_UNBERTH)
    message["content"]["berthHeading"] = None
    headless = _resolve_unberth(parse_berth(json.dumps(message), ORIGIN), (point.x - 10.0, point.y, math.pi / 2))
    assert headless.berth.yaw == pytest.approx(math.pi / 2)
    for far in (_resolve_unberth(leg, (point.x - 107.0, point.y, 0.0)),
                _resolve_unberth(leg, (point.x, point.y + 10.0, 0.0), age=5.0),
                _resolve_unberth(leg, None)):
        assert far.berth is None
        assert any("离泊不平移" in warning for warning in far.warnings)


# 给了泊位中心的离泊：泊位位置照报文；给了 berthHeading 就不用船位，原样提交；不给时离泊后的艏向取船的当前艏向。
def test_route_node_unberth_with_berth_center_uses_berth_heading():
    pytest.importorskip("rclpy")
    leg = parse_berth(_vector_message(1), ORIGIN)
    assert _resolve_unberth(leg, None) is leg
    headless = parse_berth(_vector_message(1, berthHeading=None), ORIGIN)
    resolved = _resolve_unberth(headless, (headless.berth.x + 0.3, headless.berth.y, -math.pi / 2))
    assert (resolved.berth.x, resolved.berth.y) == pytest.approx((headless.berth.x, headless.berth.y))
    assert resolved.berth.yaw == pytest.approx(-math.pi / 2) and resolved.warnings == headless.warnings
    stale = _resolve_unberth(headless, (headless.berth.x, headless.berth.y, 0.0), age=5.0)
    assert stale.berth is None and any("没有新鲜的船位" in warning for warning in stale.warnings)
    berthing = parse_berth(_vector_message(2), ORIGIN)
    assert _resolve_unberth(berthing, (0.0, 0.0, 1.0)) is berthing


# 里程计四元数换成 ROS yaw；非有限值不更新船位。
def test_route_node_odometry_records_vessel_heading():
    pytest.importorskip("rclpy")
    from types import SimpleNamespace
    from nav_msgs.msg import Odometry
    from usv_ladds_bridge.route_node import RouteNode

    node = SimpleNamespace(vessel_pose=None, vessel_pose_at=float("-inf"))
    message = Odometry()
    message.pose.pose.position.x, message.pose.pose.position.y = 487.998, -400.415
    message.pose.pose.orientation.z = math.sin(math.pi / 4)
    message.pose.pose.orientation.w = math.cos(math.pi / 4)
    RouteNode._odometry(node, message)
    assert node.vessel_pose == pytest.approx((487.998, -400.415, math.pi / 2))
    message.pose.pose.position.x = float("nan")
    RouteNode._odometry(node, message)
    assert node.vessel_pose[0] == pytest.approx(487.998)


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


# 1109 文档形式的 0212：没有 travelId，外壳可以没有 head；回报时航线号填 0；areas 只告警。
def test_document_form_without_travel_id_and_head():
    content = {"taskType": 2, "outBerthLon": 116.335, "outBerthLat": 39.946, "berthCenterLon": 116.3353,
               "berthCenterLat": 39.946, "berthHeading": 90.0, "berthType": 1, "berthWidth": 10.0, "berthLength": 30.0,
               "berthSpeed": 2.0, "berthDir": 0, "areasCount": 2,
               "areas": [{"funcId": 4, "polygonCount": 3, "polygon": [
                   {"areaLongitude": 116.340, "areaLatitude": 39.950}, {"areaLongitude": 116.341, "areaLatitude": 39.950},
                   {"areaLongitude": 116.341, "areaLatitude": 39.951}]},
                   {"funcId": 5, "polygonCount": 0, "polygon": []}]}
    route = parse_berth(json.dumps({"content": content}), GeoReference(39.9450901, 116.3342309))
    assert route.travel_id == 0 and route.sender is None and route.berth is not None and route.task_finish == 4
    assert len(route.keepouts) == 1 and any("靠泊区" in warning for warning in route.warnings)



# 抵泊（63）只开到抵泊点：给了泊位中心和艏向也按单点航路执行，不告警，完成回 taskFinish 1。
def test_arrive_at_berth_is_a_single_point_route_even_with_a_berth_pose():
    route = parse_berth(_vector_message(63, berthDir=1), ORIGIN)
    assert route.berth is None and route.warnings == () and len(route.points) == 1
    assert make_completion(route) == {"travelId": 8, "taskType": 63, "taskFinish": 1}


# 任务报文带 taskId 时 0052 原样带回（整数或字符串）；没带不加；别的类型不回传并告警，任务照收。
def test_task_id_is_echoed_in_the_completion():
    assert make_completion(parse_berth(_vector_message(65, taskId=7001), ORIGIN)) == {
        "travelId": 8, "taskType": 65, "taskFinish": 4, "taskId": 7001}
    assert make_completion(parse_berth(_vector_message(64, taskId="T-9"), ORIGIN))["taskId"] == "T-9"
    assert "taskId" not in make_completion(parse_berth(_vector_message(64, taskId=None), ORIGIN))
    odd = parse_berth(_vector_message(64, taskId=[1]), ORIGIN)
    assert "taskId" not in make_completion(odd) and any("taskId" in warning for warning in odd.warnings)
