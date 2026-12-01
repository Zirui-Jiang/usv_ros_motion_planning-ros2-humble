import json
from copy import deepcopy
from dataclasses import FrozenInstanceError
import math
from types import SimpleNamespace

import pytest

from common.geodesy import GeoReference
from usv_ladds_bridge.route_task import modify_resume_index, parse_route, parse_task_terminate
from usv_ladds_bridge.single_leg import parse_single_leg


ORIGIN = GeoReference(30.5453, 114.392931)
POINTS = [
    {"type": 1, "latitude": 30.546127, "longitude": 114.3938, "speed": 2},
    {"type": 1, "latitude": 30.546227, "longitude": 114.3938, "speed": 4},
    {"type": 1, "latitude": 30.546327, "longitude": 114.3938, "speed": 2},
]


def _content(points=POINTS, count=None):
    return {
        "travelId": 58,
        "taskType": 16,
        "count": len(points) if count is None else count,
        "points": deepcopy(points),
        "areasCount": 0,
        "areas": [],
    }


def test_parse_route_preserves_three_point_position_and_segment_speed_order():
    message = {
        "head": {"sendPlatform": 1000, "packageSeq": 3},
        "content": _content(),
    }

    route = parse_route(json.dumps(message), ORIGIN)

    assert route.travel_id == 58
    assert route.task_finish == 1
    assert route.sender == 1000
    assert route.identity == (1000, 58)
    assert route.wrapped is True
    assert len(route.points) == 3
    assert [(point.x, point.y) for point in route.points] == pytest.approx([
        (83.38367674866956, 91.682939134985),
        (83.38359129340336, 102.76910894104553),
        (83.38350583759512, 113.85527891640633),
    ], abs=1e-9)
    assert [point.speed_knots for point in route.points] == [2.0, 4.0, 2.0]
    assert [point.speed_mps for point in route.points] == pytest.approx([
        1.028888888888889, 2.057777777777778, 1.028888888888889,
    ], abs=1e-15)
    assert len(route.fingerprint) == 64


@pytest.mark.parametrize("count", [1, 2, 4, 0, 256])
def test_parse_route_rejects_count_that_does_not_match_three_points(count):
    with pytest.raises(ValueError, match="count"):
        parse_route(json.dumps(_content(count=count)), ORIGIN)


@pytest.mark.parametrize(
    "invalid_point",
    [
        {"type": 2, "latitude": 30.546227, "longitude": 114.3938, "speed": 4},
        {"type": 1, "latitude": 91, "longitude": 114.3938, "speed": 4},
        {"type": 1, "latitude": 30.546227, "longitude": 181, "speed": 4},
        {"type": 1, "latitude": 30.546227, "longitude": 114.3938, "speed": 0},
        {"type": 1, "latitude": 30.546227, "longitude": 114.3938, "speed": True},
    ],
)
def test_parse_route_rejects_whole_packet_when_a_later_point_is_invalid(invalid_point):
    points = deepcopy(POINTS)
    points[1] = invalid_point

    with pytest.raises(ValueError, match=r"points\[1\]"):
        parse_route(json.dumps(_content(points=points)), ORIGIN)


def test_null_point_type_runs_as_a_line_point_with_one_warning():
    points = deepcopy(POINTS)
    for point in points:
        point["type"] = None
    route = parse_route(json.dumps(_content(points=points)), ORIGIN)
    assert [waypoint.point_type for waypoint in route.points] == [1, 1, 1]
    assert sum("type 为 null" in note for note in route.warnings) == 1


@pytest.mark.parametrize("count", [1, 255])
def test_parse_route_accepts_documented_point_count_boundaries(count):
    points = [deepcopy(POINTS[0]) for _ in range(count)]

    route = parse_route(json.dumps(_content(points=points)), ORIGIN)

    assert len(route.points) == count


@pytest.mark.parametrize("count", [0, 256])
def test_parse_route_rejects_point_count_outside_protocol_range(count):
    points = [deepcopy(POINTS[0]) for _ in range(count)]

    with pytest.raises(ValueError, match=r"\[1, 255\]"):
        parse_route(json.dumps(_content(points=points)), ORIGIN)


def test_route_and_points_are_immutable_and_first_point_properties_support_leg_book():
    route = parse_route(json.dumps(_content()), ORIGIN)

    assert isinstance(route.points, tuple)
    assert route.x == route.points[0].x
    assert route.y == route.points[0].y
    assert route.speed_mps == route.points[0].speed_mps
    with pytest.raises(FrozenInstanceError):
        route.travel_id = 59
    with pytest.raises(FrozenInstanceError):
        route.points[0].x = 0.0


def test_single_point_route_matches_public_single_leg_contract():
    content = _content(points=[POINTS[0]])

    route = parse_route(json.dumps(content), ORIGIN)
    leg = parse_single_leg(json.dumps(content), ORIGIN)

    assert route.travel_id == leg.travel_id
    assert route.sender == leg.sender
    assert route.x == leg.x
    assert route.y == leg.y
    assert route.speed_knots == leg.speed_knots
    assert route.speed_mps == leg.speed_mps
    assert route.fingerprint == leg.fingerprint


def test_existing_single_leg_parser_still_rejects_multi_point_route():
    with pytest.raises(ValueError, match="count must be exactly 1"):
        parse_single_leg(json.dumps(_content()), ORIGIN)


# 361 表示不限制值守艏向。
@pytest.mark.parametrize('heading,yaw', [(None, None), (0, math.pi / 2), (90, 0), (360, math.pi / 2), (361, None)])
def test_guard_route_preserves_optional_true_heading(heading, yaw):
    content = dict(_content(), taskType=80, guardingHeading=heading)
    route = parse_route(json.dumps(content), ORIGIN)
    assert route.guard_on_arrival is True
    assert route.task_type == 80
    assert route.task_finish == 2
    if yaw is None:
        assert route.guard_heading is None
    else:
        assert route.guard_heading == pytest.approx(yaw)
    assert len(route.points) == 3


def test_guard_fingerprint_distinguishes_null_zero_and_route_task_type():
    variants = [_content(), dict(_content(), taskType=80),
                dict(_content(), taskType=80, guardingHeading=0)]
    assert len({parse_route(json.dumps(v), ORIGIN).fingerprint for v in variants}) == 3


@pytest.mark.parametrize('heading', [True, '90', -1, 362, float('nan'), float('inf')])
def test_guard_route_rejects_invalid_heading(heading):
    with pytest.raises(ValueError, match='guardingHeading'):
        parse_route(json.dumps(dict(_content(), taskType=80, guardingHeading=heading)), ORIGIN)


def test_guard_regions_and_radius_are_explicitly_unapplied():
    route = parse_route(json.dumps(dict(_content(), taskType=80,
        areas=[{'funcId': 5, 'polygon': []}], areasCount=None, guardingRadius=10)), ORIGIN)
    assert any('未应用区域约束' in warning for warning in route.warnings)
    assert any('guardingRadius' in warning for warning in route.warnings)
    assert route.guard_heading is None


# 1110 版：16 航渡、17 航渡-避碰关闭都按航路走（17 提示按普通航渡执行）；
# 1110 版从 0211 去掉的 0 修改航路、0x12 巡逻仍照收（巡逻提示不循环）；不认识的类型不受理。
@pytest.mark.parametrize('task_type, warning', [
    (0, None), (16, None), (17, '避碰关闭'), (0x12, '巡逻')])
def test_route_task_types(task_type, warning):
    route = parse_route(json.dumps(dict(_content(), taskType=task_type)), ORIGIN)
    assert route.task_type == task_type and not route.guard_on_arrival and route.task_finish == 1
    assert not route.timed and all(point.arrive_time is None for point in route.points)
    if warning is None:
        assert route.warnings == ()
    else:
        assert len(route.warnings) == 1 and warning in route.warnings[0]


def _timed_content(times, speed=0):
    points = [dict(point, speed=speed, time=value) for point, value in zip(POINTS, times)]
    for point in points:
        if point['time'] is None:
            del point['time']
    return dict(_content(points), taskType=20)


# 时间航渡（20）：按各点的 time（相对开始时间的秒数）走，不看 speed（前端置 0）；time 为 0、全 1 或没带时该点不限时。
def test_timed_transit_takes_arrival_times_and_ignores_speed():
    route = parse_route(json.dumps(_timed_content([60, 0xFFFFFFFF, 200.0])), ORIGIN)
    assert route.timed and route.task_type == 20 and route.warnings == ()
    assert [point.arrive_time for point in route.points] == [60.0, None, 200.0]
    assert [point.speed_mps for point in route.points] == [0.0, 0.0, 0.0]
    untimed = parse_route(json.dumps(_timed_content([0, None, 200])), ORIGIN)
    assert [point.arrive_time for point in untimed.points] == [None, None, 200.0]
    # 到达耗时不同就是不同的航线。
    assert route.fingerprint != untimed.fingerprint
    # 带着航速也不看。
    assert parse_route(json.dumps(_timed_content([60, 120, 200], speed=8)), ORIGIN).points[0].speed_mps == 0.0


@pytest.mark.parametrize('times, match', [
    ([0, 0, 0], 'at least one'), ([None, None, 0xFFFFFFFF], 'at least one'),
    ([100, 100, 200], 'increase'), ([100, 0, 50], 'increase'), ([-1, 100, 200], 'negative'),
    (['60', 100, 200], 'time')])
def test_timed_transit_rejects_unusable_times(times, match):
    with pytest.raises(ValueError, match=match):
        parse_route(json.dumps(_timed_content(times)), ORIGIN)


# 其余任务不看 time：置 0、乱填都不影响，指纹也不变。
def test_other_task_types_ignore_time():
    plain = parse_route(json.dumps(_content()), ORIGIN)
    points = [dict(point, time=value) for point, value in zip(POINTS, (0, 'x', -5))]
    route = parse_route(json.dumps(_content(points)), ORIGIN)
    assert route.fingerprint == plain.fingerprint
    assert all(point.arrive_time is None for point in route.points)


# 1110 版新增的值守类型：1 绕圆、2 随漂记下值守类型和半径（米），不再提示未适配；不认识的类型按定点值守并告警。
@pytest.mark.parametrize('guard_type', [1, 2])
def test_guard_type_and_radius_are_recorded(guard_type):
    route = parse_route(json.dumps(dict(_content(), taskType=80, guardingType=guard_type,
                                        guardingRadius=35.5)), ORIGIN)
    assert route.guard_type == guard_type and route.guard_radius == 35.5 and route.guard_on_arrival
    assert route.warnings == ()


def test_unknown_guard_type_falls_back_to_position_hold():
    route = parse_route(json.dumps(dict(_content(), taskType=80, guardingType=3, guardingRadius=10)), ORIGIN)
    assert route.guard_type is None and route.guard_radius is None
    assert any('未知值守类型' in warning for warning in route.warnings)
    assert any('guardingRadius 未适配' in warning for warning in route.warnings)


# 绕圆、随漂不看值守艏向（提示一句），半径不能为负；没给半径时为 None，由决策用默认半径。
def test_orbit_and_drift_drop_the_guard_heading_and_check_the_radius():
    route = parse_route(json.dumps(dict(_content(), taskType=80, guardingType=1, guardingHeading=90)), ORIGIN)
    assert route.guard_heading is None and route.guard_radius is None
    assert any('不看值守艏向' in warning for warning in route.warnings)
    free = parse_route(json.dumps(dict(_content(), taskType=80, guardingType=2, guardingHeading=361)), ORIGIN)
    assert free.warnings == ()
    with pytest.raises(ValueError, match='guardingRadius'):
        parse_route(json.dumps(dict(_content(), taskType=80, guardingType=2, guardingRadius=-1)), ORIGIN)


def test_guard_type_and_radius_change_the_fingerprint_only_when_given():
    plain = parse_route(json.dumps(dict(_content(), taskType=80)), ORIGIN)
    circle = parse_route(json.dumps(dict(_content(), taskType=80, guardingType=1)), ORIGIN)
    drift = parse_route(json.dumps(dict(_content(), taskType=80, guardingType=2)), ORIGIN)
    wide = parse_route(json.dumps(dict(_content(), taskType=80, guardingType=2, guardingRadius=50)), ORIGIN)
    assert len({plain.fingerprint, circle.fingerprint, drift.fingerprint, wide.fingerprint}) == 4
    assert plain.guard_type is None and plain.warnings == ()


def test_guard_type_must_be_an_integer_on_a_guard_task_and_is_ignored_elsewhere():
    with pytest.raises(ValueError, match='guardingType'):
        parse_route(json.dumps(dict(_content(), taskType=80, guardingType='1')), ORIGIN)
    route = parse_route(json.dumps(dict(_content(), guardingType=1)), ORIGIN)
    assert route.guard_type is None and route.warnings == ()


@pytest.mark.parametrize('task_type', [1, 0x20])
def test_other_task_types_are_refused(task_type):
    with pytest.raises(ValueError, match='taskType'):
        parse_route(json.dumps(dict(_content(), taskType=task_type)), ORIGIN)


# 禁航区（0211 的 funcId 0）跟着航线走；其他区域只告警。
def _area(func_id, corners):
    polygon = []
    for x, y in corners:
        latitude, longitude, _ = ORIGIN.to_geographic(x, y)
        polygon.append({'areaLongitude': longitude, 'areaLatitude': latitude})
    return {'funcId': func_id, 'polygonCount': len(polygon), 'polygon': polygon}


FAR = ((1000.0, 1000.0), (1100.0, 1000.0), (1100.0, 1100.0))


def test_keepouts_travel_with_the_route():
    route = parse_route(json.dumps(dict(_content(), areasCount=2, areas=[_area(0, FAR), _area(1, FAR)])), ORIGIN)
    assert len(route.points) == 3 and len(route.keepouts) == 1 and '入场区' in route.warnings[0]


# 值守半径、值守艏向只对值守任务有意义，航渡带了（如 361）不看。
def test_guarding_fields_are_ignored_on_a_route():
    route = parse_route(json.dumps(dict(_content(), guardingRadius=0, guardingHeading=361)), ORIGIN)
    assert route.warnings == () and route.guard_heading is None


# 1103 文档的 0211 没有 travelId，外壳也可以没有 head；回报时航线号填 0。
def test_document_form_without_travel_id_and_head():
    content = _content()
    del content['travelId']
    route = parse_route(json.dumps({'content': content}), ORIGIN)
    assert route.travel_id == 0 and route.sender is None and route.platform is None
    assert route.wrapped and len(route.points) == 3


def test_platform_comes_from_the_head():
    route = parse_route(json.dumps({'head': {'sendPlatform': 1001, 'recvPlatform': 1000}, 'content': _content()}),
                        ORIGIN)
    assert (route.sender, route.platform) == (1001, 1000)


# 直线段的点（区间起点、点线、区间终点）照常走；类型原样留给 0236。
def test_straight_point_types_are_kept():
    points = deepcopy(POINTS)
    points[0]['type'], points[2]['type'] = 0, 6
    route = parse_route(json.dumps(_content(points)), ORIGIN)
    assert [point.point_type for point in route.points] == [0, 1, 6]


# 圆弧点和虚点走不了，整包拒收；值守中心点只在 0x50 任务里有效。
@pytest.mark.parametrize('point_type', [2, 3, 4, 5, 7, 8, 9])
def test_arc_points_are_refused(point_type):
    points = deepcopy(POINTS)
    points[1]['type'] = point_type
    with pytest.raises(ValueError, match=r'points\[1\]\.type'):
        parse_route(json.dumps(_content(points)), ORIGIN)


def test_guard_center_point_is_valid_on_a_guard_task():
    points = deepcopy(POINTS)
    points[2]['type'] = 9
    route = parse_route(json.dumps(dict(_content(points), taskType=80)), ORIGIN)
    assert route.guard_on_arrival and route.points[-1].point_type == 9


@pytest.mark.parametrize('count', [1, 255])
def test_guard_route_accepts_single_and_maximum_waypoint_count(count):
    route = parse_route(json.dumps(dict(_content(points=[POINTS[0]] * count), taskType=80)), ORIGIN)
    assert len(route.points) == count
    assert route.guard_on_arrival


# 0235 任务终止/继续：带不带 head/content 都行，platform 可缺；taskTerminate 只能是整数 0、1。
def test_parse_task_terminate():
    assert parse_task_terminate(json.dumps({'head': {'sendPlatform': 1000},
                                            'content': {'platform': 1001, 'taskTerminate': 1}})) == (True, 1001)
    assert parse_task_terminate(json.dumps({'taskTerminate': 0})) == (False, None)
    for content in ({'taskTerminate': 2}, {'taskTerminate': 1.0}, {'platform': 1001}, {'taskTerminate': 1, 'platform': '1'}):
        with pytest.raises(ValueError):
            parse_task_terminate(json.dumps({'content': content}))


# 航渡的 endType：1 结束后转随漂值守（半径取 guardingRadius，0 或没带用默认），2 转定点位控（艏向不限制），
# 3、没带和不认识的值正常结束；0052 仍按航渡完成报。
def test_end_type_turns_a_transit_into_drift_guard_or_position_hold():
    drift = parse_route(json.dumps(dict(_content(), endType=1, guardingRadius=35.5, guardingHeading=90)), ORIGIN)
    assert drift.guard_on_arrival and drift.end_type == 1 and drift.guard_type == 2 and drift.guard_radius == 35.5
    assert drift.guard_heading is None and drift.task_finish == 1 and drift.warnings == ()
    default = parse_route(json.dumps(dict(_content(), taskType=17, endType=1, guardingRadius=0)), ORIGIN)
    assert default.guard_type == 2 and default.guard_radius is None
    hold = parse_route(json.dumps(dict(_content(), endType=2, guardingHeading=90)), ORIGIN)
    assert hold.guard_on_arrival and hold.end_type == 2 and hold.guard_type is None and hold.guard_heading is None
    plain = parse_route(json.dumps(_content()), ORIGIN)
    normal = parse_route(json.dumps(dict(_content(), endType=3)), ORIGIN)
    assert not normal.guard_on_arrival and normal.end_type is None and normal.fingerprint == plain.fingerprint
    assert len({plain.fingerprint, drift.fingerprint, hold.fingerprint}) == 3
    unknown = parse_route(json.dumps(dict(_content(), endType=9)), ORIGIN)
    assert not unknown.guard_on_arrival and any('endType 9' in warning for warning in unknown.warnings)
    with pytest.raises(ValueError, match='endType'):
        parse_route(json.dumps(dict(_content(), endType='1')), ORIGIN)
    with pytest.raises(ValueError, match='guardingRadius'):
        parse_route(json.dumps(dict(_content(), endType=1, guardingRadius=-1)), ORIGIN)


# endType 只对航渡（16、17）有意义，值守任务带了不看。
def test_end_type_is_ignored_on_a_guard_task():
    route = parse_route(json.dumps(dict(_content(), taskType=80, endType=1)), ORIGIN)
    assert route.end_type is None and route.guard_type is None and route.guard_on_arrival


# loopCount：没带、1 走一遍，0 一直循环；全小写的 loopcount 也收；负数、非整数拒收。
def test_loop_count_is_recorded():
    plain = parse_route(json.dumps(_content()), ORIGIN)
    assert plain.loop_count == 1
    once = parse_route(json.dumps(dict(_content(), loopCount=1)), ORIGIN)
    assert once.loop_count == 1 and once.fingerprint == plain.fingerprint
    twice = parse_route(json.dumps(dict(_content(), loopCount=2)), ORIGIN)
    forever = parse_route(json.dumps(dict(_content(), loopcount=0)), ORIGIN)
    assert twice.loop_count == 2 and forever.loop_count == 0
    assert len({plain.fingerprint, twice.fingerprint, forever.fingerprint}) == 3
    for bad in (-1, 1.5, '2'):
        with pytest.raises(ValueError, match='loopCount'):
            parse_route(json.dumps(dict(_content(), loopCount=bad)), ORIGIN)


# 循环只认航渡（16）：时间航渡、避碰关闭的航渡、值守带了不看（不校验、不告警）。
# 循环不了的情况：单个航点只走一遍并告警；航点超过 254 个拒收；一直循环时 endType 不会执行，告警。
def test_loop_count_limits():
    single = parse_route(json.dumps(dict(_content(POINTS[:1]), loopCount=3)), ORIGIN)
    assert single.loop_count == 1 and any('只有一个航点' in warning for warning in single.warnings)
    timed = [dict(point, time=60 * (index + 1)) for index, point in enumerate(POINTS)]
    route = parse_route(json.dumps(dict(_content(timed), taskType=20, loopCount=0)), ORIGIN)
    assert route.loop_count == 1 and route.warnings == ()
    plain = parse_route(json.dumps(dict(_content(timed), taskType=20)), ORIGIN)
    assert route.fingerprint == plain.fingerprint
    for task_type in (17, 80):
        other = parse_route(json.dumps(dict(_content(), taskType=task_type, loopCount='x')), ORIGIN)
        assert other.loop_count == 1 and not any('loopCount' in warning for warning in other.warnings)
    with pytest.raises(ValueError, match='254'):
        parse_route(json.dumps(dict(_content(POINTS * 85), loopCount=2)), ORIGIN)
    assert parse_route(json.dumps(dict(_content(POINTS * 85))), ORIGIN).loop_count == 1
    endless = parse_route(json.dumps(dict(_content(), loopCount=0, endType=1)), ORIGIN)
    assert endless.loop_count == 0 and any('不会执行' in warning for warning in endless.warnings)


# 航路修改（0）：新航线开头与已走过的点一致的部分跳过，从第一个没走过的点接着走；
# 已走过的点被改了就从那个点走；新航线的点都已走过时只开往最后一个点。
def test_modify_resume_index():
    def points(*coordinates):
        return [SimpleNamespace(x=x, y=y) for x, y in coordinates]

    old = points((0, 0), (0, 100), (0, 200), (0, 300))
    changed_tail = points((0, 0), (0, 100), (50, 200), (50, 300), (50, 400))
    assert modify_resume_index(old, changed_tail, 2) == (2, '')
    assert modify_resume_index(old, changed_tail, 0) == (0, '')
    # 1 米以内算没改（经纬度换算的舍入）。
    assert modify_resume_index(old, points((0.5, 0), (0, 100.5), (9, 9)), 2) == (2, '')
    index, warning = modify_resume_index(old, points((0, 0), (20, 100), (0, 200)), 2)
    assert index == 1 and '第 2 个航点' in warning
    index, warning = modify_resume_index(old, points((0, 0), (0, 100)), 2)
    assert index == 1 and '都已走过' in warning
    # 进度超出原航线时按原航线的点数算。
    assert modify_resume_index(old, changed_tail, 9)[0] == 2
