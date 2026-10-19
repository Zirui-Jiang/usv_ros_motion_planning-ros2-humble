import json
import math

import pytest

from common.geodesy import GeoReference
from usv_ladds_bridge.route_locate import locate_vessel, make_segment_report, parse_full_route


ORIGIN = GeoReference(39.9450901, 116.3342309)
HEAD = {
    "packageSeq": 54,
    "packageType": 0,
    "recvPlatform": 1000,
    "sendPlatform": 1000,
    "time": "2026-10-14 16:31:03.385",
}
# 航段 1 为 A-B-C-D-E，航段 2 为 F-G-H，坐标是 ENU 米。
SEGMENT_1 = [(0.0, 0.0), (100.0, 0.0), (200.0, 0.0), (200.0, 100.0), (100.0, 100.0)]
SEGMENT_2 = [(0.0, 100.0), (0.0, 200.0), (100.0, 200.0)]
RADIUS = 3.0


# 用米制坐标造 0254 的 content：按原点反算经纬度，解析后应回到同一组坐标。
def _content(*segments, task_numbers=None):
    numbers = range(1, len(segments) + 1) if task_numbers is None else task_numbers
    return {
        "taskPoints": [
            {
                "taskNo": task_no,
                "taskPoints": [
                    dict(zip(("latitude", "longitude"), ORIGIN.to_geographic(x, y)[:2]))
                    for x, y in points
                ],
            }
            for task_no, points in zip(numbers, segments)
        ],
        "travelId": 3,
    }


def _route(*segments):
    return parse_full_route(json.dumps({"content": _content(*segments), "head": HEAD}), ORIGIN)


# 展平成数值列表：Ubuntu 22.04 自带的 pytest 对元组列表的 approx 只做精确比较。
def _flat(points):
    return [value for point in points for value in point]


# 只看定位结果里的 (taskNo, taskIndex)。
def _next_point(route, x, y, **kwargs):
    location = locate_vessel(route, x, y, RADIUS, **kwargs)
    return location.task_no, location.task_index


def test_parse_full_route_restores_metres_and_orders_segments_by_task_no():
    content = _content(SEGMENT_2, SEGMENT_1, task_numbers=(2, 1))

    route = parse_full_route(json.dumps({"content": content, "head": HEAD}), ORIGIN)

    assert route.travel_id == 3
    assert [segment.task_no for segment in route.segments] == [1, 2]
    assert _flat(route.segments[0].points) == pytest.approx(_flat(SEGMENT_1), abs=1e-6)
    assert _flat(route.segments[1].points) == pytest.approx(_flat(SEGMENT_2), abs=1e-6)


@pytest.mark.parametrize("wrapped", [True, False])
def test_parse_full_route_accepts_the_joint_sample_with_or_without_head(wrapped):
    points = [
        {"latitude": 39.9434065063, "longitude": 116.3480272898},
        {"latitude": 39.948219713744297, "longitude": 116.36997486539812},
    ]
    content = {"taskPoints": [{"taskNo": 1, "taskPoints": points}], "travelId": 3}

    route = parse_full_route(json.dumps({"content": content, "head": HEAD} if wrapped
                                        else content), ORIGIN)

    assert route.travel_id == 3
    assert [segment.task_no for segment in route.segments] == [1]
    assert _flat(route.segments[0].points) == pytest.approx(
        _flat(ORIGIN.to_local(p["latitude"], p["longitude"])[:2] for p in points), abs=1e-9)


@pytest.mark.parametrize(
    "mutate, message",
    [
        (lambda c: c.pop("travelId"), "travelId"),
        (lambda c: c.update(travelId="3"), "travelId"),
        (lambda c: c.update(taskPoints=[]), "taskPoints"),
        (lambda c: c["taskPoints"][1].pop("taskNo"), r"taskPoints\[1\]\.taskNo"),
        (lambda c: c["taskPoints"][1].update(taskNo=1), "unique"),
        (lambda c: c["taskPoints"][1].update(taskPoints=[]), r"taskPoints\[1\]\.taskPoints"),
        (lambda c: c["taskPoints"][1]["taskPoints"][0].update(latitude=91),
         r"taskPoints\[1\]\.taskPoints\[0\]\.latitude"),
        (lambda c: c["taskPoints"][1]["taskPoints"][2].update(longitude=True),
         r"taskPoints\[1\]\.taskPoints\[2\]\.longitude"),
        (lambda c: c["taskPoints"][1]["taskPoints"][1].pop("longitude"),
         r"taskPoints\[1\]\.taskPoints\[1\]\.longitude"),
    ],
)
def test_parse_full_route_rejects_the_whole_packet_for_one_bad_field(mutate, message):
    content = _content(SEGMENT_1, SEGMENT_2)
    mutate(content)

    with pytest.raises(ValueError, match=message):
        parse_full_route(json.dumps({"content": content, "head": HEAD}), ORIGIN)


def test_next_point_is_the_end_of_the_edge_not_the_nearest_point():
    location = locate_vessel(_route(SEGMENT_1, SEGMENT_2), 10.0, 3.0, RADIUS)

    # A is nearest, but the vessel is already on A-B, so B comes next.
    assert (location.task_no, location.task_index) == (1, 1)
    assert location.distance == pytest.approx(3.0, abs=1e-6)


def test_point_inside_the_radius_counts_as_passed():
    assert _next_point(_route(SEGMENT_1, SEGMENT_2), 98.5, 1.0) == (1, 2)


def test_connecting_edge_and_passed_segment_end_lead_to_the_next_segment_start():
    route = _route(SEGMENT_1, SEGMENT_2)

    assert _next_point(route, 50.0, 102.0) == (2, 0)
    assert _next_point(route, 101.0, 101.0) == (2, 0)


def test_corner_overshoot_heads_for_the_following_point():
    # Both B-C and C-D are nearest at C itself; the later edge wins the tie.
    assert _next_point(_route(SEGMENT_1, SEGMENT_2), 210.0, -10.0) == (1, 3)


def test_segment_repeating_the_previous_end_point_is_skipped():
    route = _route([(0.0, 0.0), (100.0, 0.0)], [(100.0, 0.0), (100.0, 100.0)])

    assert _next_point(route, 101.0, 30.0) == (2, 1)
    assert _next_point(route, 99.0, 1.0) == (2, 1)


def test_vessel_before_the_route_heads_for_the_first_point():
    assert _next_point(_route(SEGMENT_1, SEGMENT_2), -30.0, 0.0) == (1, 0)
    assert _next_point(_route([(0.0, 0.0), (0.0, 0.0), (100.0, 0.0)]), -30.0, 0.0) == (1, 0)


def test_final_point_is_never_counted_as_passed():
    route = _route(SEGMENT_1, SEGMENT_2)

    assert _next_point(route, 99.0, 199.0) == (2, 2)
    assert _next_point(route, 130.0, 200.0) == (2, 2)


def test_heading_separates_the_lanes_of_an_out_and_back_route():
    route = _route([(0.0, 0.0), (200.0, 0.0)], [(200.0, 6.0), (0.0, 6.0)])

    # The return lane is 1 m nearer; only the heading tells which lane the vessel is on.
    assert _next_point(route, 100.0, 3.5) == (2, 1)
    assert _next_point(route, 100.0, 3.5, yaw=0.0) == (1, 1)
    assert _next_point(route, 100.0, 3.5, yaw=math.pi) == (2, 1)


def test_distance_reports_how_far_the_vessel_is_off_the_route():
    location = locate_vessel(_route(SEGMENT_1, SEGMENT_2), 50.0, -80.0, RADIUS)

    assert (location.task_no, location.task_index) == (1, 1)
    assert location.distance == pytest.approx(80.0, abs=1e-6)


def test_single_point_route_always_reports_that_point():
    route = _route([(50.0, 50.0)])

    location = locate_vessel(route, 0.0, 0.0, RADIUS)
    assert (location.task_no, location.task_index) == (1, 0)
    assert location.distance == pytest.approx(math.hypot(50.0, 50.0), abs=1e-6)
    assert _next_point(route, 50.0, 51.0) == (1, 0)


def test_segment_report_is_the_bare_0255_content():
    route = _route(SEGMENT_1, SEGMENT_2)

    report = make_segment_report(route, locate_vessel(route, 2.0, 150.0, RADIUS))

    assert report == {"taskIndex": 1, "taskNo": 2, "travelId": 3}


@pytest.mark.parametrize(
    "overrides",
    [
        {"x": math.nan},
        {"y": math.inf},
        {"x": True},
        {"radius": 0.0},
        {"radius": -1.0},
        {"yaw": math.nan},
        {"heading_weight": -1.0},
    ],
)
def test_locate_rejects_invalid_numbers(overrides):
    arguments = dict(x=10.0, y=3.0, radius=RADIUS)
    arguments.update(overrides)

    with pytest.raises(ValueError):
        locate_vessel(_route(SEGMENT_1), **arguments)
