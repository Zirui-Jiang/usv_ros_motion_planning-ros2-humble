"""0331 定点位控的解析。"""
import json
import math

import pytest

from common.geodesy import GeoReference
from usv_ladds_bridge.route_task import parse_position_hold

ORIGIN = GeoReference(30.5, 114.4)


def _body(**changes):
    latitude, longitude, _ = ORIGIN.to_geographic(300.0, -200.0)
    body = dict(taskId=5, cmdNum=9, platform=1000, longitude=longitude, latitude=latitude, heading=45.0)
    body.update(changes)
    return {key: value for key, value in body.items() if value is not None}


def test_document_form():
    task = parse_position_hold(json.dumps({"head": {"sendPlatform": 1001, "recvPlatform": 2000}, "content": _body()}),
                               ORIGIN, 6.0)
    assert task.protocol == "0331" and task.travel_id == 5 and task.cmd_num == 9
    assert task.platform == 1000 and task.sender == 1001 and task.hold_heading == 45.0
    assert len(task.points) == 1
    point = task.points[0]
    assert (point.x, point.y) == (pytest.approx(300.0, abs=0.01), pytest.approx(-200.0, abs=0.01))
    assert point.speed_knots == 6.0 and point.speed_mps == pytest.approx(6.0 * 1852.0 / 3600.0)


# head 可有可无；报文里没有 platform 时取报文头的 recvPlatform；taskId 没带填 0。
def test_optional_fields():
    bare = parse_position_hold(json.dumps({"content": _body(taskId=None, cmdNum=None, platform=None)}), ORIGIN, 4.0)
    assert (bare.travel_id, bare.cmd_num, bare.platform, bare.sender) == (0, None, None, None)
    headed = parse_position_hold(json.dumps({"head": {"recvPlatform": 2000}, "content": _body(platform=None)}), ORIGIN, 4.0)
    assert headed.platform == 2000


@pytest.mark.parametrize("heading", [None, 361])
def test_free_heading(heading):
    assert parse_position_hold(json.dumps(_body(heading=heading)), ORIGIN, 4.0).hold_heading is None


@pytest.mark.parametrize("heading", [0, 360])
def test_heading_range_is_inclusive(heading):
    assert parse_position_hold(json.dumps(_body(heading=heading)), ORIGIN, 4.0).hold_heading == heading


@pytest.mark.parametrize("text", ["", "[]", "{}", '{"content":{}}', json.dumps(_body(latitude=91.0)),
                                  json.dumps(_body(longitude=181.0)), json.dumps(_body(heading=362)),
                                  json.dumps(_body(heading=-1)), json.dumps(_body(heading="90")),
                                  json.dumps(_body(taskId=1.5)), json.dumps({"head": 1, "content": _body()})])
def test_invalid_commands_are_refused(text):
    with pytest.raises(ValueError):
        parse_position_hold(text, ORIGIN, 4.0)


def test_nan_is_refused():
    with pytest.raises(ValueError):
        parse_position_hold(json.dumps(_body(latitude=math.nan)), ORIGIN, 4.0)
