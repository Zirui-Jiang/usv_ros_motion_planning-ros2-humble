"""0052 completion and 0053 progress are bare business JSON built from a received 0211 route."""
import json

import pytest

from common.geodesy import GeoReference
from usv_ladds_bridge.route_task import parse_route
from usv_ladds_bridge.single_leg import make_completion, make_progress


ORIGIN = GeoReference(30.5453, 114.392931)
CONTENT = {
    "count": 1,
    "points": [{"latitude": 30.546127, "longitude": 114.3938, "speed": 4, "type": 1}],
    "taskType": 16,
    "travelId": 53,
}


def test_completion_is_bare_business_json():
    route = parse_route(json.dumps(CONTENT), ORIGIN)
    assert json.dumps(make_completion(route), separators=(",", ":")) == '{"travelId":53,"taskFinish":1}'


def test_progress_is_bare_0053_business_json():
    route = parse_route(json.dumps(CONTENT), ORIGIN)
    assert json.dumps(make_progress(route, 0), separators=(",", ":")) == '{"travelId":53,"taskIndex":0}'
    for index in (-1, 1.0, True):
        with pytest.raises(ValueError):
            make_progress(route, index)
