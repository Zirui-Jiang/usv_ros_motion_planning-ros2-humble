"""CCS 四条报文：编码、桨角转速换算 OSJET、会遇记录换 COLTYP、避让机动换 OSBHV/OSCA。"""
import math

import pytest

from usv_ladds_bridge import ccs_messages as m


def test_document_examples():
    assert m.encode_collision_types([(1, "cross"), (2, "headon"), (3, "overtaken")]) == \
        m.Message("COLTYP", "3,1,cross,2,headon,3,overtaken")
    assert m.encode_behavior("CA") == m.Message("OSBHV", "CA")
    assert m.encode_avoidance(12, 25.54, 359.6) == m.Message("OSCA", "12,25.5,360")
    assert m.encode_jet(80, 0.0, -80, 0.0) == m.Message("OSJET", "80,100,0.0,0,80,-100,0.0,0")
    assert m.encode_avoidance(0, -30.0, 100).text == "$OSCA,0,-30.0,100"


# 桨角左正（推力转向左舷）同 OSJET 方位角左正右负；油门按转速上限换算，倒车发翻斗 -100；方位角限到 ±45°。
@pytest.mark.parametrize("angle, rpm, expected", [
    (0.0, 894.5, (50, 0.0)),
    (math.radians(20.0), 1789.0, (100, 20.0)),
    (math.radians(-30.0), -536.7, (-30, -30.0)),
    (math.radians(60.0), 100.0, (6, 45.0)),
    (math.pi, 894.5, (-50, 0.0)),
    (math.radians(170.0), -894.5, (50, -10.0)),
    (0.0, 5000.0, (100, 0.0)),
    (0.0, 0.0, (0, 0.0)),
])
def test_jet_order(angle, rpm, expected):
    assert m.jet_order(angle, rpm, 1789.0) == expected


def test_jet_message_and_limits():
    message = m.jet_message(math.radians(10.0), 1789.0, math.radians(-10.0), -894.5, 1789.0, 1789.0)
    assert message == m.Message("OSJET", "100,100,10.0,0,50,-100,-10.0,0")
    with pytest.raises(ValueError):
        m.jet_order(0.0, 100.0, 0.0)
    with pytest.raises(ValueError):
        m.jet_order(float("nan"), 100.0, 1789.0)


def test_coltyp_items():
    records = [dict(id="b2", situation="HEAD_ON"), dict(id="b1", situation="CROSSING_STAND_ON"),
               dict(id="b3", situation="STATIC"), dict(id="radar", situation="HEAD_ON")]
    assert m.coltyp_items(records) == ((1, "cross"), (2, "headon"))
    assert m.coltyp_items(None) == ()


def _summary(started=10.0, mode="offset"):
    return dict(active=True, maneuver_detail=dict(offset_deg=40.0, speed_factor=1.0, started=started, mode=mode,
                                                 waypoint=[2000.0, -900.0], rejoin=[4000.0, 0.0]))


def test_avoidance_reporter():
    reporter = m.AvoidanceReporter()
    messages = reporter.update(_summary(), (0.0, 0.0), 8.0)
    assert messages[0].topic == "OSCA" and messages[0].key.startswith("0,40.0,") and messages[1] == m.encode_behavior("CA")
    assert reporter.update(_summary(), (500.0, -400.0), 8.0) == []
    assert reporter.update(_summary(), (1990.0, -900.0), 8.0) == [m.encode_behavior("RV")]
    assert reporter.update(None, (4000.0, 0.0), 8.0) == [] and reporter.phase == "NN"
