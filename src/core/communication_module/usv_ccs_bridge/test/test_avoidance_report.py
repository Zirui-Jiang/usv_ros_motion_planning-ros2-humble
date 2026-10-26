# 避碰上报：新机动报一次 $OSCA 和 $OSBHV,CA，转入回航线或到回归起点报一次 $OSBHV,RV，机动结束不重复上报。
"""Reporting avoidance manoeuvres to the CCS platform."""
import pytest

from usv_ccs_bridge import protocol
from usv_ccs_bridge.avoidance_report import AvoidanceReporter


def summary(started=10.0, mode="offset", offset=40.0, waypoint=(2000.0, -900.0), rejoin=(4000.0, 0.0), factor=1.0):
    return dict(active=True, maneuver="offset starboard", maneuver_detail=dict(
        offset_deg=offset, speed_factor=factor, started=started, mode=mode, waypoint=list(waypoint),
        rejoin=list(rejoin)))


def test_encoders():
    assert protocol.encode_behavior("CA") == b"$OSBHV,CA\r\n"
    assert protocol.encode_avoidance(12, 25.54, 359.6) == b"$OSCA,12,25.5,360\r\n"
    assert protocol.encode_avoidance(0, -30.0, 100) == b"$OSCA,0,-30.0,100\r\n"
    with pytest.raises(ValueError):
        protocol.encode_behavior("NN")


def test_new_manoeuvre_then_return():
    reporter = AvoidanceReporter()
    lines = reporter.update(summary(), (0.0, 0.0), 8.0)
    assert lines[0].startswith(b"$OSCA,0,40.0,") and lines[1] == b"$OSBHV,CA\r\n"
    resume = int(lines[0].decode().split(",")[3])
    assert resume == round(((2000.0 ** 2 + 900.0 ** 2) ** 0.5) / 8.0)
    # 同一机动（开始时刻不变）在途中不重复上报。
    assert reporter.update(summary(), (500.0, -400.0), 8.0) == []
    # 到回归起点报复航，之后不再报。
    assert reporter.update(summary(), (1990.0, -900.0), 8.0) == [b"$OSBHV,RV\r\n"]
    assert reporter.update(summary(mode="dwa_return"), (2500.0, -600.0), 8.0) == []
    assert reporter.update(dict(active=False), (4000.0, 0.0), 8.0) == []
    assert reporter.phase == "NN"


def test_return_mode_and_abrupt_end_report_resume():
    reporter = AvoidanceReporter()
    reporter.update(summary(), (0.0, 0.0), 8.0)
    assert reporter.update(summary(mode="dwa_return"), (1500.0, -900.0), 8.0) == [b"$OSBHV,RV\r\n"]
    reporter = AvoidanceReporter()
    reporter.update(summary(), (0.0, 0.0), 8.0)
    assert reporter.update(None, (100.0, -50.0), 8.0) == [b"$OSBHV,RV\r\n"]


def test_new_start_time_is_a_new_action():
    reporter = AvoidanceReporter()
    reporter.update(summary(), (0.0, 0.0), 8.0)
    lines = reporter.update(summary(started=60.0, offset=55.0), (300.0, -200.0), 8.0)
    assert lines[0].startswith(b"$OSCA,0,55.0,") and lines[1] == b"$OSBHV,CA\r\n"
    # 单纯偏离航线后的平滑回归（没有避让在先）不报复航。
    reporter = AvoidanceReporter()
    assert reporter.update(summary(mode="dwa_return"), (0.0, -50.0), 8.0) == []
