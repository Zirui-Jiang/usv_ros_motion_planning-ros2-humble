"""0141 targets -> collision-avoidance targets: position, velocity, id and radius."""
import math

import pytest

from common.geodesy import GeoReference
from usv_ladds_bridge.target_tracks import KNOT, TrackConverter

ORIGIN = GeoReference(39.9450901, 116.3342309, 0.0)


def packet(*targets):
    return dict(count=len(targets), targets=list(targets))


def target(east=0.0, north=0.0, **fields):
    latitude, longitude, _ = ORIGIN.to_geographic(east, north)
    return dict(latitude=latitude, longitude=longitude, **fields)


# 报文给了航速航向：正北起顺时针 90 度、10 节即向东 5.14 米/秒；位置换成地图东北坐标；批号作编号。
def test_reported_velocity_and_position():
    converter = TrackConverter(ORIGIN)
    (track,), skipped = converter.convert(packet(target(100.0, 50.0, batch=7, absSpeed=10.0, absCourse=90.0,
                                                        shipLength=8.0, shipWidth=3.0, threatingRadius=2.0)), 1.0)
    assert skipped == 0 and track["id"] == "b7"
    assert (track["x"], track["y"]) == pytest.approx((100.0, 50.0), abs=1e-3)
    assert (track["vx"], track["vy"]) == pytest.approx((10 * KNOT, 0.0), abs=1e-9)
    assert track["radius"] == pytest.approx(0.5 * math.hypot(8.0, 3.0))


# 航速为 0（例如激光转 0141 的目标）时按同一批号前后两帧的位置差估计速度；第一帧速度还不知道，先不发
# （hold_unknown=False 时按速度 0 发出）。
def test_velocity_is_estimated_when_not_reported():
    converter = TrackConverter(ORIGIN)
    first, skipped = converter.convert(packet(target(0.0, 0.0, batch=3, absSpeed=0.0, absCourse=0.0)), 10.0)
    assert first == [] and skipped == 0
    second, _ = converter.convert(packet(target(4.0, -2.0, batch=3, absSpeed=0.0, absCourse=0.0)), 12.0)
    assert (second[0]["vx"], second[0]["vy"]) == pytest.approx((2.0, -1.0), abs=1e-3)
    # 报文给了非零航速的第一帧照发；只用位置差估计时第一帧同样先不发。
    (moving,), _ = TrackConverter(ORIGIN).convert(packet(target(0.0, 0.0, batch=4, absSpeed=10.0, absCourse=90.0)), 1.0)
    assert moving["vx"] == pytest.approx(10 * KNOT)
    assert TrackConverter(ORIGIN, velocity_source="estimate").convert(
        packet(target(0.0, 0.0, batch=4, absSpeed=10.0, absCourse=90.0)), 1.0)[0] == []
    legacy = TrackConverter(ORIGIN, hold_unknown=False)
    (track,), _ = legacy.convert(packet(target(0.0, 0.0, batch=3, absSpeed=0.0, absCourse=0.0)), 10.0)
    assert (track["vx"], track["vy"]) == (0.0, 0.0)
    # 只用报文时不估计。
    report = TrackConverter(ORIGIN, velocity_source="report")
    report.convert(packet(target(0.0, 0.0, batch=3, absSpeed=0.0, absCourse=0.0)), 10.0)
    (track,), _ = report.convert(packet(target(4.0, -2.0, batch=3, absSpeed=0.0, absCourse=0.0)), 12.0)
    assert (track["vx"], track["vy"]) == (0.0, 0.0)


# 没有批号用 MMSI，都没有按序号；威胁半径大于船体半对角线时取威胁半径；尺寸都不知道时用默认半径；无效经纬度跳过。
def test_identifiers_radius_and_invalid_positions():
    converter = TrackConverter(ORIGIN, default_radius=6.0, hold_unknown=False)
    tracks, skipped = converter.convert(packet(
        target(10.0, 0.0, MMSI=412000001, threatingRadius=15.0),
        target(20.0, 0.0),
        dict(latitude=None, longitude=116.0),
        target(30.0, 0.0, batch=-1, MMSI=0)), 1.0)
    assert skipped == 1
    assert [t["id"] for t in tracks] == ["m412000001", "i1", "i3"]
    assert tracks[0]["radius"] == 15.0 and tracks[1]["radius"] == 6.0


def test_invalid_parameters():
    with pytest.raises(ValueError):
        TrackConverter(ORIGIN, velocity_source="guess")
    with pytest.raises(ValueError):
        TrackConverter(ORIGIN, speed_scale=0.0)


# 算法协议 1103：飞机和已消失的目标不进避碰列表，跳过数不算它们。
def test_aircraft_and_gone_targets_are_left_out():
    converter = TrackConverter(ORIGIN, hold_unknown=False)
    base = dict(absSpeed=10.0, absCourse=90.0)
    targets = [target(batch=1, type=566, state=0, **base), target(batch=2, type=2, **base),
               target(batch=3, state=5, **base), target(batch=4, state=8, **base), target(batch=5, type=310, **base)]
    result, skipped = converter.convert(packet(*targets), 0.0)
    assert [item["id"] for item in result] == ["b1", "b5"] and skipped == 0
