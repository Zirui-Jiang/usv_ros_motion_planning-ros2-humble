"""探测到的目标编成 0141：批号取法、单位和方位约定，并能被 0141 接收侧原样解回。"""
import math
from types import SimpleNamespace

import pytest

from common.geodesy import GeoReference
from usv_ladds_bridge.config import validate_obstacle_object
from usv_ladds_bridge.target_report import BatchBook, encode_targets
from usv_ladds_bridge.target_tracks import TrackConverter

ORIGIN = GeoReference(30.5, 114.4)


def _target(ident="b7", x=100.0, y=50.0, vx=1.5, vy=0.0, heading=0.0, known=True, length=2.0, width=1.08):
    return SimpleNamespace(id=ident, x=x, y=y, vx=vx, vy=vy, radius=1.14, length=length, width=width,
                           heading=heading, heading_known=known)


# 批号取编号里的数字；没有数字或数字被占用时从 1 起取空号；同一编号跨帧不变。
def test_batch_numbers():
    book = BatchBook()
    assert [book.batch(name) for name in ("b7", "slow", "7", "t12", "b7", "slow")] == [7, 1, 2, 12, 7, 1]


def test_encoding_conventions():
    content = encode_targets([_target()], ORIGIN, BatchBook(), own=(100.0, 0.0, math.pi / 2))
    assert validate_obstacle_object(content)["count"] == 1
    target = content["targets"][0]
    # 向东 1.5 米/秒：航向 90 度；地图 yaw 0 是艏向 90 度；目标在本船正北 50 米，本船船头朝北。
    assert target["batch"] == 7 and target["absCourse"] == 90.0 and target["heading"] == 90.0
    assert target["absSpeed"] == pytest.approx(1.5 * 3600 / 1852, abs=1e-3)
    assert (target["distance"], target["absAzimuth"], target["relAzimuth"]) == (50.0, 0.0, 0.0)
    assert (target["shipLength"], target["shipWidth"], target["name"]) == (2.0, 1.08, "b7")
    assert target["location"] == 3 and "Location" not in target
    unknown = encode_targets([_target(vx=0.0, known=False, length=0.0)], ORIGIN, BatchBook())["targets"][0]
    assert (unknown["heading"], unknown["absSpeed"], unknown["shipLength"], unknown["distance"]) == (-1.0, 0.0, -1.0, 0.0)


# 发出去的 0141 被接收侧解回后，编号、位置、速度、艏向与原目标一致（0221 按批号找得到它）。
def test_round_trip_through_the_0141_decoder():
    content = encode_targets([_target(x=123.0, y=-10.0, vx=1.0, vy=1.0, heading=math.pi / 4)], ORIGIN, BatchBook())
    tracks, skipped = TrackConverter(ORIGIN).convert(content, 10.0)
    assert skipped == 0 and tracks[0]["id"] == "b7"
    assert (tracks[0]["x"], tracks[0]["y"]) == (pytest.approx(123.0, abs=0.01), pytest.approx(-10.0, abs=0.01))
    assert (tracks[0]["vx"], tracks[0]["vy"]) == (pytest.approx(1.0, abs=0.01), pytest.approx(1.0, abs=0.01))
    assert tracks[0]["heading_known"] and tracks[0]["heading"] == pytest.approx(math.pi / 4, abs=1e-3)
