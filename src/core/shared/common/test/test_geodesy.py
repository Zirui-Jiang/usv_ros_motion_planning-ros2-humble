# 验证 WGS84/ENU 解析基准、跨半球极区往返以及海事艏向约定。
import math

import pytest

from common.geodesy import GeoReference, WGS84_A, WGS84_F, heading_to_yaw


# 赤道格林尼治原点与已知 ECEF 轴关系一致。
def test_wgs84_equatorial_axis_has_known_absolute_ecef():
    reference = GeoReference(0.0, 0.0)
    # At equator/Greenwich ENU is exactly (ECEF Y, ECEF Z, ECEF X - a).
    assert reference.to_local(0.0, 90.0) == pytest.approx((WGS84_A, 0.0, -WGS84_A), abs=1e-8)
    assert reference.to_local(90.0, 0.0) == pytest.approx((0.0, WGS84_A * (1.0 - WGS84_F), -WGS84_A), abs=1e-8)


# 不同半球和极区局部坐标往返误差满足容限。
@pytest.mark.parametrize("origin", [(-33.7242, 150.68, 0.0), (51.5, -0.12, 14.0),
                                   (89.99, 179.99, -10.0), (-90.0, -180.0, 20.0)])
@pytest.mark.parametrize("point", [(0.0, 0.0, 0.0), (23.0, -10.0, 0.0), (-400.0, 300.0, 5.0)])
def test_enu_roundtrip_at_different_hemispheres_and_poles(origin, point):
    reference = GeoReference(*origin)
    latitude, longitude, altitude = reference.to_geographic(*point)
    assert reference.to_local(latitude, longitude, altitude) == pytest.approx(point, abs=2e-7)


# 真北顺时针度正确转换为 ROS 东向逆时针弧度。
@pytest.mark.parametrize("degrees,yaw", [(0, math.pi / 2), (90, 0), (180, -math.pi / 2),
                                       (270, -math.pi), (360, math.pi / 2), (-90, -math.pi)])
def test_heading_convention(degrees, yaw):
    assert heading_to_yaw(degrees) == pytest.approx(yaw)


# 越界、非有限或布尔经纬高必须拒绝。
@pytest.mark.parametrize("coordinates", [(91, 0, 0), (0, -181, 0), (float("nan"), 0, 0),
                                       (0, 0, float("inf")), (True, 0, 0)])
def test_invalid_reference_rejected(coordinates):
    with pytest.raises(ValueError):
        GeoReference(*coordinates)
