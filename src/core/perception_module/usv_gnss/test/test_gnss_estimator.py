# 状态估计：原点、艏向换算、船体系速度、外推与超时、杆臂、解状态过滤。
"""GnssEstimator behaviour on synthetic RMC/TRA measurements."""
import math

import pytest

from common.geodesy import GeoReference
from usv_gnss.estimator import EstimatorConfig, GnssEstimator
from usv_gnss.nmea import RmcSentence, TraSentence

ORIGIN = GeoReference(30.5453, 114.392931)


def rmc(latitude=30.5453, longitude=114.392931, speed=0.0, course=None, valid=True):
    return RmcSentence(valid, latitude, longitude, speed, course, "A" if valid else "V", "A" if valid else "N", "")


def tra(heading, quality=4):
    return TraSentence(heading, 0.0, 0.0, quality, 20, "")


# 第一个有效定位作原点；艏向真北 0° 对应 ROS yaw π/2。
def test_first_fix_becomes_origin_and_north_is_ros_half_pi():
    estimator = GnssEstimator(EstimatorConfig())
    estimator.update_fix(rmc(), 0.0)
    estimator.update_heading(tra(0.0), 0.0)
    state = estimator.state(0.0)
    assert estimator.origin == ORIGIN
    assert (state.x, state.y) == pytest.approx((0.0, 0.0), abs=1e-6)
    assert state.yaw == pytest.approx(math.pi / 2)


# 朝东以 2 m/s 前进：u=2、v=0；0.5 秒后位置外推 1 米。
def test_body_velocity_and_extrapolation():
    estimator = GnssEstimator(EstimatorConfig(origin=ORIGIN))
    estimator.update_fix(rmc(speed=2.0, course=90.0), 10.0)
    estimator.update_heading(tra(90.0), 10.0)
    state = estimator.state(10.5)
    assert (state.u, state.v, state.r) == pytest.approx((2.0, 0.0, 0.0), abs=1e-9)
    assert (state.x, state.y) == pytest.approx((1.0, 0.0), abs=1e-6)


# 艏向朝北、对地速度朝东：全部是横向速度（向右为负 v）。
def test_drift_appears_as_lateral_velocity():
    estimator = GnssEstimator(EstimatorConfig(origin=ORIGIN))
    estimator.update_fix(rmc(speed=1.0, course=90.0), 0.0)
    estimator.update_heading(tra(0.0), 0.0)
    state = estimator.state(0.0)
    assert (state.u, state.v) == pytest.approx((0.0, -1.0), abs=1e-9)


# 罗经艏向 10°→20°（右转）在 ROS 中是负角速度；外推时 yaw 继续按该角速度变化。
def test_heading_rate_from_consecutive_headings():
    estimator = GnssEstimator(EstimatorConfig(origin=ORIGIN))
    estimator.update_fix(rmc(), 0.0)
    estimator.update_heading(tra(10.0), 0.0)
    estimator.update_heading(tra(20.0), 1.0)
    estimator.update_fix(rmc(), 1.0)
    state = estimator.state(1.5)
    assert state.r == pytest.approx(-math.radians(10.0))
    assert state.yaw == pytest.approx(math.radians(90.0 - 25.0))


# 跨 0° 的艏向差分取最短方向。
def test_heading_rate_wraps_through_north():
    estimator = GnssEstimator(EstimatorConfig(origin=ORIGIN))
    estimator.update_heading(tra(355.0), 0.0)
    estimator.update_heading(tra(5.0), 1.0)
    estimator.update_fix(rmc(), 1.0)
    assert estimator.state(1.0).r == pytest.approx(-math.radians(10.0))


# 主天线在船体原点前方 1 米：朝东时船体原点在天线西边 1 米。
def test_antenna_lever_arm_is_removed():
    estimator = GnssEstimator(EstimatorConfig(origin=ORIGIN, antenna_x=1.0))
    estimator.update_fix(rmc(), 0.0)
    estimator.update_heading(tra(90.0), 0.0)
    state = estimator.state(0.0)
    assert (state.x, state.y) == pytest.approx((-1.0, 0.0), abs=1e-6)


# 两天线左右安装、从天线在右舷：TRA 艏向比船艏向大 90°，offset -90 还原。
def test_heading_offset():
    estimator = GnssEstimator(EstimatorConfig(origin=ORIGIN, heading_offset_deg=-90.0))
    estimator.update_fix(rmc(), 0.0)
    estimator.update_heading(tra(90.0), 0.0)
    assert estimator.state(0.0).yaw == pytest.approx(math.pi / 2)


# 解状态不在接受集合、RMC 失效、测量超过 max_age 时都不给状态，并说明原因。
def test_state_is_withheld_with_a_reason():
    estimator = GnssEstimator(EstimatorConfig(origin=ORIGIN, max_age=1.5))
    assert estimator.state(0.0) is None and "RMC" in estimator.reason(0.0)
    estimator.update_fix(rmc(), 0.0)
    estimator.update_heading(tra(0.0, quality=5), 0.0)
    assert estimator.state(0.0) is None and "quality 5" in estimator.reason(0.0)
    estimator.update_heading(tra(0.0), 0.0)
    assert estimator.state(1.4) is not None
    assert estimator.state(1.6) is None and "old" in estimator.reason(1.6)
    estimator.update_fix(rmc(valid=False), 2.0)
    estimator.update_heading(tra(0.0), 2.0)
    assert estimator.state(2.0) is None and "RMC invalid" in estimator.reason(2.0)


def test_config_validation():
    with pytest.raises(ValueError):
        EstimatorConfig(max_age=0.0)
    with pytest.raises(ValueError):
        EstimatorConfig(heading_qualities=())
