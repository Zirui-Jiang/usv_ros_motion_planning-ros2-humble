# 绕圆值守的几何：一圈的航点数、绕圆方向、切线艏向和切入方位。
"""Orbit waypoint geometry for orbit guarding."""
import math

import pytest

from usv_decision.guard import (GUARD_DRIFT, GUARD_ORBIT, ORBIT_MAX_POINTS, ORBIT_MIN_POINTS, GuardTask,
                                entry_angle, orbit_point_count, orbit_points)


# 一圈按弧长间距取点，限在上下限之间；半径、间距不合法时报错。
@pytest.mark.parametrize('radius, spacing, count', [
    (20., 10., 13), (1., 10., ORBIT_MIN_POINTS), (1000., 10., ORBIT_MAX_POINTS), (50., 5., 63)])
def test_orbit_point_count_follows_the_arc_spacing(radius, spacing, count):
    assert orbit_point_count(radius, spacing) == count


@pytest.mark.parametrize('radius, spacing', [(0., 10.), (-5., 10.), (20., 0.), (math.nan, 10.), (20., math.inf)])
def test_orbit_point_count_rejects_invalid_geometry(radius, spacing):
    with pytest.raises(ValueError):
        orbit_point_count(radius, spacing)


# 顺时针（俯视，x 东 y 北）：从正东起，下一个点在正南，再到正西、正北；切线艏向是方位角减 90 度。
def test_clockwise_orbit_steps_down_the_angle_with_tangent_heading():
    points = orbit_points((0., 0.), 10., 0., True, 4, 1, 1.5)
    expected = [(0., -10., math.pi), (-10., 0., math.pi / 2.), (0., 10., 0.), (10., 0., -math.pi / 2.)]
    for (x, y, yaw, speed), (ex, ey, eyaw) in zip(points, expected):
        assert (x, y) == pytest.approx((ex, ey), abs=1e-9)
        assert math.cos(yaw - eyaw) == pytest.approx(1.)
        assert speed == 1.5


def test_counter_clockwise_orbit_and_several_laps():
    points = orbit_points((5., -5.), 10., 0., False, 4, 2, 2.)
    assert len(points) == 8
    assert points[0][:2] == pytest.approx((5., 5.))
    assert math.cos(points[0][2] - math.pi) == pytest.approx(1.)
    assert points[3][:2] == pytest.approx(points[7][:2])


# 船在圆心上时以船头方向切入，否则取船相对圆心的方位。
def test_entry_angle_uses_heading_only_at_the_centre():
    assert entry_angle((0., 0.), 0., 0., 1.2) == pytest.approx(1.2)
    assert entry_angle((0., 0.), 0., 10., 1.2) == pytest.approx(math.pi / 2.)


def test_guard_task_summary_and_distance():
    task = GuardTask(GUARD_DRIFT, (3., 4.), 15., 2., clockwise=False)
    assert task.distance(0., 0.) == pytest.approx(5.)
    assert task.summary() == dict(mode='DRIFT', phase='ROUTE', center=[3., 4.], radius=15., speed=2.,
                                  clockwise=False)
    task.phase = 'RETURNING'
    assert 'returning' in task.reason
    assert GuardTask(GUARD_ORBIT, (0., 0.), 1., 1.).name == 'ORBIT'
