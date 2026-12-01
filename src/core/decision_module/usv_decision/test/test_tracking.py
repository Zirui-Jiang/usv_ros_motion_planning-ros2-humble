# 目标跟踪的几何：阵位、船头方向的取法、航点和航速调节。
"""Station geometry and speed regulation for target tracking."""
import math

import pytest

from usv_decision.tracking import TrackSettings, TrackTask, _intercept, station_offset

SETTINGS = TrackSettings()


def task(forward=-50., left=0., limit=8., **kwargs):
    return TrackTask('b7', forward, left, 0., limit, 0., **kwargs)


# 目标向东 3 米/秒：阵位在它正后方 50 米；外推到现在的时刻。
def moving_east(track, stamp=0., speed=3.):
    assert track.observe(100., 20., speed, 0., stamp, None, SETTINGS)
    return track


# 0221 的相对方位：目标正前方为 0 度、顺时针；换成目标船体系里的前、左偏移。
@pytest.mark.parametrize('bearing, expected', [
    (0., (50., 0.)), (90., (0., -50.)), (180., (-50., 0.)), (270., (0., 50.)), (360., (50., 0.))])
def test_station_offset_is_clockwise_from_the_bow(bearing, expected):
    assert station_offset(50., bearing) == pytest.approx(expected, abs=1e-9)


def test_station_follows_the_course_and_extrapolates():
    track = moving_east(task())
    assert track.moving and track.direction == pytest.approx(0.)
    assert track.station_at(0.) == pytest.approx((50., 20.))
    # 两秒后目标走了 6 米，阵位跟着走。
    assert track.station_at(2.) == pytest.approx((56., 20.))


# 目标向北走时“正前方”是北：右舷 90 度的阵位在目标东边。
def test_station_rotates_with_the_course():
    track = task(*station_offset(40., 90.))
    track.observe(0., 0., 0., 2., 0., None, SETTINGS)
    assert track.station_at(0.) == pytest.approx((40., 0.), abs=1e-9)


# 静止目标：报了艏向用艏向；没报沿用最后一次在走时的航向；一直不知道按正北。静止时不外推位置。
def test_stationary_target_direction_sources():
    track = task(forward=30.)
    track.observe(0., 0., 0., 0., 0., None, SETTINGS)
    assert not track.moving and track.direction is None
    assert track.station_at(5.) == pytest.approx((0., 30.))
    track.observe(0., 0., 0., 0., 1., math.pi, SETTINGS)
    assert track.station_at(5.) == pytest.approx((-30., 0.), abs=1e-9)

    kept = moving_east(task(forward=30.))
    kept.observe(110., 20., 0., 0., 5., None, SETTINGS)
    assert not kept.moving and kept.direction == pytest.approx(0.)
    assert kept.station_at(60.) == pytest.approx((140., 20.))


# 走/停带回差：到门限算在走，降到门限的 0.7 倍以下才算停。
def test_moving_flag_has_hysteresis():
    track = task()
    track.observe(0., 0., .29, 0., 0., None, SETTINGS)
    assert not track.moving
    track.observe(0., 0., .3, 0., 1., None, SETTINGS)
    assert track.moving
    track.observe(0., 0., .25, 0., 2., None, SETTINGS)
    assert track.moving
    track.observe(0., 0., .2, 0., 3., None, SETTINGS)
    assert not track.moving


# 旧的或时刻相同的快照、非有限值都不吸收。
def test_stale_or_invalid_snapshots_are_ignored():
    track = moving_east(task(), stamp=5.)
    assert not track.observe(0., 0., 1., 0., 5., None, SETTINGS)
    assert not track.observe(0., 0., 1., 0., 4., None, SETTINGS)
    assert not track.observe(math.nan, 0., 1., 0., 6., None, SETTINGS)
    assert (track.x, track.y) == (100., 20.)


# 航向突变时船头方向按时间常数平滑过去，不一步跳到位。
def test_direction_is_smoothed():
    track = moving_east(task())
    track.observe(103., 20., 0., 3., 1., None, SETTINGS)
    assert 0. < track.direction < math.pi / 2.
    for step in range(2, 40):
        track.observe(103., 20. + 3. * step, 0., 3., float(step), None, SETTINGS)
    assert track.direction == pytest.approx(math.pi / 2., abs=.01)


# 船正在阵位上：航速等于目标航速，引导点在阵位航线前方，远端点更远，两点都沿目标航向。
def test_on_station_matches_the_target_speed():
    track = moving_east(task())
    plan = track.plan((50., 20.), 0., SETTINGS)
    assert plan.moving and plan.speed == pytest.approx(3.)
    assert plan.error == pytest.approx(0.) and plan.cross == pytest.approx(0.)
    assert plan.distance == pytest.approx(0.) and plan.separation == pytest.approx(50.)
    carrot, far = plan.points
    lead = max(SETTINGS.lead_min, SETTINGS.lead_time * 3.)
    assert carrot[:2] == pytest.approx((50. + lead, 20.))
    assert far[1] == pytest.approx(20.) and far[0] > carrot[0] + lead + 3. * 3. / (2. * SETTINGS.brake)
    assert carrot[2] == far[2] == pytest.approx(0.) and carrot[3] == far[3] == plan.speed


# 阵位在前方 16 米：航速比目标多 16 / 时间常数；阵位在后方：减速，最低到 min_speed；都不超过上限。
def test_speed_follows_the_along_track_error():
    track = moving_east(task())
    assert track.plan((34., 20.), 0., SETTINGS).speed == pytest.approx(3. + 16. / SETTINGS.time_constant)
    assert track.plan((58., 20.), 0., SETTINGS).speed == pytest.approx(3. - 8. / SETTINGS.time_constant)
    assert track.plan((200., 20.), 0., SETTINGS).speed == pytest.approx(SETTINGS.min_speed)
    assert track.plan((-500., 20.), 0., SETTINGS).speed == pytest.approx(8.)


# 船在阵位前面时不掉头：引导点仍在船前方，等阵位追上来。
def test_ahead_of_station_keeps_the_carrot_in_front():
    track = moving_east(task())
    plan = track.plan((150., 20.), 0., SETTINGS)
    assert plan.error == pytest.approx(-100.)
    assert plan.points[0][0] > 150. and plan.points[0][1] == pytest.approx(20.)


# 船远在后方：引导点取拦截点（按航速上限追到阵位处），不是船前方一小段。
def test_far_behind_aims_at_the_intercept_point():
    track = moving_east(task())
    plan = track.plan((-450., 20.), 0., SETTINGS)
    # 阵位在 x=50、以 3 米/秒向东，本船 8 米/秒：500 / 5 = 100 秒后在 x=350 处追上。
    assert plan.points[0][:2] == pytest.approx((350., 20.))


# 船在航线旁边：横向距离也算进要追的路程，航速高于目标。
def test_abeam_of_the_line_speeds_up():
    track = moving_east(task())
    plan = track.plan((50., 60.), 0., SETTINGS)
    assert plan.cross == pytest.approx(40.) and plan.speed == pytest.approx(3. + 40. / SETTINGS.time_constant)


# 离目标比安全距离近：降到最低航速。
def test_too_close_to_the_target_slows_to_minimum():
    track = moving_east(task(forward=-20., safe_distance=15.))
    plan = track.plan((90., 20.), 0., SETTINGS)
    assert plan.separation == pytest.approx(10.) and plan.speed == pytest.approx(SETTINGS.min_speed)


# 静止目标只给阵位一个点；离得远按上限开，离得近放慢，不低于最低航速。
def test_stationary_target_gives_the_station_as_a_single_goal():
    track = task(forward=0., left=-30.)
    track.observe(0., 0., 0., 0., 0., 0., SETTINGS)
    far = track.plan((500., -30.), 10., SETTINGS)
    assert not far.moving and len(far.points) == 1
    assert far.points[0][:2] == pytest.approx((0., -30.), abs=1e-9) and far.speed == pytest.approx(8.)
    near = track.plan((4., -30.), 10., SETTINGS)
    assert near.speed == pytest.approx(SETTINGS.min_speed + 4. / SETTINGS.time_constant)
    assert near.distance == pytest.approx(4.)


def test_intercept_time():
    # 正后方 100 米、快 2 米/秒：50 秒。
    assert _intercept(-100., 0., 3., 5.) == pytest.approx(50.)
    # 正横 30 米、目标静止：6 秒。
    assert _intercept(0., 30., 0., 5.) == pytest.approx(6.)
    # 不比目标快：追不上，返回 0。
    assert _intercept(-100., 0., 5., 5.) == 0.


def test_summary_lists_the_latest_plan():
    track = moving_east(task())
    assert 'station' not in track.summary()
    track.plan((40., 25.), 0., SETTINGS)
    summary = track.summary()
    assert summary['target_id'] == 'b7' and summary['phase'] == 'FOLLOW' and summary['moving']
    assert summary['station'] == pytest.approx([50., 20.]) and summary['error'] == pytest.approx(10.)
    assert summary['cross'] == pytest.approx(5.) and summary['separation'] == pytest.approx(math.hypot(60., 5.))


# 绝对跟踪（north_up）：偏移在以正北为船头的坐标系里量（向北、向西），阵位总在目标的同一个真方位上，不随目标航向转；
# 同样的偏移按相对跟踪量会随航向转。
def test_absolute_station_keeps_its_true_bearing():
    north, west = station_offset(50., 90.)
    track = task(north, west, north_up=True)
    track.observe(0., 0., 0., 2., 0., None, SETTINGS)
    assert track.station_at(0.) == pytest.approx((50., 0.), abs=1e-9)
    track.observe(0., 2., -2., 0., 1., None, SETTINGS)
    assert track.station_at(1.) == pytest.approx((50., 2.), abs=1e-9)
    plan = track.plan((40., -30.), 1., SETTINGS)
    assert plan.moving and plan.station == pytest.approx((50., 2.), abs=1e-9)
    assert track.summary()['offset_frame'] == 'north'
    relative = task(north, west)
    relative.observe(0., 0., -2., 0., 0., None, SETTINGS)
    assert relative.station_at(0.) == pytest.approx((0., 50.), abs=1e-9)
    assert relative.summary()['offset_frame'] == 'target'


# 绝对跟踪的静止目标不需要知道艏向：阵位就是目标位置加真方位偏移。
def test_absolute_station_of_a_stationary_target_ignores_its_heading():
    track = task(*station_offset(30., 180.), north_up=True)
    track.observe(10., 10., 0., 0., 0., math.pi / 4., SETTINGS)
    assert track.station_at(5.) == pytest.approx((10., -20.), abs=1e-9)
