"""时间航渡的时刻表：按剩余航程和剩余时间给各航段算航速。"""
import pytest

from usv_decision.schedule import MIN_SPEED, RouteSchedule


POINTS = ((100., 0., 0., 1.), (100., 100., 0., 1.), (200., 100., 0., 1.))


def schedule(deadlines, max_speed=5., brake=.3, fallback=2.):
    return RouteSchedule(deadlines, max_speed, brake, fallback)


# 各段航速 = 这段航程 ÷ 相邻限时点的时间差；按时走时滞后为 0。
def test_each_timed_leg_gets_distance_over_time():
    speeds, lag = schedule([50., 100., None]).speeds(0., (0., 0.), POINTS, 0)
    assert speeds == pytest.approx([2., 2., 2.])
    assert lag == pytest.approx(0., abs=1e-6)


# 船走慢了（时间过半、航程只走了四分之一）：这一段提速，后面的段仍按原时刻。
def test_lagging_vessel_speeds_up_on_the_current_leg():
    speeds, lag = schedule([50., 100., None]).speeds(25., (25., 0.), POINTS, 0)
    assert speeds[0] == pytest.approx(3.) and speeds[1] == pytest.approx(2.)
    assert lag == pytest.approx(0., abs=1e-6)


# 赶不上：顶着最大航速走，报出晚到的秒数；下一个限时点从预计到达时刻起算，接着追。
def test_unreachable_deadline_saturates_and_reports_lag():
    speeds, lag = schedule([10., 40., None]).speeds(0., (0., 0.), POINTS, 0)
    assert speeds[0] == 5. and lag == pytest.approx(10.)
    assert speeds[1] == pytest.approx(5.)
    # 已经过了应到时刻也一样。
    speeds, lag = schedule([10., None, None]).speeds(30., (0., 0.), POINTS, 0)
    assert speeds[0] == 5. and lag == pytest.approx(40.)


# 提前了：减到最低航速为止，滞后为负。
def test_early_vessel_slows_to_the_minimum_speed():
    speeds, lag = schedule([1000., None, None]).speeds(0., (0., 0.), POINTS, 0)
    assert speeds[0] == MIN_SPEED and lag == pytest.approx(100. / MIN_SPEED - 1000.)


# 不限时的点和它后面最近的限时点同速（合在一起算航程）；最后几个都不限时的点沿用前面算出的航速。
def test_untimed_points_share_the_speed_of_the_next_timed_point():
    speeds, _ = schedule([None, 100., None]).speeds(0., (0., 0.), POINTS, 0)
    assert speeds == pytest.approx([2., 2., 2.])
    # 第一个限时点已过、后面没有限时点：用备用航速。
    speeds, lag = schedule([50., None, None]).speeds(60., (100., 50.), POINTS, 1)
    assert speeds == [2., 2.] and lag is None


# 最后一个点要停船：把恒减速停船多花的时间算进去，航速比“航程 ÷ 时间”高，且代回去正好按时。
def test_final_stop_accounts_for_the_deceleration_time():
    plan = schedule([None, None, 200.])
    speeds, lag = plan.speeds(0., (0., 0.), POINTS, 0)
    speed = speeds[0]
    assert speed > 300. / 200.
    assert 300. / speed + speed / (2. * .3) == pytest.approx(200.)
    assert speeds == pytest.approx([speed] * 3) and lag == pytest.approx(0., abs=1e-6)


# 拐角要减到过点限速：减速、预瞄提前减速、过点后再加速多花的时间都算进去，航速比“航程 ÷ 时间”高；
# 直着过的点（转角小）不加。
def test_corner_slowdown_raises_the_cruise_speed():
    corner = lambda angle: .5 if angle > .1 else float('inf')
    plan = RouteSchedule([50., 100., None], 5., .3, 2., acceleration=1., preview=2., corner=corner)
    speeds, lag = plan.speeds(0., (0., 0.), POINTS, 0, speed=0.)
    first, second = speeds[0], speeds[1]
    # 第一段：从静止加速，段末减到 0.5。
    spent = 100. / first + first / 2. + (first - .5) ** 2 / (2. * .3 * first) + 2. * (first - .5) / first
    assert first > 2. and spent == pytest.approx(50.) and lag == pytest.approx(0., abs=1e-6)
    # 第二段：从 0.5 加速，段末（第二个点也是直角拐弯）再减到 0.5。
    spent = (100. / second + (second - .5) ** 2 / (2. * second)
             + (second - .5) ** 2 / (2. * .3 * second) + 2. * (second - .5) / second)
    assert spent == pytest.approx(50.)
    straight = ((100., 0., 0., 1.), (200., 0., 0., 1.), (300., 0., 0., 1.))
    speeds, _ = plan.speeds(0., (0., 0.), straight, 0, speed=2.)
    assert speeds[0] == pytest.approx(2.)


# 已经在减速进拐角时（剩的路很短、时间不够）：模型里怎么都赶不上，给最大航速，由轨迹的减速包络去限。
def test_inside_the_corner_slowdown_the_command_saturates():
    corner = lambda angle: .5 if angle > .1 else float('inf')
    plan = RouteSchedule([50., 100., None], 5., .3, 2., acceleration=1., preview=2., corner=corner)
    speeds, lag = plan.speeds(49., (95., 0.), POINTS, 0, speed=1.)
    assert speeds[0] == 5. and lag > 0.


def test_invalid_timetables_are_rejected():
    with pytest.raises(ValueError):
        schedule([None, None, None])
    with pytest.raises(ValueError):
        schedule([50., 50., None])
    with pytest.raises(ValueError):
        schedule([50., float('inf'), None])
