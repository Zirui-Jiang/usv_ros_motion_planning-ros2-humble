"""Planning with a coarse guide grid: obstacles wider than the window (远距离规划第二阶段)."""
from dataclasses import replace
import math
from pathlib import Path

import numpy as np
import pytest

from common.models import AlgorithmStatus, GridSnapshot, VesselState
from perception.chart import NO_GO, load_map_yaml
import usv_decision.runtime as runtime
from usv_decision.guide import build_guide_grid
from usv_decision.runtime import PlanningRequest, plan_navigation
from usv_navigation.configuration import resolve_parameters

REPO = Path(__file__).resolve().parents[5]
THRESHOLD = 254 * 0.25
GOAL = (300.0, 0.0, 0.0)


def parameters():
    return resolve_parameters({'dynamics.velocity_max': 3., 'dynamics.cruising_speed': 2.,
                               'dynamics.acceleration_min': -.3, 'dynamics.acceleration_max': .25,
                               'navigation.planning_timeout': 20.})


# 已知地图：x -200..400、y -250..250，1 米一格；一道墙 x 60..70 从下边界一直到 y = 150，只在上端留缺口。
def wall_chart(top=150):
    data = np.zeros((500, 600), dtype=np.int8)
    data[0:top + 250, 260:270] = NO_GO
    return data


def guide(data, margin=0.0):
    return build_guide_grid(data, 1.0, -200.0, -250.0, guide_resolution=5.0, clearance=6.0,
                            threshold=THRESHOLD, margin=margin)


# 细格窗口：以船为中心 200×200 米，地图里的不可通行区画成致命格，外面两格是软代价（相当于第 2 步的 chart 层）。
def fine_window(data, origin_x, origin_y, x, y, size=200):
    grid = np.zeros((size, size), np.uint8)
    x0, y0 = int(round(x - size / 2 - origin_x)), int(round(y - size / 2 - origin_y))
    rows, cols = data.shape
    ys, xs = np.mgrid[y0:y0 + size, x0:x0 + size]
    inside = (ys >= 0) & (ys < rows) & (xs >= 0) & (xs < cols)
    lethal = np.zeros((size, size), bool)
    lethal[inside] = data[ys[inside], xs[inside]] == NO_GO
    band = np.zeros_like(lethal)
    for dy in range(-2, 3):
        for dx in range(-2, 3):
            band |= np.roll(np.roll(lethal, dy, 0), dx, 1)
    grid[band] = 120
    grid[lethal] = 254
    return GridSnapshot(grid, 1.0, origin_x + x0, origin_y + y0, stamp=1.)


def request(data, *, guide_grid=None, state=None, route=None, waypoints=(), goal=GOAL):
    state = state or VesselState(0., 0., stamp=1.)
    return PlanningRequest(version=1, goal=goal, state=state,
                           grid=fine_window(data, -200.0, -250.0, state.x, state.y),
                           route=np.empty((0, 3)) if route is None else route, parameters=parameters(),
                           waypoints=waypoints, waypoint_radius=1.5, guide_grid=guide_grid)


def crossings_at(route, x):
    ys = []
    for a, b in zip(route[:-1], route[1:]):
        if min(a[0], b[0]) <= x <= max(a[0], b[0]) and a[0] != b[0]:
            ys.append(a[1] + (x - a[0]) * (b[1] - a[1]) / (b[0] - a[0]))
    return ys


# 验证：墙比窗口还宽时第一阶段（直线引导线）走不通；有粗格图时从缺口绕过，路线终点是真实目标。
def test_wall_wider_than_the_window_needs_the_coarse_guide():
    data = wall_chart()
    phase1 = plan_navigation(request(data))
    assert phase1.status != AlgorithmStatus.SUCCESS
    phase2 = plan_navigation(request(data, guide_grid=guide(data)))
    assert phase2.status == AlgorithmStatus.SUCCESS, phase2.message
    np.testing.assert_array_equal(phase2.route[-1], GOAL)
    assert phase2.trajectory.goal == GOAL[:2]
    assert crossings_at(phase2.route, 65.0) and all(y > 150 for y in crossings_at(phase2.route, 65.0))


# 验证：下一拍复用上一拍路线里的引导线，不再跑粗格 A*，路线仍从缺口绕。
def test_guide_is_reused_without_a_new_coarse_search(monkeypatch):
    data = wall_chart()
    grid = guide(data)
    first = plan_navigation(request(data, guide_grid=grid))
    assert first.status == AlgorithmStatus.SUCCESS, first.message
    monkeypatch.setattr(runtime, 'coarse_guide', lambda *a, **k: pytest.fail('coarse search repeated'))
    moved = VesselState(float(first.route[1, 0]) * .2, float(first.route[1, 1]) * .2, stamp=2.)
    second = plan_navigation(request(data, guide_grid=grid, state=moved, route=first.route))
    assert second.status == AlgorithmStatus.SUCCESS, second.message
    assert not second.searched
    assert all(y > 150 for y in crossings_at(second.route, 65.0))


# 验证：已知地图上根本没有路（墙封死）时直接报目标不可达，而不是冲到墙边。
def test_unreachable_goal_on_the_known_map_is_reported():
    data = wall_chart(top=250)
    result = plan_navigation(request(data, guide_grid=guide(data)))
    assert result.status == AlgorithmStatus.NO_PATH
    assert 'unreachable on the known map' in result.message


# 验证：开阔水面上有粗格图与没有时路线完全一样（引导线退化为直线）。
def test_open_water_matches_phase_one():
    data = np.zeros((500, 600), dtype=np.int8)
    phase1 = plan_navigation(request(data))
    phase2 = plan_navigation(request(data, guide_grid=guide(data, margin=500.0)))
    assert phase1.status == phase2.status == AlgorithmStatus.SUCCESS
    np.testing.assert_allclose(phase2.route, phase1.route)


# 验证：航路模式下远航点也沿引导线绕；直连剪枝不会把窗口外的引导线拉成穿墙的直线。
def test_route_mode_follows_the_guide_and_shortcuts_respect_the_chart():
    data = wall_chart()
    result = plan_navigation(request(data, guide_grid=guide(data), waypoints=((*GOAL, 2.0),)))
    assert result.status == AlgorithmStatus.SUCCESS, result.message
    np.testing.assert_array_equal(result.route[-1, :2], GOAL[:2])
    assert crossings_at(result.route, 65.0) and all(y > 150 for y in crossings_at(result.route, 65.0))
    phase1 = plan_navigation(request(data, waypoints=((*GOAL, 2.0),)))
    assert phase1.status != AlgorithmStatus.SUCCESS


# Sydney Regatta 北湖：细格窗口里画入地图（相当于第 2 步），粗格图来自同一份地图。
SYDNEY = REPO / 'src/sim_env/config/charts/sydney_regatta.yaml'
# 海图在 sim_env 包里；不带仿真的交付包（如 CCS）没有它，相关用例跳过。
needs_sydney = pytest.mark.skipif(not SYDNEY.is_file(), reason='sim_env Sydney chart is not in this tree')


def chart_crosses_land(chart, route, skip_last=30.0):
    """True when the route (except its last ``skip_last`` metres) passes a no-go chart cell."""
    points = np.asarray(route)[:, :2]
    total = np.r_[0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
    for a, b, s in zip(points[:-1], points[1:], total[:-1]):
        n = max(2, int(np.linalg.norm(b - a)) + 1)
        for t in np.linspace(0, 1, n):
            if s + t * np.linalg.norm(b - a) > total[-1] - skip_last:
                return False
            x, y = a + t * (b - a)
            i = int(math.floor((y - chart.origin_y) / chart.resolution))
            j = int(math.floor((x - chart.origin_x) / chart.resolution))
            if 0 <= i < chart.height and 0 <= j < chart.width and chart.data[i, j] == NO_GO:
                return True
    return False


@needs_sydney
@pytest.mark.parametrize('start, goal', [((-520.0, 190.0), (-985.0, 140.0, 0.0)),
                                         ((520.0, 230.0), (-760.0, 600.0, 0.0))])
def test_sydney_north_lake_routes_stay_on_water(start, goal):
    chart = load_map_yaml(SYDNEY)
    data = chart.data
    state = VesselState(*start, stamp=1.)
    base = PlanningRequest(version=1, goal=goal, state=state,
                           grid=fine_window(data, chart.origin_x, chart.origin_y, *start, size=400),
                           route=np.empty((0, 3)), parameters=parameters())
    phase1 = plan_navigation(base)
    # 第一阶段窗口外是直线，直接穿过陆地（就算本拍规划成功，路线也是错的）。
    assert phase1.status != AlgorithmStatus.SUCCESS or chart_crosses_land(chart, phase1.route)
    grid = build_guide_grid(data, chart.resolution, chart.origin_x, chart.origin_y, guide_resolution=5.0,
                            clearance=6.0, threshold=THRESHOLD)
    phase2 = plan_navigation(replace(base, guide_grid=grid))
    assert phase2.status == AlgorithmStatus.SUCCESS, phase2.message
    np.testing.assert_array_equal(phase2.route[-1], goal)
    assert not chart_crosses_land(chart, phase2.route)


# 验证：航路模式下窗外航点连续多拍都能规划。2026-10-19 Sydney 0211 仿真里过第一个航点后，复用的引导线丢了旧路线离开窗口的点，
# 船位直连窗外顶点在窗口边滑开出口点、再连过去在粗格上穿陆地，于是一拍 NO_PATH 一拍成功地交替，全局路径闪、船爬行。
@needs_sydney
def test_route_mode_keeps_planning_across_ticks_toward_a_far_waypoint():
    chart = load_map_yaml(SYDNEY)
    grid = build_guide_grid(chart.data, chart.resolution, chart.origin_x, chart.origin_y, guide_resolution=5.0,
                            clearance=6.0, threshold=THRESHOLD)
    previous, goal = (-706.0, 314.0), (-985.0, 140.0)
    waypoint = (*goal, math.atan2(goal[1] - previous[1], goal[0] - previous[0]), 2.0)
    state, route = VesselState(-703.2, 313.0, 2.6, stamp=1.), np.empty((0, 3))
    for tick in range(6):
        result = plan_navigation(PlanningRequest(
            version=tick + 1, goal=waypoint[:3], state=state,
            grid=fine_window(chart.data, chart.origin_x, chart.origin_y, state.x, state.y, size=400),
            route=route, parameters=parameters(), waypoints=(waypoint,), waypoint_radius=3.0, guide_grid=grid))
        assert result.status == AlgorithmStatus.SUCCESS, (tick, result.message)
        assert not chart_crosses_land(chart, result.route)
        route = result.route
        heading = math.atan2(route[1, 1] - route[0, 1], route[1, 0] - route[0, 0])
        state = VesselState(state.x + 3 * math.cos(heading), state.y + 3 * math.sin(heading), heading,
                            stamp=tick + 2.)
