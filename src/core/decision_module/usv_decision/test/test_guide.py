"""Coarse guide grid and guide polylines (远距离规划第二阶段)."""
import math

import numpy as np
import pytest

from common.models import GridSnapshot
from path_planner.path_planner import prune
from usv_decision.guide import (LETHAL, build_guide_grid, coarse_guide, guide_is_clear, guide_rows,
                                nearest_free, reusable_guide)

THRESHOLD = 254 * 0.25


# 地图坐标 (0, 0) 起、1 米一格的地图；wall 给出不可通行矩形 (x0, x1, y0, y1)。
def chart(width=400, height=300, walls=()):
    data = np.zeros((height, width), dtype=np.int8)
    for x0, x1, y0, y1 in walls:
        data[y0:y1, x0:x1] = 100
    return data


def guide_grid(data, clearance=6.0, margin=20.0):
    return build_guide_grid(data, 1.0, 0.0, 0.0, guide_resolution=5.0, clearance=clearance,
                            threshold=THRESHOLD, margin=margin)


def cost_at(grid, x, y):
    cell = grid.world_to_map(x, y)
    return int(grid.data[cell[1], cell[0]])


# 验证：按最大值降采样、外扩 margin，膨胀带代价逐圈严格递减且都高于阻塞阈值。
def test_build_pools_pads_and_grades_the_band():
    grid = guide_grid(chart(walls=[(100, 101, 100, 101)]), clearance=12.0)
    assert grid.resolution == 5.0 and (grid.origin_x, grid.origin_y) == (-20.0, -20.0)
    assert grid.width == 80 + 8 and grid.height == 60 + 8
    assert cost_at(grid, 102.0, 102.0) == LETHAL
    ring1, ring2, ring3 = cost_at(grid, 107.5, 102.5), cost_at(grid, 112.5, 102.5), cost_at(grid, 117.5, 102.5)
    assert LETHAL > ring1 > ring2 > ring3 > THRESHOLD
    assert cost_at(grid, 122.5, 102.5) == 0 and cost_at(grid, -15.0, -15.0) == 0


# 验证：开阔水面上引导线就是直线，不跑粗格 A*。
def test_open_water_guide_is_straight():
    grid = guide_grid(chart())
    guide = coarse_guide((20, 20), (380, 280), grid, threshold=THRESHOLD, timeout=5.0, max_expansions=100000)
    np.testing.assert_allclose(guide[0], (20, 20))
    np.testing.assert_allclose(guide[-1], (380, 280))
    assert len(guide) <= 3


# 引导线穿过竖线 x 时的各个 y 值。
def crossings_at(guide, x):
    ys = []
    for a, b in zip(guide[:-1], guide[1:]):
        if min(a[0], b[0]) <= x <= max(a[0], b[0]) and a[0] != b[0]:
            ys.append(a[1] + (x - a[0]) * (b[1] - a[1]) / (b[0] - a[0]))
    return ys


# 验证：墙只在远端留缺口时（地图外不留水面），引导线从缺口穿过，整条在粗格上畅通；完全堵死时返回 None。
def test_guide_goes_through_the_gap_or_reports_no_route():
    grid = guide_grid(chart(walls=[(200, 210, 0, 250)]), margin=0.0)
    guide = coarse_guide((50, 100), (350, 100), grid, threshold=THRESHOLD, timeout=5.0, max_expansions=100000)
    assert guide is not None and guide_is_clear(grid, guide, THRESHOLD)
    assert crossings_at(guide, 205.0) and all(y > 250 for y in crossings_at(guide, 205.0))
    # 地图外按开阔水面外扩时，墙的另一端（y < 0）也能绕，A* 选更近的那一端。
    around = coarse_guide((50, 100), (350, 100), guide_grid(chart(walls=[(200, 210, 0, 250)])),
                          threshold=THRESHOLD, timeout=5.0, max_expansions=100000)
    assert all(y < 0 for y in crossings_at(around, 205.0))
    sealed = guide_grid(chart(walls=[(200, 210, 0, 300)]), margin=0.0)
    assert coarse_guide((50, 100), (350, 100), sealed, threshold=THRESHOLD, timeout=5.0,
                        max_expansions=100000) is None


# 验证：目标贴着障碍落在膨胀带里时，就近换到可通行粗格，引导线倒数第二点可通行、终点仍是精确目标。
def test_goal_inside_the_band_is_snapped_but_kept_exact():
    grid = guide_grid(chart(walls=[(200, 210, 0, 300)]))
    goal = (196.0, 150.0)
    assert cost_at(grid, *goal) >= THRESHOLD
    guide = coarse_guide((50, 150), goal, grid, threshold=THRESHOLD, timeout=5.0, max_expansions=100000)
    np.testing.assert_allclose(guide[-1], goal)
    assert cost_at(grid, *guide[-2]) < THRESHOLD
    assert guide_is_clear(grid, guide, THRESHOLD)
    assert not guide_is_clear(grid, np.array([(50, 150), goal]), THRESHOLD)
    assert nearest_free(grid, goal, THRESHOLD, 0) is None


# 验证：上一拍路线里窗口外的部分在终点不变、粗格仍畅通时可复用；终点变了或被堵了就不复用。
def test_guide_is_reused_from_the_previous_route_only_when_still_valid():
    data = chart(walls=[(200, 210, 0, 250)])
    grid = guide_grid(data, margin=0.0)
    goal = (350.0, 100.0, 0.0)
    guide = coarse_guide((50, 100), goal, grid, threshold=THRESHOLD, timeout=5.0, max_expansions=100000)
    fine = GridSnapshot(np.zeros((100, 100), np.uint8), 1.0, 0.0, 50.0)  # 规划窗口 x 10..90、y 60..140
    route = guide_rows(np.vstack(([50, 100], [60, 102], guide[1:])), goal)
    reused = reusable_guide(route, (52.0, 100.0, 0.0), goal, fine, grid, margin=10.0, threshold=THRESHOLD,
                            prune=prune)
    assert reused is not None
    np.testing.assert_allclose(reused[0], (52, 100))
    np.testing.assert_allclose(reused[-1], goal[:2])
    # 第二点是旧路线离开窗口的点：在窗口边上、在旧路线 (60, 102) → 第一个窗外顶点那一段上，
    # 出口点因此落在旧路线上，而不是船位直连窗外顶点的那条直线上。
    cut, a, b = reused[1], route[1, :2], route[2, :2]
    assert min(abs(cut[0] - 10), abs(cut[0] - 90), abs(cut[1] - 60), abs(cut[1] - 140)) < 1e-9
    assert abs(np.cross(b - a, cut - a)) < 1e-9 and 0 < np.dot(cut - a, b - a) < np.dot(b - a, b - a)
    np.testing.assert_allclose(reused[2], b)
    assert reusable_guide(route, (52.0, 100.0, 0.0), (340.0, 100.0, 0.0), fine, grid, margin=10.0,
                          threshold=THRESHOLD, prune=prune) is None
    blocked = data.copy()
    blocked[250:300, 200:210] = 100
    assert reusable_guide(route, (52.0, 100.0, 0.0), goal, fine, guide_grid(blocked, margin=0.0), margin=10.0,
                          threshold=THRESHOLD, prune=prune) is None


# 验证：引导线顶点转成路点时中间点艏向指向下一点，最后一点用精确目标位姿。
def test_guide_rows_heading_and_final_pose():
    rows = guide_rows(np.array([[0, 0], [10, 0], [10, 10]]), (10.0, 10.0, 1.2))
    np.testing.assert_allclose(rows[:, 2], (0.0, math.pi / 2, 1.2))


def test_invalid_build_arguments_are_rejected():
    with pytest.raises(ValueError):
        build_guide_grid(np.zeros((0, 0), np.int8), 1.0, 0, 0, guide_resolution=5.0, clearance=6.0,
                         threshold=THRESHOLD)
    with pytest.raises(ValueError):
        build_guide_grid(chart(), 1.0, 0, 0, guide_resolution=5.0, clearance=6.0, threshold=300)
