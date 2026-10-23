# 粗格引导线：由已知地图建覆盖整个作业区的粗格图，在上面搜出绕开远处不可通行区的引导线。
"""Coarse guide polylines from a known map (远距离规划第二阶段).

The fine costmap window only knows what is near the vessel. A known map
(chart) is downsampled into a coarse grid covering the whole area; a coarse
A* there yields a guide polyline that goes around no-go areas larger than the
window. ``planning_window.planning_gate`` then joins the guide to the fine
search exactly as in phase 1, where the guide was a straight line.

Coarse cell costs follow the fine costmap convention used by the planners:
254 for cells containing any no-go chart cell, then a band whose cost decays
strictly from 253 to just above the blocking threshold over the hull
half-diagonal plus a clearance, and 0 elsewhere. Everything outside the chart
is open water. The decaying band lets a start inside it escape by strictly
descending costs, as the fine planner does.
"""
import math

import numpy as np

from common.models import GridSnapshot
from path_planner.graph_planner.astar_planner import AStarPathPlanner
from path_planner.path_planner_core import path_is_clear_with_inflation_escape
from path_processor import ShortcutPathProcessor

from .planning_window import inside_window, split_at_window

LETHAL = 254
CHART_NO_GO = 100


# 由地图（int8：100 不可通行、0 可通行、-1 未知）建粗格图：按最大值降采样、外扩 margin、膨胀成递减代价带。
def build_guide_grid(chart, resolution, origin_x, origin_y, *, guide_resolution, clearance, threshold,
                     margin=500.0, frame_id="otter/map", stamp=0.0):
    """Return a coarse ``GridSnapshot`` for guide planning.

    ``clearance`` (m) is the distance kept from no-go areas, normally the hull
    half-diagonal plus a safety distance. ``threshold`` is the planners'
    blocking cost (254 * obstacle_factor); band costs stay above it.
    ``margin`` (m) of open water surrounds the chart so guides can leave it.
    """
    data = np.asarray(chart)
    if data.ndim != 2 or not data.size:
        raise ValueError("chart must be a nonempty 2-D array")
    if not all(math.isfinite(v) and v > 0 for v in (resolution, guide_resolution)):
        raise ValueError("resolutions must be finite and positive")
    if not (math.isfinite(clearance) and clearance >= 0 and math.isfinite(margin) and margin >= 0):
        raise ValueError("clearance and margin must be finite and nonnegative")
    if not 0 < threshold < 253:
        raise ValueError("threshold must lie between 0 and 253")
    factor = max(1, int(round(guide_resolution / resolution)))
    coarse = factor * resolution
    height, width = data.shape
    rows, cols = -(-height // factor), -(-width // factor)
    padded = np.zeros((rows * factor, cols * factor), dtype=bool)
    padded[:height, :width] = data == CHART_NO_GO
    pooled = padded.reshape(rows, factor, cols, factor).any(axis=(1, 3))
    border = int(math.ceil(margin / coarse))
    no_go = np.zeros((rows + 2 * border, cols + 2 * border), dtype=bool)
    no_go[border:border + rows, border:border + cols] = pooled
    cost = np.where(no_go, LETHAL, 0).astype(np.uint8)
    # 膨胀带逐圈（圆盘半径 1..n 格）赋值，代价随离障碍的距离严格递减，且都高于阻塞阈值。
    rings = int(math.ceil(clearance / coarse))
    floor = int(math.floor(threshold)) + 1
    reached = no_go
    for ring in range(1, rings + 1):
        grown = _dilate(no_go, ring)
        value = 253 if rings == 1 else int(round(253 - (253 - floor) * (ring - 1) / (rings - 1)))
        cost[grown & ~reached] = max(value, floor)
        reached = grown
    return GridSnapshot(cost, coarse, origin_x - border * coarse, origin_y - border * coarse, stamp, frame_id)


# 圆盘结构元素的二值膨胀（半径按格计），超出边界的部分丢弃。
def _dilate(mask, radius):
    height, width = mask.shape
    out = np.zeros_like(mask)
    padded = np.pad(mask, radius)
    for dy in range(-radius, radius + 1):
        for dx in range(-radius, radius + 1):
            if dx * dx + dy * dy <= radius * radius:
                out |= padded[radius + dy:radius + dy + height, radius + dx:radius + dx + width]
    return out


def covers(guide_grid, point):
    return guide_grid.world_to_map(float(point[0]), float(point[1])) is not None


# 点所在粗格可通行时原样返回该点，否则就近找代价低于阈值的格子中心；search 为搜索半径（格），找不到返回 None。
def nearest_free(guide_grid, point, threshold, search):
    cell = guide_grid.world_to_map(float(point[0]), float(point[1]))
    if cell is None:
        return None
    x, y = cell
    if guide_grid.data[y, x] < threshold:
        return np.asarray(point, dtype=float)[:2].copy()
    y0, y1 = max(0, y - search), min(guide_grid.height, y + search + 1)
    x0, x1 = max(0, x - search), min(guide_grid.width, x + search + 1)
    rows, cols = np.nonzero(guide_grid.data[y0:y1, x0:x1] < threshold)
    if not len(rows):
        return None
    k = int(np.argmin((rows + y0 - y) ** 2 + (cols + x0 - x) ** 2))
    return np.array(guide_grid.map_to_world(int(cols[k] + x0), int(rows[k] + y0)))


def _clear(guide_grid, points, threshold, deadline=None):
    return path_is_clear_with_inflation_escape(guide_grid, points, threshold, False, outline_map=False,
                                               allow_corner_cutting=False, deadline=deadline)


# 引导线在粗格上是否畅通；起点可在膨胀带里按严格下降规则离开，终点在膨胀带里时只放过最后一段短连接。
def guide_is_clear(guide_grid, guide, threshold, deadline=None):
    """True when ``guide`` stays clear on the coarse grid.

    The final vertex is the exact goal. When its coarse cell is free the whole
    polyline is checked. When it lies inside the (deliberately conservative)
    band, the guide must end with a free coarse vertex before the goal: only
    that last short connection is exempt, and the fine planner validates it
    once the goal enters the window. A two-vertex guide into the band fails.
    """
    points = np.asarray(guide, dtype=float)[:, :2]
    if len(points) < 2:
        return False
    cell = guide_grid.world_to_map(float(points[-1, 0]), float(points[-1, 1]))
    if cell is not None and guide_grid.data[cell[1], cell[0]] < threshold:
        body = points
    elif len(points) >= 3:
        body = points[:-1]
    else:
        return False
    if not all(covers(guide_grid, point) for point in body):
        return False
    return _clear(guide_grid, body, threshold, deadline)


# 去掉相邻重复点（间距不超过 1 微米）。
def _dedupe(points):
    points = np.asarray(points, dtype=float)
    keep = np.r_[True, np.linalg.norm(np.diff(points, axis=0), axis=1) > 1e-6]
    return points[keep]


# 求引导线：粗格上两端之间直线畅通就用直线，否则粗格 A* 加直连剪枝；返回 N×2 折线或 None（粗格上无路）。
def coarse_guide(start, goal, guide_grid, *, threshold, timeout, max_expansions, snap_cells=12, deadline=None):
    """Return a guide polyline ``[start, ..., goal]`` (N, 2), or ``None``.

    Start and goal are snapped to the nearest free coarse cell centre (within
    ``snap_cells``); the exact endpoints stay as the first and last vertices.
    ``None`` means no free cell near an endpoint or no coarse route.
    """
    start, goal = np.asarray(start, float)[:2], np.asarray(goal, float)[:2]
    entry = nearest_free(guide_grid, start, threshold, snap_cells)
    exit_ = nearest_free(guide_grid, goal, threshold, snap_cells)
    if entry is None or exit_ is None:
        return None
    if _clear(guide_grid, np.array([entry, exit_]), threshold, deadline):
        return _dedupe([start, exit_, goal])
    planner = AStarPathPlanner({"planner_name": "astar", "timeout": timeout, "max_expansions": max_expansions,
                                "obstacle_factor": min(1.0, threshold / 254.0), "unknown_is_obstacle": False,
                                "outline_map": False, "allow_corner_cutting": False})
    found = planner.plan((*entry, 0.0), (*exit_, 0.0), guide_grid)
    if found.status.value == "timeout":
        raise TimeoutError("coarse guide search exceeded its budget")
    if not found.success:
        return None
    path = found.path
    path[0, :2], path[-1, :2] = entry, exit_
    if len(path) > 2:
        path = ShortcutPathProcessor(lambda p: _clear(guide_grid, p, threshold, deadline)).process(
            path, deadline=deadline)
    return _dedupe(np.vstack(([start], path[:, :2], [goal])))


# 从上一拍的路线里取回窗口外那段作为引导线：终点必须是同一目标，且在当前粗格上仍畅通。
# 保留旧路线离开当前窗口的那一点，出口点就落在旧路线上；若船位直连第一个窗外顶点，
# 这条直线可能在窗口边上压陆地，滑开的出口点再连过去会在粗格上穿陆地。
def reusable_guide(route, start, goal, grid, guide_grid, *, margin, threshold, prune, deadline=None):
    """Return ``[start, cut, ...beyond-window vertices..., goal]`` (N, 2) or ``None``.

    ``prune(route, start)`` removes the part behind ``start`` (the planner's
    nearest-waypoint rule). Reuse requires the old route to end exactly at
    ``goal``, to start its remainder inside the window, and the remainder
    beyond the window to stay clear on the coarse grid. ``cut`` is where the
    old route leaves the current window, so ``planning_gate`` finds the gate
    on the old route instead of on the chord from ``start`` to the first
    vertex beyond the window, which can cross land.
    """
    points = np.asarray(route, dtype=float)
    if points.ndim != 2 or len(points) < 2 or points.shape[1] != 3 or not np.isfinite(points).all():
        return None
    if not np.allclose(points[-1, :2], np.asarray(goal, float)[:2], atol=1e-9):
        return None
    remaining = prune(points, start)
    if not len(remaining) or not inside_window(grid, remaining[0], margin=margin):
        return None
    split = split_at_window(np.vstack((np.asarray(start, float)[:3], remaining)), grid, margin=margin)
    if split is None or len(split[1]) < 2:
        return None
    rest = split[1][:, :2]
    if not guide_is_clear(guide_grid, rest, threshold, deadline):
        return None
    return _dedupe(np.vstack((np.asarray(start, float)[:2], rest)))


# 把引导线顶点变成 N×3 路点：中间点艏向指向下一点，最后一点用调用方给的精确目标位姿。
def guide_rows(points, final_pose):
    points = np.asarray(points, dtype=float)[:, :2]
    rows = np.zeros((len(points), 3))
    rows[:, :2] = points
    if len(points) > 1:
        delta = np.diff(points, axis=0)
        rows[:-1, 2] = np.arctan2(delta[:, 1], delta[:, 0])
    rows[-1] = np.asarray(final_pose, dtype=float)[:3]
    return rows
