# 规划窗口：代价地图快照内缩 margin 的矩形；地图外的目标经窗口边上的出口点沿直线接过去。
"""Planning window for goals beyond the current costmap snapshot.

The costmap is a finite record of what has been observed, not the edge of the
sea. Space outside the snapshot carries no obstacle information, exactly like
unobserved cells inside it (``track_unknown_space: false``), so it is treated
as open water: the grid search ends at a gate on the window boundary and the
route continues along a guide polyline (the straight line to the goal). Only
the part inside the window can be validated; the executable trajectory is
still checked on the latest map.
"""
from collections import deque
import math

import numpy as np

try:  # 连通区域标记用 scipy（C 实现）；没有时退回纯 Python 广度优先搜索，结果相同、慢一些。
    from scipy.ndimage import label as _label
except ImportError:  # pragma: no cover - depends on the host
    _label = None


# 地图快照按 margin 内缩后的范围；内缩至少一格、至多短边的四分之一，小地图上窗口不为空。
def window_bounds(grid, margin):
    """Return ``(x0, y0, x1, y1)`` of the snapshot shrunk by the effective margin."""
    margin = float(margin)
    if not math.isfinite(margin) or margin < 0:
        raise ValueError('planning window margin must be finite and nonnegative')
    width, height = grid.width*grid.resolution, grid.height*grid.resolution
    inset = min(max(margin, grid.resolution), .25*min(width, height))
    return (grid.origin_x+inset, grid.origin_y+inset,
            grid.origin_x+width-inset, grid.origin_y+height-inset)


# 点落在代价地图快照之外时才按远目标处理；地图内的目标保持原有搜索与复核。
def is_beyond(grid, point):
    """True when ``point`` lies outside the costmap snapshot."""
    return grid.world_to_map(float(point[0]), float(point[1])) is None


def _inside(bounds, point):
    x0, y0, x1, y1 = bounds
    return x0 <= point[0] <= x1 and y0 <= point[1] <= y1


# 点是否在规划窗口内（含边界）。
def inside_window(grid, point, *, margin):
    """True when ``point`` lies inside the planning window, boundary included."""
    return _inside(window_bounds(grid, margin), point)


# 起点在窗口内时，线段离开窗口处的比例；按 x、y 两组边界分别求交取最早者。
def _exit_fraction(bounds, start, end):
    """Fraction along ``start -> end`` where the segment leaves the window."""
    x0, y0, x1, y1 = bounds
    delta = end-start
    fraction = 1.
    for axis, (low, high) in enumerate(((x0, x1), (y0, y1))):
        if delta[axis] > 0:
            fraction = min(fraction, (high-start[axis])/delta[axis])
        elif delta[axis] < 0:
            fraction = min(fraction, (low-start[axis])/delta[axis])
    return max(0., fraction)


# 交点被占时只沿朝向窗口外引导点的边取样，使出口点到该点的连线一出发就离开窗口。
def _facing_sides(bounds, beyond, spacing):
    x0, y0, x1, y1 = bounds
    count_x = max(2, int(math.ceil((x1-x0)/spacing))+1)
    count_y = max(2, int(math.ceil((y1-y0)/spacing))+1)
    xs, ys = np.linspace(x0, x1, count_x), np.linspace(y0, y1, count_y)
    sides = []
    if beyond[0] > x1:
        sides.append(np.column_stack((np.full(count_y, x1), ys)))
    if beyond[0] < x0:
        sides.append(np.column_stack((np.full(count_y, x0), ys)))
    if beyond[1] > y1:
        sides.append(np.column_stack((xs, np.full(count_x, y1))))
    if beyond[1] < y0:
        sides.append(np.column_stack((xs, np.full(count_x, y0))))
    return np.vstack(sides)


# 从起点出发在细格上能到达的可通行格（八邻域，与 A* 的阻塞规则一致）。起点常落在膨胀软代价带里，
# 以起点附近 seed 格以内的可通行格作种子，相当于 A* 起点按严格下降规则离开膨胀带。
def reachable_cells(grid, start, threshold=254., unknown_is_obstacle=True, seed=4):
    """Boolean (height, width) mask of free cells connected to ``start``."""
    costs = np.asarray(grid.data)
    free = costs < threshold
    if unknown_is_obstacle:
        free &= costs != 255
    else:
        free |= costs == 255
    cell = grid.world_to_map(float(start[0]), float(start[1]))
    if cell is None:
        return np.zeros_like(free)
    x, y = cell
    y0, y1 = max(0, y - seed), min(grid.height, y + seed + 1)
    x0, x1 = max(0, x - seed), min(grid.width, x + seed + 1)
    seeds = np.zeros_like(free)
    seeds[y0:y1, x0:x1] = free[y0:y1, x0:x1]
    if not seeds.any():
        return seeds
    if _label is not None:
        labels, _ = _label(free, structure=np.ones((3, 3), dtype=int))
        return np.isin(labels, np.unique(labels[seeds]))
    reached = seeds.copy()
    queue = deque(zip(*np.nonzero(seeds)))
    while queue:
        i, j = queue.popleft()
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                a, b = i + di, j + dj
                if 0 <= a < grid.height and 0 <= b < grid.width and free[a, b] and not reached[a, b]:
                    reached[a, b] = True
                    queue.append((a, b))
    return reached


# 引导线第一次离开窗口处的出口点：交点从起点可到达就用交点，否则取朝外边上离交点最近、且可到达的可通行点。
def planning_gate(guide, grid, *, margin, threshold=254., unknown_is_obstacle=True):
    """Return ``(gate, index)`` where ``guide`` first leaves the window, or ``None``.

    ``gate`` is ``(x, y, yaw)`` facing ``guide[index]``, the first guide vertex
    outside the window. A gate is free by the planner's goal rule
    (``GridSnapshot.is_blocked`` with the same threshold and unknown policy)
    and reachable from ``guide[0]`` inside the snapshot (``reachable_cells``);
    a free point in a separate pocket of water would only make the fine search
    fail. A blocked or unreachable crossing slides along the window sides whose
    outward half-plane contains that vertex, so the continuation leaves the
    window at once. ``None`` means the start is outside the window, the guide
    never leaves it, or those sides have no free reachable sample.
    """
    # 引导点可以是位姿或带航速的航点，只取前两项坐标。
    points = np.array([np.asarray(point, dtype=float)[:2] for point in guide])
    if points.ndim != 2 or len(points) < 2 or points.shape[1] != 2 or not np.isfinite(points).all():
        raise ValueError('guide must contain at least two finite (x, y) points')
    bounds = window_bounds(grid, margin)
    if not _inside(bounds, points[0]):
        return None
    index = next((i for i in range(1, len(points)) if not _inside(bounds, points[i])), None)
    if index is None:
        return None
    start, beyond = points[index-1], points[index]
    crossing = start+_exit_fraction(bounds, start, beyond)*(beyond-start)
    reachable = reachable_cells(grid, points[0], threshold, unknown_is_obstacle)

    def free(point):
        cell = grid.world_to_map(float(point[0]), float(point[1]))
        return (cell is not None and reachable[cell[1], cell[0]]
                and not grid.is_blocked(float(point[0]), float(point[1]), threshold, unknown_is_obstacle))

    if free(crossing):
        best = crossing
    else:
        candidates = [point for point in _facing_sides(bounds, beyond, grid.resolution) if free(point)]
        if not candidates:
            return None
        candidates = np.asarray(candidates)
        best = candidates[int(np.argmin(np.linalg.norm(candidates-crossing, axis=1)))]
    yaw = math.atan2(beyond[1]-best[1], beyond[0]-best[0])
    return np.array([best[0], best[1], yaw]), index


# 在路线第一次离开窗口处切开：返回（窗口内前缀，以截断点开头的窗口外剩余部分）。
def split_at_window(path, grid, *, margin):
    """Split ``path`` where it first leaves the window into ``(prefix, rest)``.

    ``prefix`` ends with the cut point and ``rest`` starts with it. A path that
    stays on the grid returns ``(path, empty)``, so goals inside the map keep
    their full validation. ``None`` means the path starts outside the window
    and has no checkable prefix.
    """
    points = np.asarray(path, dtype=float)
    if points.ndim != 2 or not len(points) or points.shape[1] != 3 or not np.isfinite(points).all():
        raise ValueError('path must contain finite (x, y, yaw) rows')
    if not any(is_beyond(grid, point) for point in points):
        return points, np.empty((0, 3))
    bounds = window_bounds(grid, margin)
    if not _inside(bounds, points[0]):
        return None
    index = next(i for i in range(1, len(points)) if not _inside(bounds, points[i]))
    start, end = points[index-1], points[index]
    cut = start+_exit_fraction(bounds, start[:2], end[:2])*(end-start)
    cut[2] = math.atan2(end[1]-start[1], end[0]-start[0])
    return np.vstack((points[:index], cut)), np.vstack((cut, points[index:]))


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


# 只复核路线在窗口内的部分：整条都在地图内则原样返回，否则截到第一次离开窗口处。
def window_prefix(path, grid, *, margin):
    """Cut ``path`` where it first leaves the window, for collision validation.

    A path that stays on the grid is returned unchanged, so goals inside the map
    keep their full validation. ``None`` means the path starts outside the
    window and has no checkable prefix. A caller reusing an old route must also
    reject a first route vertex outside the window: the cut would then fall on
    a backward stub and leave the forward route unchecked.
    """
    split = split_at_window(path, grid, margin=margin)
    return None if split is None else split[0]
