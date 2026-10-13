# 纯数值公共几何工具：角度规整、限幅、四元数偏航提取和路径中心线采样碰撞检查。
"""Angle and geometry helpers shared by pure numerical algorithms."""
import math
import numpy as np


# 将标量或数组角度规整到 [-π,π)，标量输入返回 Python float。
def wrap_angle(angle):
    result = (np.asarray(angle) + math.pi) % (2.0 * math.pi) - math.pi
    return float(result) if result.ndim == 0 else result


pi2pi = wrap_angle


# 检查上下界顺序后把数值限制在闭区间。
def clamp(value, lower, upper):
    if lower > upper:
        raise ValueError("lower must not exceed upper")
    return min(upper, max(lower, value))


# 先验证并归一化四元数，再按 ROS 约定提取平面偏航角。
def quaternion_yaw(x, y, z, w):
    norm = math.sqrt(x*x + y*y + z*z + w*w)
    if not math.isfinite(norm) or norm < 1e-12:
        raise ValueError("Invalid quaternion")
    x, y, z, w = (v / norm for v in (x, y, z, w))
    return math.atan2(2*(w*z + x*y), 1-2*(y*y + z*z))


# 中心线每段最多半格间距采样；该工具不覆盖船体尺寸，也不提供软膨胀区逃逸例外。
def path_is_clear(grid, path, threshold=254, unknown_is_obstacle=True):
    """Check every segment with at most half-cell sample spacing."""
    a = np.asarray(path, dtype=float)
    if a.ndim != 2 or a.shape[0] == 0 or a.shape[1] < 2 or not np.isfinite(a).all():
        return False
    if grid.is_blocked(*a[0, :2], threshold, unknown_is_obstacle):
        return False
    for p, q in zip(a[:-1, :2], a[1:, :2]):
        n = max(1, int(math.ceil(np.linalg.norm(q-p) / (0.5*grid.resolution))))
        for f in np.linspace(0.0, 1.0, n+1):
            if grid.is_blocked(*(p + f*(q-p)), threshold, unknown_is_obstacle):
                return False
    return True


# 平移参考折线：入口点先接到原折线上离它最近的点，再沿原折线走到终点；去掉相邻重合点。
# 决策的扫掠检查与航控的平移控制器共用，保证检查过的路径就是实际要走的路径。
def translation_polyline(entry, path):
    """Return an (M, 2) polyline from ``entry`` onto ``path`` and along it to its end.

    ``path`` is a nonempty sequence of points whose last point is the target.
    A one-point path gives a straight leg. Otherwise the entry joins the path at
    its closest point, so a vessel that starts beside the first leg does not go
    back to the first vertex. M >= 1; consecutive points closer than 1e-6 m are
    merged, which leaves a single point when the entry is already at the target.
    """
    points = np.asarray(path, dtype=float)
    start = np.asarray(entry, dtype=float)
    if (points.ndim != 2 or points.shape[1] != 2 or not len(points) or start.shape != (2,)
            or not np.isfinite(points).all() or not np.isfinite(start).all()):
        raise ValueError("translation polyline needs a finite entry and a nonempty (N, 2) path")
    if len(points) == 1:
        joined = [start, points[0]]
    else:
        begin, delta = points[:-1], np.diff(points, axis=0)
        squared = np.sum(delta * delta, axis=1)
        # 零长度线段退化为它的起点，避免除零。
        safe = np.where(squared > 0, squared, 1.)
        fraction = np.clip(np.sum((start - begin) * delta, axis=1) / safe, 0., 1.)
        fraction = np.where(squared > 0, fraction, 0.)
        candidates = begin + fraction[:, None] * delta
        nearest = int(np.argmin(np.sum((candidates - start) ** 2, axis=1)))
        joined = [start, candidates[nearest], *points[nearest + 1:]]
    result = [joined[0]]
    for point in joined[1:]:
        if np.linalg.norm(point - result[-1]) > 1e-6:
            result.append(point)
    return np.asarray(result, dtype=float)
