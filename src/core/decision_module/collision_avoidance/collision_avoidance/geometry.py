# 折线几何：按弧长取点和方向、把点投影到折线上（可限定弧长区间）、去掉共线的密集路点。
"""Polyline helpers with arc-length parameterisation (metres)."""
import math

import numpy as np


# 不可变的二维折线：相邻重合点在构造时合并，单点折线长度为零。
class Polyline:
    def __init__(self, points):
        values = np.asarray(points, dtype=float)
        if values.ndim != 2 or values.shape[1] < 2 or not len(values) or not np.isfinite(values[:, :2]).all():
            raise ValueError("polyline needs a finite (N, 2) array with N >= 1")
        values = values[:, :2]
        delta = np.diff(values, axis=0)
        keep = np.concatenate(([True], np.hypot(delta[:, 0], delta[:, 1]) > 1e-6))
        self.points = values[keep].copy()
        self.points.setflags(write=False)
        delta = np.diff(self.points, axis=0)
        self.cumulative = np.concatenate(([0.0], np.cumsum(np.hypot(delta[:, 0], delta[:, 1]))))
        self.length = float(self.cumulative[-1])

    # 弧长 s（可为数组）处的点；超出两端时取端点。
    def point_at(self, s):
        s = np.minimum(np.maximum(np.asarray(s, dtype=float), 0.0), self.length)
        if len(self.points) == 1:
            return np.broadcast_to(self.points[0], s.shape + (2,)).copy()
        x = np.interp(s, self.cumulative, self.points[:, 0])
        y = np.interp(s, self.cumulative, self.points[:, 1])
        return np.stack((x, y), axis=-1)

    # 弧长 s 处所在线段的方向（弧度）；单点折线返回 fallback。
    def heading_at(self, s, fallback=0.0):
        if len(self.points) == 1:
            return float(fallback)
        index = int(np.clip(np.searchsorted(self.cumulative, float(s), side="right") - 1, 0, len(self.points) - 2))
        delta = self.points[index + 1] - self.points[index]
        return math.atan2(delta[1], delta[0])

    # 点（可为 (K, 2) 数组）在折线上的最近投影：返回 (弧长, 距离)。lower/upper 限定参与比较的弧长区间（可为数组）。
    def project(self, points, lower=None, upper=None):
        values = np.asarray(points, dtype=float)
        single = values.ndim == 1
        values = np.atleast_2d(values)[:, :2]
        if len(self.points) == 1:
            distance = np.linalg.norm(values - self.points[0], axis=1)
            arcs = np.zeros(len(values))
            return (float(arcs[0]), float(distance[0])) if single else (arcs, distance)
        start = self.points[:-1]
        delta = np.diff(self.points, axis=0)
        squared = np.sum(delta * delta, axis=1)
        relative = values[:, None, :] - start[None, :, :]
        fraction = np.clip(np.sum(relative * delta[None, :, :], axis=2) / squared[None, :], 0.0, 1.0)
        nearest = start[None, :, :] + fraction[:, :, None] * delta[None, :, :]
        distance = np.linalg.norm(values[:, None, :] - nearest, axis=2)
        arcs = self.cumulative[None, :-1] + fraction * np.sqrt(squared)[None, :]
        if lower is not None or upper is not None:
            low = -np.inf if lower is None else np.asarray(lower, dtype=float).reshape(-1, 1)
            high = np.inf if upper is None else np.asarray(upper, dtype=float).reshape(-1, 1)
            outside = (arcs < low - 1e-9) | (arcs > high + 1e-9)
            # 区间内没有任何线段时退回全局最近点。
            allowed = ~outside
            empty = ~allowed.any(axis=1)
            allowed[empty] = True
            distance = np.where(allowed, distance, np.inf)
        best = np.argmin(distance, axis=1)
        rows = np.arange(len(values))
        result = arcs[rows, best], distance[rows, best]
        return (float(result[0][0]), float(result[1][0])) if single else result

    # 从弧长 s 起的剩余折线（首点为该处的插值点）。
    def suffix(self, s):
        s = float(np.clip(s, 0.0, self.length))
        start = self.point_at(s)
        later = self.points[self.cumulative > s + 1e-6]
        return np.vstack((start, later))


# 去掉与前后两段共线（转角不超过 tolerance 弧度）的中间路点，保留首尾和真正的折点；用于把 0.5 米重采样的航线
# 变回稀疏折线。只看相邻两段，所以圆弧（每步都转一点）上的点不会被去掉。
def simplify(points, tolerance=1e-3):
    values = np.asarray(points, dtype=float)
    if len(values) <= 2:
        return values.copy()
    xy = values[:, :2]
    keep = np.r_[True, np.linalg.norm(np.diff(xy, axis=0), axis=1) > 1e-9]
    values, xy = values[keep], xy[keep]
    if len(values) <= 2:
        return values.copy()
    delta = np.diff(xy, axis=0)
    first, second = delta[:-1], delta[1:]
    turn = np.abs(np.arctan2(first[:, 0] * second[:, 1] - first[:, 1] * second[:, 0],
                             np.sum(first * second, axis=1)))
    keep = np.r_[True, turn > tolerance, True]
    return values[keep].copy()
