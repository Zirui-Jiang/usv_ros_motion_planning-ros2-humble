# 速度障碍（VO）预筛：改向候选第一段的速度若落在某个目标的碰撞锥里（按匀速、在第一段的航行时间内会进入碰撞净距），
# 就是明显冲突的候选，不再推演（报告 4.5“先由速度障碍法剔除明显冲突速度”）。
"""Velocity-obstacle screening of candidate first legs.

For a candidate whose first leg is flown at velocity ``v`` for ``tau``
seconds, target ``j`` (constant velocity ``v_j``, combined collision radius
``R``) is in conflict when the relative motion brings the centres within
``R`` during ``[0, tau]``: the closest relative distance over that interval
is below ``R``. That is the truncated collision cone of the classical
velocity obstacle. Turning lag is ignored, so only obvious conflicts are
removed; everything else is left to the full rollout.
"""
import numpy as np


# 返回 (K,) 布尔数组：True 表示该速度在时长 tau 内与某个目标冲突。
# position 为本船位置；velocity (K, 2) 为候选速度；tau (K,) 秒；targets_xy、targets_v (M, 2)；radius (M,) 为碰撞中心距离。
def in_velocity_obstacle(position, velocity, tau, targets_xy, targets_v, radius):
    velocity = np.asarray(velocity, dtype=float)
    if not len(targets_xy) or not len(velocity):
        return np.zeros(len(velocity), dtype=bool)
    p = np.asarray(targets_xy, dtype=float) - np.asarray(position, dtype=float)[None, :]      # (M, 2)
    w = velocity[:, None, :] - np.asarray(targets_v, dtype=float)[None, :, :]                 # (K, M, 2) 本船相对目标的速度
    speed2 = np.sum(w * w, axis=2)
    along = np.sum(p[None] * w, axis=2)
    t = np.clip(np.where(speed2 > 1e-12, along / np.where(speed2 > 1e-12, speed2, 1.0), 0.0), 0.0,
                np.asarray(tau, dtype=float)[:, None])
    gap = p[None] - w * t[..., None]
    return np.any(np.hypot(gap[..., 0], gap[..., 1]) < np.asarray(radius, dtype=float)[None, :], axis=1)
