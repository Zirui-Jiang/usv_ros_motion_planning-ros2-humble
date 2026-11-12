# 从代价地图快照里抹掉运动目标此刻的痕迹（激光或 0141 画上的障碍格），运动目标改由避碰层按预测处理；静止目标保留。
"""Remove moving targets from a costmap snapshot used for planning checks.

The static planner and the swept-hull check only know the map at one instant.
A moving vessel drawn there would make the route detour around where it is
now, or invalidate a trajectory that it will have left long before the own
vessel arrives. Cells within ``radius + margin`` of each moving target's
position at ``time`` are reset to free; targets slower than ``static_speed``
remain ordinary obstacles.
"""
import math

import numpy as np

from common.models import GridSnapshot


# 返回新的 GridSnapshot（不修改输入）；没有需要抹掉的目标时原样返回输入对象。
def mask_moving_targets(grid, targets, time, *, margin, static_speed):
    moving = [t for t in targets if t.speed >= static_speed]
    if grid is None or not moving:
        return grid
    data = np.array(grid.data, dtype=np.uint8, copy=True)
    resolution = grid.resolution
    changed = False
    for target in moving:
        cx, cy = target.position_at(time)
        radius = target.radius + margin
        x0 = max(0, math.floor((cx - radius - grid.origin_x) / resolution))
        x1 = min(grid.width - 1, math.floor((cx + radius - grid.origin_x) / resolution))
        y0 = max(0, math.floor((cy - radius - grid.origin_y) / resolution))
        y1 = min(grid.height - 1, math.floor((cy + radius - grid.origin_y) / resolution))
        if x0 > x1 or y0 > y1:
            continue
        xs = grid.origin_x + (np.arange(x0, x1 + 1) + 0.5) * resolution
        ys = grid.origin_y + (np.arange(y0, y1 + 1) + 0.5) * resolution
        # 栅格中心到目标的距离不超过 半径 + 半格对角线 时整格清零，保证目标外接圆覆盖的格子都被清掉。
        inside = np.hypot(xs[None, :] - cx, ys[:, None] - cy) <= radius + 0.7072 * resolution
        if inside.any():
            block = data[y0:y1 + 1, x0:x1 + 1]
            block[inside] = 0
            changed = True
    if not changed:
        return grid
    return GridSnapshot(data, grid.resolution, grid.origin_x, grid.origin_y, grid.stamp, grid.frame_id)
