# 0331 定点位控到点之后的保持逻辑：漂出半径就转向保持点开回去，回到半径一半以内停下并转到期望艏向。与 ROS 无关。
"""Station keeping for a 0331 position hold, once the vessel has arrived.

A water-jet boat cannot pivot on a power difference: astern thrust is much
weaker than ahead thrust, so one jet ahead and one astern push the boat forward
and hardly turn it. Turning at low speed therefore uses the nozzles directly:
both jets at ``turn_power`` with the nozzles over, which is a tight circle, and
the regular controllers are bypassed for it. Above ``coast_knots`` the boat
first coasts with the jets at zero, so that it turns slowly. It drives back at
``speed_knots`` through the regular controllers once it points within
``turn_gate`` degrees of the hold point, and inside the heading deadband the jets
stay at zero: holding the heading to the last degree would cost more drift than
it is worth.
"""
from dataclasses import dataclass
import math
from typing import Optional, Tuple

from .helm import wrap_degrees


# 这一拍的指令。direct 不为空时绕过控制器，直接发 (油门百分比, 喷口角度，普通舵右正)；否则按期望艏向（真北顺时针度，None 为
# 不改当前的期望艏向）和期望航速（节）走控制器。
@dataclass(frozen=True)
class StationOrder:
    heading: Optional[float]
    knots: float
    direct: Optional[Tuple[int, float]]


class StationKeeper:
    def __init__(self, radius, speed_knots, turn_power=15, turn_nozzle=35.0, coast_knots=6.0, turn_gate=30.0,
                 heading_band=10.0):
        if not (radius > 0.0 and speed_knots > 0.0 and turn_power > 0 and turn_nozzle > 0.0 and coast_knots > 0.0
                and turn_gate > 0.0 and heading_band >= 0.0):
            raise ValueError("invalid station keeping parameters")
        self.radius = float(radius)
        self.speed_knots = float(speed_knots)
        self.turn_power = int(turn_power)
        self.turn_nozzle = float(turn_nozzle)
        self.coast_knots = float(coast_knots)
        self.turn_gate = float(turn_gate)
        self.heading_band = float(heading_band)
        self.returning = False

    def reset(self):
        self.returning = False

    # dx、dy 为从船指向保持点的地图向量（米，东、北），heading、knots_now 为当前艏向和航速，wanted 为期望艏向（可为 None）。
    def order(self, dx, dy, heading, knots_now, wanted):
        distance = math.hypot(dx, dy)
        if distance > self.radius:
            self.returning = True
        elif distance < 0.5 * self.radius:
            self.returning = False
        if self.returning:
            bearing = math.degrees(math.atan2(dx, dy)) % 360.0
            error = wrap_degrees(bearing - heading)
            if abs(error) <= self.turn_gate:
                return StationOrder(bearing, self.speed_knots, None)
            return self._turn(bearing, error, knots_now)
        if wanted is None:
            return StationOrder(None, 0.0, (0, 0.0))
        error = wrap_degrees(float(wanted) - heading)
        if abs(error) <= self.heading_band:
            return StationOrder(float(wanted), 0.0, (0, 0.0))
        return self._turn(float(wanted), error, knots_now)

    # 低速转向：航速还高时先靠阻力滑停（喷泵不出力），慢下来再两台同油门、喷口打到底转小圈。
    def _turn(self, heading, error, knots_now):
        if abs(knots_now) > self.coast_knots:
            return StationOrder(heading, 0.0, (0, 0.0))
        return StationOrder(heading, 0.0, (self.turn_power, math.copysign(self.turn_nozzle, error)))
