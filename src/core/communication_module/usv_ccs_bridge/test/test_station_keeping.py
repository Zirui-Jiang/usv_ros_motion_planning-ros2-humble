# 0331 定点位控到点后的保持：逐条判断，再在替身船模上闭环。
import math

import pytest

from usv_ccs_bridge.fake_server import SPEED_TABLE
from usv_ccs_bridge.helm import wrap_degrees
from usv_ccs_bridge.jet_control import JetControlConfig, RescueJetController
from usv_ccs_bridge.protocol import KNOT
from usv_ccs_bridge.station_keeping import StationKeeper
from usv_ccs_bridge.vessel_model import NomotoVessel, VesselParams


def keeper():
    return StationKeeper(150.0, 5.0)


# 半径内、艏向在死区内：不出力。
def test_inside_the_deadband_does_nothing():
    order = keeper().order(10.0, 0.0, 95.0, 0.0, 90.0)
    assert order.direct == (0, 0.0) and order.heading == 90.0


# 期望艏向不限制：半径内不出力，也不改期望艏向。
def test_free_heading_only_stops():
    order = keeper().order(10.0, 0.0, 95.0, 0.0, None)
    assert order.direct == (0, 0.0) and order.heading is None


# 航速还高时先滑停，慢下来才用喷口转；转向方向取小角度一侧（左负右正）。
def test_coast_then_turn_the_short_way():
    k = keeper()
    assert k.order(0.0, 0.0, 90.0, 8.0, 180.0).direct == (0, 0.0)
    assert k.order(0.0, 0.0, 90.0, 1.0, 180.0).direct == (15, 35.0)
    assert k.order(0.0, 0.0, 90.0, 1.0, 10.0).direct == (15, -35.0)


# 漂出半径：没对准先转，对准了走控制器开回去；回到半径一半以内才停。
def test_return_with_hysteresis():
    k = keeper()
    order = k.order(0.0, 200.0, 180.0, 0.0, 90.0)
    assert k.returning and order.heading == pytest.approx(0.0) and order.direct == (15, 35.0)
    order = k.order(0.0, 200.0, 5.0, 0.0, 90.0)
    assert order.direct is None and (order.knots, order.heading) == (5.0, pytest.approx(0.0))
    assert k.order(0.0, 100.0, 0.0, 5.0, 90.0).direct is None and k.returning
    k.order(0.0, 60.0, 0.0, 5.0, 90.0)
    assert not k.returning
    k.returning = True
    k.reset()
    assert not k.returning


def test_invalid_parameters():
    with pytest.raises(ValueError):
        StationKeeper(0.0, 5.0)


# 闭环：到点带速、背对保持点、侧向、艏向反向，几种船模偏差下都收敛到期望艏向，不漂出 1.5 倍半径。
@pytest.mark.parametrize("params", [VesselParams(), VesselParams(rudder_bias=2.0), VesselParams(steering="rudder")])
@pytest.mark.parametrize("start, heading, knots, wanted", [
    ((-23.0, -5.0), 75.0, 2.3, 30.0),
    ((-20.0, 0.0), 90.0, 6.0, 30.0),
    ((0.0, 60.0), 0.0, 0.0, 200.0),
    ((80.0, 0.0), 0.0, 0.0, 90.0),
    ((5.0, 5.0), 45.0, 0.0, 225.0),
])
def test_closed_loop_converges(params, start, heading, knots, wanted):
    vessel = NomotoVessel(start[0], start[1], heading, knots * KNOT, SPEED_TABLE, params)
    jet = RescueJetController.linear(38.0, JetControlConfig())
    k = keeper()
    hold, worst = heading, 0.0
    for _ in range(600):
        order = k.order(-vessel.x, -vessel.y, vessel.heading, vessel.speed / KNOT, wanted)
        hold = hold if order.heading is None else order.heading
        if order.direct is not None:
            left, nozzle = order.direct
            right = left
        else:
            left, azimuth, right, _ = jet.update(hold, vessel.heading, order.knots * KNOT, vessel.speed, 1.0)
            nozzle = -azimuth
        vessel.step_jets(1.0, left, nozzle, right, nozzle)
        worst = max(worst, math.hypot(vessel.x, vessel.y))
    assert worst <= 1.5 * k.radius
    assert abs(wrap_degrees(wanted - vessel.heading)) <= 15.0
