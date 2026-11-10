# 验证仿冒平台发的 0411、0141、0211 能被 usv_ladds_bridge 的解析器原样读懂，并经中继帧送到桥这一侧；
# 桥经中继发的 OSJET 能到假平台并推动场景。
import json
from pathlib import Path
import sys
import threading
import time

import pytest

# usv_ladds_bridge 的源码根不在仓库根 conftest 的列表里（它有自己的 test/conftest.py），这里按同样方式加入。
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "usv_ladds_bridge"))

from common.geodesy import GeoReference  # noqa: E402
from usv_ladds_bridge.envelope import ENVELOPE_TOPICS, prepare_outbound_payload  # noqa: E402
from usv_ladds_bridge.obstacle_grid import parse_obstacle_message, target_discs  # noqa: E402
from usv_ladds_bridge.ownship import odometry_from_ownship_payload, parse_ownship_payload  # noqa: E402
from usv_ladds_bridge.route_task import parse_route  # noqa: E402
from usv_ladds_bridge.tcp_client import TcpRelayClient  # noqa: E402

from usv_ccs_bridge import protocol as p  # noqa: E402
from usv_ccs_bridge.fake_server import (FakeCcsServer, Scenario, ownship_payload, route_payload,  # noqa: E402
                                        targets_payload)

ORIGIN = GeoReference(30.5, 114.4, 0.0)


def test_payloads_parse_with_the_bridge_parsers():
    lat, lon, _ = ORIGIN.to_geographic(100.0, 50.0)
    state = odometry_from_ownship_payload(
        parse_ownship_payload(json.dumps(ownship_payload(lat, lon, 16.0, 90.0, 2.0))), ORIGIN)
    assert (state.x, state.y) == (pytest.approx(100.0, abs=0.01), pytest.approx(50.0, abs=0.01))
    assert state.yaw == pytest.approx(0.0, abs=1e-6)
    assert state.speed_mps == pytest.approx(16.0 * p.KNOT)
    # 平台转头率右正，桥的 angularZ 左正：右转 2 度/秒在 odom 里是负的。
    assert state.angular_z == pytest.approx(-0.0349, abs=1e-3)
    content, wrapped = parse_obstacle_message(json.dumps(targets_payload([(7, lat, lon, 10.0, 45.0, 60.0, 12.0)])))
    discs, skipped = target_discs(content, ORIGIN, default_radius=30.0)
    assert wrapped and skipped == 0 and len(discs) == 1
    assert discs[0].radius == pytest.approx(0.5 * (60.0 ** 2 + 12.0 ** 2) ** 0.5 + 10.0, abs=0.1)
    points = [ORIGIN.to_geographic(x, 0.0)[:2] for x in (0.0, 1000.0, 2000.0)]
    task = parse_route(json.dumps(route_payload(3, points, 16.0)), ORIGIN)
    assert task.travel_id == 3 and len(task.points) == 3
    assert task.points[-1].x == pytest.approx(2000.0, abs=0.01) and task.points[0].speed_knots == 16.0


# 端到端：桥这一侧连上假平台的中继，收到 hello 和 0411、0141、0211；发出的 OSJET（套 head 的 content.key）开始场景。
def test_relay_carries_state_to_the_bridge_and_orders_to_the_platform():
    server = FakeCcsServer((Scenario(minutes=0.05),), speedup=20.0, origin=(30.5, 114.4), relay_port=0)
    client = TcpRelayClient("127.0.0.1", server.relay_port, timeout=5.0)
    client.start()
    serving = threading.Thread(target=server.serve, daemon=True)
    serving.start()
    assert set(p.TOPICS) <= set(client.send_topics)
    message = p.encode_jet(57, 0.0, 57, 0.0)
    payload, _ = prepare_outbound_payload(json.dumps(dict(key=message.key)).encode(), message.topic, 1,
                                          envelope_topics=ENVELOPE_TOPICS | {message.topic})
    assert json.loads(payload)["content"]["key"] == "57,100,0.0,0,57,100,0.0,0"
    client.send(payload, topic=message.topic)
    topics = []
    deadline = time.monotonic() + 8.0
    while serving.is_alive() and time.monotonic() < deadline:
        try:
            packet = client.receive()
        except Exception:
            break
        if packet is None:
            time.sleep(0.01)
            continue
        topics.append(packet.topic)
    client.close()
    serving.join(5.0)
    assert server.jet_orders == (57, 0.0, 57, 0.0)
    assert {"0411", "0141", "0211"} <= set(topics)
    assert topics.count("0211") == 1 and topics.count("0411") >= 2
