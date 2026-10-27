# 验证仿冒平台顶替后端时发的 0411、0141、0211 能被 usv_ladds_bridge 的解析器原样读懂，并经中继帧送到桥这一侧。
import json
from pathlib import Path
import socket
import sys
import threading
import time

import pytest

# usv_ladds_bridge 的源码根不在仓库根 conftest 的列表里（它有自己的 test/conftest.py），这里按同样方式加入。
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "usv_ladds_bridge"))

from common.geodesy import GeoReference  # noqa: E402
from usv_ladds_bridge.obstacle_grid import parse_obstacle_message, target_discs  # noqa: E402
from usv_ladds_bridge.ownship import odometry_from_ownship_payload, parse_ownship_payload  # noqa: E402
from usv_ladds_bridge.route_task import parse_route  # noqa: E402
from usv_ladds_bridge.wire import FrameReader, max_frame_bytes  # noqa: E402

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


# 端到端：平台客户端走完一个 3 秒的场景，同时从中继端口收帧；应收到 hello 和 0411、0141、0211 三类报文。
def test_relay_delivers_ownship_targets_and_route():
    server = FakeCcsServer((Scenario(minutes=0.05),), port=0, speedup=20.0, origin=(30.5, 114.4), relay_port=0,
                           handshake=True)
    relay = socket.create_connection(("127.0.0.1", server.relay_port), timeout=5.0)
    serving = threading.Thread(target=server.serve, kwargs=dict(ready_timeout=5.0), daemon=True)
    serving.start()

    def user_program():
        with socket.create_connection(("127.0.0.1", server.port), timeout=5.0) as client:
            client.sendall(p.encode_ready())
            buffer = b""
            while True:
                chunk = client.recv(65536)
                if not chunk:
                    return
                lines, buffer = p.split_lines(buffer + chunk)
                if any(line.startswith("@WTREQ") for line in lines):
                    client.sendall(p.encode_collision_types([(1, "cross"), (2, "headon")]))

    platform = threading.Thread(target=user_program, daemon=True)
    platform.start()
    reader, frames = FrameReader(max_frame_bytes(1_048_576)), []
    relay.settimeout(0.5)
    deadline = time.monotonic() + 8.0
    while time.monotonic() < deadline:
        try:
            data = relay.recv(65536)
        except socket.timeout:
            if not serving.is_alive():
                break
            continue
        if not data:
            break
        frames += reader.feed(data)
    relay.close()
    serving.join(5.0)
    assert frames[0]["type"] == "hello"
    topics = [f["topic"] for f in frames if f["type"] == "rx"]
    assert {"0411", "0141", "0211"} <= set(topics)
    assert topics.count("0211") == 1 and topics.count("0411") >= 4
