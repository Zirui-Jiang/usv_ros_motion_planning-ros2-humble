# 用脚本化的用户程序走一遍假平台的协议流程：握手、场景初始化、回 COLTYP、每秒动态、舵令车钟令回执、场景结束。
import socket
import threading

from usv_ccs_bridge import protocol as p
from usv_ccs_bridge.fake_server import FakeCcsServer, Scenario


def test_protocol_flow_against_the_fake_platform(tmp_path):
    scenario = Scenario(minutes=0.1)
    # 每个仿真秒 50 毫秒：够客户端在下一包动态前回舵令和车钟令。
    server = FakeCcsServer((scenario,), port=0, speedup=20.0, log_path=tmp_path / "track.csv")
    thread = threading.Thread(target=server.serve, kwargs=dict(ready_timeout=5.0), daemon=True)
    thread.start()
    received = []
    with socket.create_connection(("127.0.0.1", server.port), timeout=5.0) as client:
        client.sendall(p.encode_ready())
        buffer, route = b"", p.RouteAssembler()
        while True:
            chunk = client.recv(65536)
            if not chunk:
                break
            lines, buffer = p.split_lines(buffer + chunk)
            for line in lines:
                message = p.decode(line)
                received.append(message)
                if isinstance(message, p.RouteChunk):
                    route.add(message)
                elif isinstance(message, p.WaitRequest):
                    client.sendall(p.encode_collision_types([(1, "cross"), (2, "headon")]))
                elif isinstance(message, p.OwnShipData):
                    # 最后一包动态之后平台随即结束场景并断开，这时的命令可能发不出去。
                    try:
                        client.sendall(p.encode_rudder(10, 10) + p.encode_telegraph(57, 57))
                    except OSError:
                        pass
    thread.join(5.0)
    kinds = [type(m).__name__ for m in received]
    assert kinds[0] == "Reply" and received[0].kind == "READY" and received[0].ok
    assert [k for k in kinds if k in ("ScenarioInfo", "OwnShipInit", "OwnShipChar", "SpeedTable")] == \
        ["ScenarioInfo", "OwnShipInit", "OwnShipChar", "SpeedTable"]
    assert len(route.waypoints()) == len(scenario.route)
    events = [m for m in received if isinstance(m, p.SceneEvent)]
    assert [e.kind for e in events] == ["BGNSC", "ENDSC"]
    replies = {m.kind: m.ok for m in received if isinstance(m, p.Reply)}
    assert replies == {"READY": True, "COLTYP": True, "OSRUD": True, "OSVTEL": True}
    own = [m for m in received if isinstance(m, p.OwnShipData)]
    targets = [m for m in received if isinstance(m, p.TargetData)]
    assert len(own) == 6 and len(targets) == 12
    # 右舵 10 度起作用后船向右转（艏向从 90 度增大）。
    assert own[-1].heading > 90.0
    assert (tmp_path / "track.csv").read_text(encoding="utf-8").count("\n") == 7
