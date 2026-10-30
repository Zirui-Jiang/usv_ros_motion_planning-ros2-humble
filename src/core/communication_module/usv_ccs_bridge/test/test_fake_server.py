# 用脚本化的用户程序走一遍假平台的协议流程。握手时：场景初始化、回 COLTYP、每秒动态、$OSJET 回执、场景结束；
# 不握手时（握手归其他系统）：用户程序只收到回执，第一条 $OSJET 开始场景。
import socket
import threading
import time

from usv_ccs_bridge import protocol as p
from usv_ccs_bridge.fake_server import FakeBackend, FakeCcsServer, Scenario


def test_protocol_flow_against_the_fake_platform(tmp_path):
    scenario = Scenario(minutes=0.1)
    # 每个仿真秒 50 毫秒：够客户端在下一包动态前回 $OSJET。
    server = FakeCcsServer((scenario,), port=0, speedup=20.0, log_path=tmp_path / "track.csv", handshake=True)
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
                        client.sendall(p.encode_jet(57, -10.0, 57, -10.0))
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
    assert replies == {"READY": True, "COLTYP": True, "OSJET": True}
    own = [m for m in received if isinstance(m, p.OwnShipData)]
    targets = [m for m in received if isinstance(m, p.TargetData)]
    assert len(own) == 6 and len(targets) == 12
    # 方位角 -10（左正右负，即右 10 度）起作用后船向右转（艏向从 90 度增大）。
    assert own[-1].heading > 90.0
    assert (tmp_path / "track.csv").read_text(encoding="utf-8").count("\n") == 7


# 握手归其他系统：不发 $READY，平台只回执；航线 0211 先下发，第一条 $OSJET 之前船不动，之后跑完场景时长再断开。
def test_flow_without_handshake(tmp_path):
    scenario = Scenario(minutes=0.1)
    server = FakeCcsServer((scenario,), port=0, speedup=20.0, log_path=tmp_path / "track.csv")
    server.backend = FakeBackend()
    thread = threading.Thread(target=server.serve, daemon=True)
    thread.start()
    received = []
    with socket.create_connection(("127.0.0.1", server.port), timeout=5.0) as client:
        time.sleep(0.3)
        assert server.second == 0
        # 8 个字段、报文左正右负：左方位角写左 30 度，后面的右方位角写右 10 度并覆盖它；船模用主机转速（油门）栏，
        # 动力栏只校验。
        client.sendall(p.encode_collision_types([(1, "cross"), (2, "headon")]) + p.encode_behavior("CA")
                       + b"$OSJET,57,100,30.0,0,57,100,-10.0,0\r\n")
        buffer = b""
        while True:
            chunk = client.recv(65536)
            if not chunk:
                break
            lines, buffer = p.split_lines(buffer + chunk)
            received += [p.decode(line) for line in lines]
    thread.join(5.0)
    assert [(m.kind, m.ok) for m in received] == [("COLTYP", True), ("OSBHV", True), ("OSJET", True)]
    assert server.jet_orders == (57, 10.0, 57, 10.0)
    topics = []
    while (packet := server.backend.receive()) is not None:
        topics.append(packet.topic)
    assert topics[:3] == ["0411", "0141", "0211"] and topics.count("0211") == 1
    assert topics.count("0411") >= 7 and topics.count("0141") >= 7
    assert [text for _, text in server.reports] == ["$OSBHV,CA"]
    # 场景从第一条 $OSJET 起跑满 6 个仿真秒，方位角右 10 度使船右转。
    rows = (tmp_path / "track.csv").read_text(encoding="utf-8").splitlines()
    assert len(rows) == 7 and float(rows[-1].split(",")[4]) > 90.0


# 同平台：主机转速栏发油门绝对值，翻斗 -100 为倒车，船模按带符号的油门出力；负的主机转速拒收。
def test_bucket_reverses_a_jet():
    server = FakeCcsServer((Scenario(minutes=0.1),), port=0)
    server._send = lambda text: None
    server._handle(p.encode_jet(83, 0.0, -83, 0.0).decode().strip())
    assert server.jet_orders == (83, 0.0, -83, 0.0)
    server._handle("$OSJET,-20,100,0.0,0,20,100,0.0,0")
    assert server.jet_orders == (83, 0.0, -83, 0.0)
