# 假平台：第一条 OSJET 开始场景，四类报文按文档的 content.key 形式收，不合格的只记不用。
import json
from pathlib import Path
import sys
import threading
import time

# usv_ladds_bridge 的源码根不在仓库根 conftest 的列表里，这里按 test_fake_backend 的方式加入。
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "usv_ladds_bridge"))

from usv_ccs_bridge import protocol as p  # noqa: E402
from usv_ccs_bridge.fake_server import FakeCcsServer, Scenario  # noqa: E402


def send(server, message):
    server.backend.send(json.dumps({"head": {}, "content": {"key": message.key}}).encode(), topic=message.topic)


# 航线 0211 先下发，第一条 OSJET 之前船不动，之后跑完场景时长。
def test_first_jet_order_starts_the_scenario(tmp_path):
    server = FakeCcsServer((Scenario(minutes=0.1),), relay_port=0, speedup=20.0, log_path=tmp_path / "track.csv")
    thread = threading.Thread(target=server.serve, daemon=True)
    thread.start()
    time.sleep(0.3)
    assert server.second == 0
    send(server, p.encode_collision_types([(1, "cross"), (2, "headon")]))
    send(server, p.encode_behavior("CA"))
    # 8 个字段、报文左正右负：左方位角写左 30 度，后面的右方位角写右 10 度并覆盖它；船模用主机转速（油门）栏，
    # 动力栏只校验。
    send(server, p.Message("OSJET", "57,100,30.0,0,57,100,-10.0,0"))
    thread.join(5.0)
    assert not thread.is_alive()
    assert [topic for topic, _ in server.received] == ["COLTYP", "OSBHV", "OSJET"] and server.rejected == []
    assert server.jet_orders == (57, 10.0, 57, 10.0)
    topics = []
    while (packet := server.backend.receive()) is not None:
        topics.append(packet.topic)
    assert topics[:3] == ["0411", "0141", "0211"] and topics.count("0211") == 1
    assert topics.count("0411") >= 7 and topics.count("0141") >= 7
    assert [text for _, text in server.reports] == ["$OSBHV,CA"]
    # 场景从第一条 OSJET 起跑满 6 个仿真秒，方位角右 10 度使船右转。
    rows = (tmp_path / "track.csv").read_text(encoding="utf-8").splitlines()
    assert len(rows) == 7 and float(rows[-1].split(",")[4]) > 90.0


# 同平台：主机转速栏发油门绝对值，翻斗 -100 为倒车，船模按带符号的油门出力；负的主机转速拒收。
def test_bucket_reverses_a_jet():
    server = FakeCcsServer((Scenario(minutes=0.1),), relay_port=0)
    try:
        send(server, p.encode_jet(83, 0.0, -83, 0.0))
        assert server.jet_orders == (83, 0.0, -83, 0.0)
        send(server, p.Message("OSJET", "-20,100,0.0,0,20,100,0.0,0"))
        assert server.jet_orders == (83, 0.0, -83, 0.0) and len(server.rejected) == 1
    finally:
        server.close()


# 不合格的报文：带 CR LF（1103 版的写法）、带 $ 名称、不是 content.key 形式的都不算数；0052 等任务回报不归平台。
def test_only_the_document_form_is_accepted():
    server = FakeCcsServer((Scenario(minutes=0.1),), relay_port=0)
    try:
        send(server, p.Message("OSBHV", "CA\r\n"))
        send(server, p.Message("OSBHV", "$OSBHV,CA"))
        send(server, p.Message("OSCA", "1,2"))
        server.backend.send(b'{"content":{}}', topic="OSJET")
        server.backend.send(b'{"content":{"travelId":1,"taskFinish":1}}', topic="0052")
        assert len(server.rejected) == 4 and not server.controlled.is_set() and server.reports == []
    finally:
        server.close()
