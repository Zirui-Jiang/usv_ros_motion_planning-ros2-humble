import os
import queue
import socket
import struct
import threading
import time

import pytest

from usv_ladds_bridge.ladds_client import LaDDSError, ReceivedPacket
from usv_ladds_bridge.relay import RelayServer
from usv_ladds_bridge.tcp_client import TcpRelayClient
from usv_ladds_bridge.wire import FrameReader, WireProtocolError, encode_frame


class FakeDDS:
    """DDS boundary fake; this does not exercise the vendor SDK or network."""

    version = "FakeDDS 1.0"

    def __init__(self):
        self.incoming = queue.Queue()
        self.sent = []
        self.send_error = None
        self.start_calls = 0
        self.closed = False
        self.dropped_messages = 0

    def start(self):
        self.start_calls += 1

    def send(self, payload, topic=None):
        if self.send_error is not None:
            raise self.send_error
        self.sent.append(payload if topic is None else (topic, payload))

    def receive(self):
        try:
            return self.incoming.get_nowait()
        except queue.Empty:
            return None

    def close(self):
        self.closed = True


@pytest.fixture
def relay_pair():
    dds = FakeDDS()
    server = RelayServer(
        dds, listen_host="127.0.0.1", port=0, max_payload_bytes=1024,
        io_timeout=0.02,
    )
    server.start()
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    client = TcpRelayClient(
        "127.0.0.1", port=server.address[1], timeout=0.5,
        max_payload_bytes=1024,
    )
    client.start()
    try:
        yield dds, server, client
    finally:
        client.close()
        server.close()
        thread.join(timeout=1)


def _receive_until(client, timeout=0.5):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        packet = client.receive()
        if packet is not None:
            return packet
        time.sleep(0.005)
    return None


def test_tcp_relay_keeps_stop_topic_separate_from_route(relay_pair):
    dds, _, client = relay_pair
    for topic in ('0211', '0331'):
        dds.incoming.put(ReceivedPacket(1, topic, b'{}', 1000, 1001))
        received = _receive_until(client)
        assert received.topic == topic
        assert received.payload == b'{}'


def test_tcp_relay_keeps_berth_topic_separate_from_route(relay_pair):
    dds, _, client = relay_pair
    dds.incoming.put(ReceivedPacket(1, '0212', b'{"travelId":53}', 1000, 1001))
    received = _receive_until(client)
    assert received.topic == '0212'
    assert received.payload == b'{"travelId":53}'


def test_tcp_relay_forwards_selected_publish_topic(relay_pair):
    dds, _, client = relay_pair

    client.send(b'0411-json', topic='0411')

    assert dds.sent == [('0411', b'0411-json')]


def test_tcp_relay_forwards_obstacle_publish_topic(relay_pair):
    dds, _, client = relay_pair

    client.send(b'0141-json', topic='0141')

    assert dds.sent == [('0141', b'0141-json')]


def test_client_keeps_rx_coalesced_in_same_tcp_read_as_hello():
    listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    listener.bind(("127.0.0.1", 0))
    listener.listen(1)
    frames = encode_frame({"type": "hello", "version": "coalesced"}, 64)
    frames += encode_frame(
        {
            "type": "rx", "domain_id": 1, "topic": "0211",
            "payload": b"\x00\xff", "src": 7, "dst": 8,
        },
        64,
    )

    def serve_once():
        connection, _ = listener.accept()
        try:
            connection.sendall(frames)
            time.sleep(0.05)
        finally:
            connection.close()

    thread = threading.Thread(target=serve_once, daemon=True)
    thread.start()
    client = TcpRelayClient("127.0.0.1", listener.getsockname()[1], timeout=0.5)
    try:
        client.start()
        assert client.receive() == ReceivedPacket(1, "0211", b"\x00\xff", 7, 8)
    finally:
        client.close()
        listener.close()
        thread.join(timeout=1)


def test_frame_reader_keeps_partial_binary_frame_until_complete():
    frame = encode_frame({"type": "send", "payload": b"\x00\xff\x80data"}, 64)
    reader = FrameReader(512)

    assert reader.feed(frame[:2]) == []
    assert reader.feed(frame[2:9]) == []
    assert reader.feed(frame[9:]) == [
        {"type": "send", "payload": b"\x00\xff\x80data"}
    ]


def test_frame_reader_rejects_announced_frame_larger_than_limit():
    reader = FrameReader(32)

    with pytest.raises(WireProtocolError, match="frame.*32"):
        reader.feed(struct.pack("!I", 33))


def test_connection_failure_uses_same_observable_ladds_error_contract():
    unused = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    unused.bind(("127.0.0.1", 0))
    port = unused.getsockname()[1]
    unused.close()

    client = TcpRelayClient("127.0.0.1", port=port, timeout=0.1)
    with pytest.raises(LaDDSError, match="connect"):
        client.start()


def test_loopback_relay_preserves_bidirectional_binary_payload_and_metadata(relay_pair):
    dds, _server, client = relay_pair
    from_ros = b"\x00\xff\x80ros-to-dds"
    from_dds = b"\x00\xfe\x81dds-to-ros"

    dds.incoming.put(ReceivedPacket(1, "0211", from_dds, 41, 52))
    client.send(from_ros)
    packet = _receive_until(client)

    assert dds.sent == [from_ros]
    assert packet == ReceivedPacket(1, "0211", from_dds, 41, 52)
    assert client.version == "FakeDDS 1.0"


def test_sdk_send_failure_is_returned_to_requesting_client(relay_pair):
    dds, _server, client = relay_pair
    dds.send_error = LaDDSError("SDK SendEx returned 0")

    with pytest.raises(LaDDSError, match="SDK SendEx returned 0"):
        client.send(b"command")

    assert dds.sent == []


def test_second_client_gets_busy_error_and_first_client_still_works(relay_pair):
    dds, server, first = relay_pair
    second = TcpRelayClient("127.0.0.1", server.address[1], timeout=0.5)
    try:
        with pytest.raises(LaDDSError, match="relay busy.*already connected"):
            second.start()
        first.send(b"original client remains connected")
        assert dds.sent == [b"original client remains connected"]
    finally:
        second.close()


def test_duplicate_listener_is_rejected_before_starting_another_dds(relay_pair):
    _dds, server, first = relay_pair
    other_dds = FakeDDS()
    duplicate = RelayServer(other_dds, "127.0.0.1", server.address[1])
    try:
        with pytest.raises(OSError):
            duplicate.start()
        assert other_dds.start_calls == 0
        first.send(b"original listener remains usable")
    finally:
        duplicate.close()


def test_sdk_start_failure_releases_listener():
    class FailingDDS(FakeDDS):
        def start(self):
            raise LaDDSError("SDK unavailable")

    probe = socket.socket()
    probe.bind(("127.0.0.1", 0))
    port = probe.getsockname()[1]
    probe.close()
    dds = FailingDDS()
    server = RelayServer(dds, "127.0.0.1", port)
    with pytest.raises(LaDDSError, match="SDK unavailable"):
        server.start()
    assert dds.closed is True
    replacement = RelayServer(FakeDDS(), "127.0.0.1", port)
    try:
        replacement.start()
    finally:
        replacement.close()


def test_send_ack_wait_is_bounded_when_sdk_call_stalls():
    class SlowDDS(FakeDDS):
        def send(self, payload):
            time.sleep(0.2)
            super().send(payload)

    dds = SlowDDS()
    server = RelayServer(dds, "127.0.0.1", 0, io_timeout=0.01)
    server.start()
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    client = TcpRelayClient("127.0.0.1", server.address[1], timeout=0.05)
    client.start()
    started = time.monotonic()
    try:
        with pytest.raises(LaDDSError, match="timed out"):
            client.send(b"command")
        assert time.monotonic() - started < 0.15
    finally:
        client.close()
        server.close()
        thread.join(timeout=1)


def test_server_keeps_dds_alive_and_accepts_a_new_client_after_disconnect(relay_pair):
    dds, server, first = relay_pair
    first.close()
    second = TcpRelayClient("127.0.0.1", server.address[1], timeout=0.5)
    try:
        second.start()
        second.send(b"after reconnect")
    finally:
        second.close()

    assert dds.start_calls == 1
    assert dds.closed is False
    assert dds.sent == [b"after reconnect"]


def test_client_observes_server_disconnect_instead_of_reporting_send_success(relay_pair):
    _dds, server, client = relay_pair
    server.close()

    deadline = time.monotonic() + 0.5
    while time.monotonic() < deadline:
        try:
            client.send(b"must fail")
        except LaDDSError:
            break
        time.sleep(0.005)
    else:
        pytest.fail("client continued reporting success after relay closed")


def test_receive_raises_after_queue_is_drained_when_relay_disconnects(relay_pair):
    _dds, server, client = relay_pair
    server.close()

    deadline = time.monotonic() + 0.5
    while time.monotonic() < deadline:
        try:
            client.receive()
        except LaDDSError as exc:
            assert "closed" in str(exc) or "connection" in str(exc)
            break
        time.sleep(0.005)
    else:
        pytest.fail("receive() hid the relay disconnect")


def test_client_rejects_payload_above_configured_limit(relay_pair):
    _dds, server, current = relay_pair
    current.close()
    limited = TcpRelayClient(
        "127.0.0.1", server.address[1], timeout=0.5, max_payload_bytes=3
    )
    try:
        limited.start()
        with pytest.raises(LaDDSError, match="3 byte limit"):
            limited.send(b"four")
    finally:
        limited.close()


def test_full_receive_queue_drops_new_packet_like_native_client(relay_pair):
    dds, server, current = relay_pair
    current.close()
    limited = TcpRelayClient(
        "127.0.0.1", server.address[1], timeout=0.5,
        max_payload_bytes=1024, queue_depth=2,
    )
    limited.start()
    try:
        for value in range(3):
            dds.incoming.put(ReceivedPacket(1, "0211", bytes([value]), 0, 0))
        deadline = time.monotonic() + 0.5
        while time.monotonic() < deadline and limited.dropped_messages == 0:
            time.sleep(0.005)

        assert limited.dropped_messages == 1
        assert limited.receive().payload == b"\x00"
        assert limited.receive().payload == b"\x01"
    finally:
        limited.close()


def test_send_failure_on_reset_peer_does_not_stop_server_or_close_dds():
    class GatedDDS(FakeDDS):
        def __init__(self):
            super().__init__()
            self.packet = None
            self.delivery_started = threading.Event()
            self.allow_delivery = threading.Event()

        def receive(self):
            if self.packet is None:
                return super().receive()
            packet, self.packet = self.packet, None
            self.delivery_started.set()
            self.allow_delivery.wait(timeout=0.5)
            return packet

    dds = GatedDDS()
    server = RelayServer(dds, "127.0.0.1", 0, io_timeout=0.01)
    server.start()
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    reset_peer = None
    replacement = None
    try:
        reset_peer = socket.create_connection(server.address, timeout=0.5)
        reset_peer.recv(4096)  # hello
        dds.packet = ReceivedPacket(1, "0211", b"pending", 1, 2)
        assert dds.delivery_started.wait(timeout=0.5)
        linger_format = "hh" if os.name == "nt" else "ii"
        reset_peer.setsockopt(
            socket.SOL_SOCKET, socket.SO_LINGER,
            struct.pack(linger_format, 1, 0),
        )
        reset_peer.close()
        reset_peer = None
        time.sleep(0.02)
        dds.allow_delivery.set()

        replacement = TcpRelayClient(
            "127.0.0.1", server.address[1], timeout=0.5
        )
        replacement.start()
        replacement.send(b"still alive")
        assert dds.sent == [b"still alive"]
        assert dds.closed is False
    finally:
        dds.allow_delivery.set()
        if reset_peer is not None:
            reset_peer.close()
        if replacement is not None:
            replacement.close()
        server.close()
        thread.join(timeout=1)


# 中继在 hello 中报告启动时登记的发送主题，ROS 侧据此自检 0054 是否可发。
def test_hello_reports_registered_send_topics_for_thrust_self_check():
    dds = FakeDDS()
    dds.send_topics = ("0052", "0051", "0053", "0054")
    server = RelayServer(
        dds, listen_host="127.0.0.1", port=0, max_payload_bytes=1024, io_timeout=0.02,
    )
    server.start()
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    client = TcpRelayClient(
        "127.0.0.1", port=server.address[1], timeout=0.5, max_payload_bytes=1024,
    )
    try:
        client.start()
        assert client.send_topics == ("0052", "0051", "0053", "0054")
        client.send(b'{"mode":0}', topic="0054")
        assert dds.sent == [("0054", b'{"mode":0}')]
    finally:
        client.close()
        server.close()
        thread.join(timeout=1)


# 旧版中继的 hello 不带主题列表，客户端记为未知而不是空列表。
def test_older_relay_hello_without_topics_is_unknown(relay_pair):
    _, _, client = relay_pair
    assert client.send_topics is None


# 逐包日志：高频主题只记第一包；其余每包一行（主题、长度、是否入队、压掉空白的报文开头），窗口和文件各一份。
def test_packet_log_skips_quiet_topics_and_records_drops(tmp_path):
    import io
    from usv_ladds_bridge.relay import PacketLog

    stream = io.StringIO()
    path = tmp_path / "relay_packets.log"
    log = PacketLog(("0411", "0141"), str(path), stream=stream, preview=40)
    log.observe(ReceivedPacket(1, "0411", b'{"latitude": 1}', 0, 0), True)
    log.observe(ReceivedPacket(1, "0411", b'{"latitude": 2}', 0, 0), True)
    log.observe(ReceivedPacket(1, "0254", b'{\n    "content": {\n        "travelId": 5\n    }\n}', 3, 4),
                True)
    log.observe(ReceivedPacket(1, "0211", b"\xff\xfe", 0, 0), False)
    log.close()

    lines = stream.getvalue().splitlines()
    assert len(lines) == 3
    assert lines[0].startswith("[中继 ")
    assert lines[0].endswith('收到 0411 第一包（数据域 1，15 字节，信源 0，信宿 0），已排队转给 WSL：'
                             '{"latitude": 1}；之后不逐包记，汇总时显示最近一包')
    assert "收到 0254（数据域 1，48 字节，信源 3，信宿 4），已排队转给 WSL：" in lines[1]
    assert lines[1].endswith('{ "content": { "travelId": 5 } }')
    assert "收到 0211" in lines[2] and "中继接收队列已满，丢弃" in lines[2]
    assert path.read_text(encoding="utf-8").splitlines() == lines


# 发出的包：成功的高频主题只计数，其余每包一行；失败的一律记；周期汇总列出各主题收发包数和丢包，
# 再附高频主题这段时间收到和发出的最近一包，取完清零。
def test_packet_log_records_sends_and_periodic_summary():
    import io
    from usv_ladds_bridge.relay import PacketLog

    stream = io.StringIO()
    log = PacketLog(("0411", "0051"), stream=stream, preview=40)
    log.observe(ReceivedPacket(1, "0411", b"{}", 0, 0), True)
    log.observe(ReceivedPacket(1, "0411", b'{"latitude": 3632749.14}', 0, 0), False)
    log.observe(ReceivedPacket(1, "0211", b'{"travelId":3}', 0, 0), True)
    log.sent("0051", b'{"state":1}')
    log.sent("0053", b'{"travelId":3,"taskIndex":1}')
    log.sent("0052", b'{"travelId":3}', "SDK SendEx returned 0")
    log.summary(30.0, connected=True)
    log.summary(30.0, connected=False)

    lines = [line.split("] ", 1)[1] for line in stream.getvalue().splitlines()]
    assert lines == [
        "收到 0411 第一包（数据域 1，2 字节，信源 0，信宿 0），已排队转给 WSL：{}；之后不逐包记，汇总时显示最近一包",
        '收到 0211（数据域 1，14 字节，信源 0，信宿 0），已排队转给 WSL：{"travelId":3}',
        '发出 0053（28 字节）：{"travelId":3,"taskIndex":1}',
        '发出 0052 失败：SDK SendEx returned 0；报文：{"travelId":3}',
        "近 30 秒：收 0211×1、0411×2；发 0051×1、0053×1；接收队列满丢弃 1 包；WSL 侧 LaDDS 桥已连接",
        '  最近一包 0411（数据域 1，24 字节）：{"latitude": 3632749.14}',
        '  最近发出 0051（11 字节）：{"state":1}',
        "近 30 秒：收 无；发 无；WSL 侧 LaDDS 桥未连接（等它连入）",
    ]


# 中继把桥发来的包交给 SDK 后记一行；没指定主题时记默认发布主题；SDK 失败也记。
def test_relay_logs_forwarded_sends(relay_pair):
    import io
    from usv_ladds_bridge.relay import PacketLog

    dds, server, client = relay_pair
    stream = io.StringIO()
    server._log = PacketLog(stream=stream)
    dds.send_topics = ("0052", "0255")
    client.send(b'{"travelId":7}')
    client.send(b'{"taskIndex":1}', topic="0255")
    dds.send_error = LaDDSError("SDK SendEx returned 0")
    with pytest.raises(LaDDSError):
        client.send(b'{"travelId":8}', topic="0052")

    text = stream.getvalue()
    assert '发出 0052（14 字节）：{"travelId":7}' in text
    assert '发出 0255（15 字节）：{"taskIndex":1}' in text
    assert '发出 0052 失败：SDK SendEx returned 0' in text


# 桥连上、断开各记一行，方便对照收包时中继有没有连着桥。
def test_relay_logs_bridge_connect_and_disconnect():
    import io
    from usv_ladds_bridge.relay import PacketLog

    stream = io.StringIO()
    server = RelayServer(FakeDDS(), listen_host="127.0.0.1", port=0, io_timeout=0.02,
                         log=PacketLog(stream=stream))
    server.start()
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    client = TcpRelayClient("127.0.0.1", server.address[1], timeout=0.5)
    try:
        client.start()
        client.close()
        deadline = time.monotonic() + 1.0
        while "LaDDS 桥已断开" not in stream.getvalue() and time.monotonic() < deadline:
            time.sleep(0.01)
    finally:
        server.close()
        thread.join(timeout=1)

    text = stream.getvalue()
    assert "WSL 侧 LaDDS 桥已连接：127.0.0.1:" in text
    assert "WSL 侧 LaDDS 桥已断开，继续等它重新连入" in text


# 设了汇总周期时，没有桥连着也按周期打汇总行。
def test_relay_prints_periodic_summary_while_waiting_for_bridge():
    import io
    from usv_ladds_bridge.relay import PacketLog

    stream = io.StringIO()
    server = RelayServer(FakeDDS(), listen_host="127.0.0.1", port=0, io_timeout=0.02,
                         log=PacketLog(stream=stream), summary_period=0.05)
    server.start()
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        deadline = time.monotonic() + 1.0
        while "近 0.05 秒" not in stream.getvalue() and time.monotonic() < deadline:
            time.sleep(0.01)
    finally:
        server.close()
        thread.join(timeout=1)

    assert "近 0.05 秒：收 无；发 无；WSL 侧 LaDDS 桥未连接（等它连入）" in stream.getvalue()


def test_relay_packet_log_arguments_default_to_console_and_quiet_high_rate_topics():
    from usv_ladds_bridge.relay import _parser

    parsed = _parser().parse_args(["--library", "LaDDS.dll"])
    assert parsed.packet_log == ""
    assert parsed.quiet_topics == "0411,0141,0051,0053,0234,0237,OSJET"
    assert parsed.summary_period == 30.0


# 主题列表和 0331 都是可选参数；不配时和原来一样。
def test_relay_protocol_topic_arguments():
    from usv_ladds_bridge.config import split_topics
    from usv_ladds_bridge.relay import _parser

    parsed = _parser().parse_args(["--library", "LaDDS.dll"])
    assert parsed.extra_send_topics == "" and parsed.position_hold_receive_topic == ""
    parsed = _parser().parse_args(["--library", "LaDDS.dll", "--position-hold-receive-topic", "0331",
                                   "--extra-send-topics", "0001, OSJET,"])
    assert parsed.position_hold_receive_topic == "0331"
    assert split_topics(parsed.extra_send_topics) == ("0001", "OSJET")


def test_relay_thrust_topic_argument_is_optional():
    from usv_ladds_bridge.relay import _parser

    assert _parser().parse_args(["--library", "LaDDS.dll"]).thrust_send_topic == ""
    parsed = _parser().parse_args(["--library", "LaDDS.dll", "--thrust-send-topic", "0054"])
    assert parsed.thrust_send_topic == "0054"
