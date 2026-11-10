"""Windows-side LaDDS to TCP relay."""

from __future__ import annotations

import argparse
from collections import Counter
from datetime import datetime
import select
import socket
import sys
import threading
import time
from typing import Iterable, Optional

from .config import split_topics
from .ladds_client import LaDDSClient, LaDDSError
from .wire import FrameReader, WireProtocolError, encode_frame, max_frame_bytes


# 每秒都有的主题，不逐包记：收到的本船、目标，发出的模块状态和按协议每秒上报的报文（CCS 的油门指令 OSJET 也是）。
QUIET_TOPICS = ("0411", "0141", "0051", "0053", "0234", "0237", "OSJET")


# 中继逐包日志：收到、发出的每包记一行时间、主题、长度、去向和报文开头，同时写到窗口和可选的日志文件，
# 用来判断报文有没有到中继、有没有发出去；高频主题（QUIET_TOPICS）只记收到的第一包，之后每次周期汇总
# 附上这段时间收到和发出的最近一包原文；桥连上、断开各记一行；所有主题按周期汇总收发包数。
class PacketLog:
    """Thread-safe per-packet relay log; called from the SDK callback thread."""

    def __init__(self, quiet_topics: Iterable[str] = QUIET_TOPICS, path: str = "",
                 stream=None, preview: int = 400) -> None:
        self._quiet = frozenset(quiet_topics)
        self._stream = sys.stdout if stream is None else stream
        self._file = open(path, "a", encoding="utf-8") if path else None
        self._preview = preview
        self._lock = threading.Lock()
        self._received: Counter = Counter()
        self._sent: Counter = Counter()
        self._dropped = 0
        # 已记过第一包的高频主题；高频主题这段时间收到、发出的最近一包，汇总时显示。
        self._seen = set()
        self._latest = {}
        self._latest_sent = {}

    def observe(self, packet, queued: bool) -> None:
        first = False
        with self._lock:
            self._received[packet.topic] += 1
            self._dropped += 0 if queued else 1
            if packet.topic in self._quiet:
                self._latest[packet.topic] = packet
                first = packet.topic not in self._seen
                self._seen.add(packet.topic)
        if packet.topic in self._quiet and not first:
            return
        state = "已排队转给 WSL" if queued else "中继接收队列已满，丢弃"
        what = f"{packet.topic} 第一包" if first else packet.topic
        later = "；之后不逐包记，汇总时显示最近一包" if first else ""
        self.note(f"收到 {what}（数据域 {packet.domain_id}，{len(packet.payload)} 字节，"
                  f"信源 {packet.src}，信宿 {packet.dst}），{state}：{self._text(packet.payload)}{later}")

    # WSL 侧要发的包：成功的高频主题只计数，失败的一律记。
    def sent(self, topic: str, payload: bytes, error: Optional[str] = None) -> None:
        if error is None:
            with self._lock:
                self._sent[topic] += 1
                if topic in self._quiet:
                    self._latest_sent[topic] = payload
            if topic not in self._quiet:
                self.note(f"发出 {topic}（{len(payload)} 字节）：{self._text(payload)}")
            return
        self.note(f"发出 {topic} 失败：{error}；报文：{self._text(payload)}")

    # 周期汇总：一行这段时间各主题收发包数和桥是否连着，再每个高频主题一行最近一包的原文；取完清零。
    def summary(self, period: float, connected: bool) -> None:
        with self._lock:
            received, sent, dropped = self._received, self._sent, self._dropped
            self._received, self._sent, self._dropped = Counter(), Counter(), 0
            latest, self._latest = self._latest, {}
            latest_sent, self._latest_sent = self._latest_sent, {}

        def counts(counter: Counter) -> str:
            return "、".join(f"{topic}×{counter[topic]}" for topic in sorted(counter)) or "无"

        bridge = "WSL 侧 LaDDS 桥已连接" if connected else "WSL 侧 LaDDS 桥未连接（等它连入）"
        lost = f"；接收队列满丢弃 {dropped} 包" if dropped else ""
        self.note(f"近 {period:g} 秒：收 {counts(received)}；发 {counts(sent)}{lost}；{bridge}")
        for topic in sorted(latest):
            packet = latest[topic]
            self.note(f"  最近一包 {topic}（数据域 {packet.domain_id}，{len(packet.payload)} 字节）："
                      f"{self._text(packet.payload)}")
        for topic in sorted(latest_sent):
            self.note(f"  最近发出 {topic}（{len(latest_sent[topic])} 字节）：{self._text(latest_sent[topic])}")

    def _text(self, payload: bytes) -> str:
        text = payload[: self._preview * 4].decode("utf-8", errors="replace")
        return " ".join(text.split())[: self._preview]

    def note(self, text: str) -> None:
        moment = datetime.now()
        line = f"[中继 {moment:%Y-%m-%d %H:%M:%S}.{moment.microsecond // 1000:03d}] {text}\n"
        with self._lock:
            for target in (self._stream, self._file):
                if target is None:
                    continue
                try:
                    target.write(line)
                    target.flush()
                except (OSError, ValueError):
                    pass

    def close(self) -> None:
        with self._lock:
            if self._file is not None:
                self._file.close()
                self._file = None


class RelayServer:
    """Serve one TCP client at a time while keeping one LaDDS handle alive."""

    def __init__(
        self,
        dds_client,
        listen_host: str = "127.0.0.1",
        port: int = 17880,
        max_payload_bytes: int = 1_048_576,
        queue_depth: int = 100,
        io_timeout: float = 0.1,
        log: Optional[PacketLog] = None,
        summary_period: float = 0.0,
    ) -> None:
        if not isinstance(listen_host, str) or not listen_host:
            raise ValueError("listen_host must be a non-empty string")
        if isinstance(port, bool) or not isinstance(port, int) or not 0 <= port <= 65535:
            raise ValueError("port must be in [0, 65535]")
        if max_payload_bytes < 1 or queue_depth < 1 or io_timeout <= 0:
            raise ValueError("relay limits and io_timeout must be positive")
        if summary_period < 0:
            raise ValueError("summary_period must not be negative")
        # 收发汇总周期（秒），0 不汇总；需要 log。
        self._summary_period = float(summary_period)
        self._summary_due = time.monotonic() + self._summary_period
        self._dds = dds_client
        self._listen_host = listen_host
        self._port = port
        self._max_payload_bytes = max_payload_bytes
        self._queue_depth = queue_depth
        self._io_timeout = io_timeout
        self._log = log
        self._listener: Optional[socket.socket] = None
        self._connection: Optional[socket.socket] = None
        self._stop = threading.Event()
        self._started = False
        self._address = (listen_host, port)

    @property
    def address(self):
        return self._address

    def start(self) -> None:
        if self._started:
            return
        listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            # Windows SO_REUSEADDR permits a second listener on the same port.
            # Reserve it exclusively before opening another DDS handle.
            address_option = getattr(socket, "SO_EXCLUSIVEADDRUSE", socket.SO_REUSEADDR)
            listener.setsockopt(socket.SOL_SOCKET, address_option, 1)
            listener.bind((self._listen_host, self._port))
            listener.listen(1)
            listener.settimeout(self._io_timeout)
        except Exception:
            listener.close()
            self._dds.close()
            raise
        try:
            self._dds.start()
        except Exception:
            listener.close()
            self._dds.close()
            raise
        self._listener = listener
        self._address = listener.getsockname()
        self._started = True

    def serve_forever(self) -> None:
        if not self._started:
            self.start()
        try:
            while not self._stop.is_set():
                self._maybe_summary()
                try:
                    connection, peer = self._listener.accept()
                except socket.timeout:
                    continue
                except OSError:
                    break
                self._connection = connection
                self._note(f"WSL 侧 LaDDS 桥已连接：{peer[0]}:{peer[1]}")
                try:
                    self._serve_client(connection)
                except (OSError, ConnectionError, WireProtocolError) as exc:
                    self._note(f"与 WSL 侧 LaDDS 桥的连接出错：{exc}")
                    if self._stop.is_set():
                        break
                finally:
                    self._connection = None
                    connection.close()
                    self._note("WSL 侧 LaDDS 桥已断开，继续等它重新连入")
        finally:
            self.close()

    def _maybe_summary(self) -> None:
        if self._log is None or self._summary_period <= 0:
            return
        now = time.monotonic()
        if now < self._summary_due:
            return
        self._summary_due = now + self._summary_period
        self._log.summary(self._summary_period, self._connection is not None)

    def close(self) -> None:
        self._stop.set()
        connection, self._connection = self._connection, None
        if connection is not None:
            try:
                connection.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            connection.close()
        listener, self._listener = self._listener, None
        if listener is not None:
            listener.close()
        if self._started:
            self._started = False
            self._dds.close()

    def _serve_client(self, connection: socket.socket) -> None:
        connection.settimeout(self._io_timeout)
        reader = FrameReader(max_frame_bytes(self._max_payload_bytes))
        hello = {"type": "hello", "version": self._dds.version or ""}
        # Let the ROS side verify its send topics were registered at SDK start.
        send_topics = getattr(self._dds, "send_topics", None)
        if send_topics is not None:
            hello["send_topics"] = list(send_topics)
        self._send_frame(connection, hello)
        while not self._stop.is_set():
            self._maybe_summary()
            for _ in range(self._queue_depth):
                packet = self._dds.receive()
                if packet is None:
                    break
                self._send_frame(
                    connection,
                    {
                        "type": "rx",
                        "domain_id": packet.domain_id,
                        "topic": packet.topic,
                        "payload": packet.payload,
                        "src": packet.src,
                        "dst": packet.dst,
                    },
                )
            try:
                data = connection.recv(65536)
            except socket.timeout:
                self._reject_extra_client()
                continue
            except OSError:
                return
            if not data:
                return
            try:
                messages = reader.feed(data)
            except WireProtocolError as exc:
                self._send_error(connection, None, str(exc))
                return
            for message in messages:
                if not self._handle_message(connection, message):
                    return
            self._reject_extra_client()

    def _reject_extra_client(self) -> None:
        """Explain single-client ownership instead of leaving a peer in backlog."""
        listener = self._listener
        if listener is None or self._stop.is_set():
            return
        try:
            ready, _, _ = select.select([listener], [], [], 0)
            if not ready:
                return
            extra, peer = listener.accept()
        except (OSError, ValueError):
            return  # The listener may have been closed by shutdown.
        self._note(f"又有一个 LaDDS 桥从 {peer[0]}:{peer[1]} 连入，已拒绝：中继同时只服务一个桥")
        with extra:
            extra.settimeout(self._io_timeout)
            try:
                self._send_error(
                    extra, None,
                    "relay busy: another ROS bridge is already connected "
                    "(中继忙：已有一个 LaDDS 桥连着这个中继，先停掉它再启动新的)",
                )
            except OSError:
                pass  # A rejected peer must not interrupt the active client.

    def _handle_message(self, connection: socket.socket, message: dict) -> bool:
        request_id = message.get("id")
        if message.get("type") != "send" or not isinstance(request_id, int):
            self._send_error(connection, request_id, "expected send with integer id")
            return False
        payload = message.get("payload")
        if not isinstance(payload, bytes) or len(payload) > self._max_payload_bytes:
            self._send_error(connection, request_id, "invalid or oversized payload")
            return True
        topic = message.get("topic")
        if topic is not None and (not isinstance(topic, str) or not topic):
            self._send_error(connection, request_id, "topic must be a non-empty string")
            return True
        # 不指定主题时 SDK 发到默认发布主题（登记的第一个）。
        shown = topic or next(iter(getattr(self._dds, "send_topics", None) or ()), "默认主题")
        try:
            if topic is None:
                self._dds.send(payload)
            else:
                self._dds.send(payload, topic=topic)
        except Exception as exc:
            error = str(exc) or type(exc).__name__
            if self._log is not None:
                self._log.sent(shown, payload, error)
            self._send_error(connection, request_id, error)
        else:
            if self._log is not None:
                self._log.sent(shown, payload)
            self._send_frame(connection, {"type": "sent", "id": request_id})
        return True

    def _note(self, text: str) -> None:
        if self._log is not None:
            self._log.note(text)

    def _send_error(self, connection, request_id, message: str) -> None:
        frame = {"type": "error", "message": message}
        if isinstance(request_id, int):
            frame["id"] = request_id
        self._send_frame(connection, frame)

    def _send_frame(self, connection: socket.socket, message: dict) -> None:
        connection.sendall(encode_frame(message, self._max_payload_bytes))


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Relay Windows LaDDS over TCP")
    parser.add_argument("--library", required=True, help="path to LaDDS.dll")
    parser.add_argument("--listen", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=17880)
    parser.add_argument("--domain-id", type=int, default=1)
    parser.add_argument("--bind-ip", default="")
    parser.add_argument("--ttl", type=int, default=1)
    parser.add_argument("--qos", choices=("reliable", "best_effort"), default="best_effort")
    parser.add_argument("--send-topic", default="0211")
    parser.add_argument("--ownship-send-topic", default="0411")
    parser.add_argument("--obstacle-send-topic", default="0141")
    parser.add_argument("--status-send-topic", default="0051")
    parser.add_argument("--progress-send-topic", default="0053")
    parser.add_argument(
        "--thrust-send-topic",
        default="",
        help="optional thruster command publication, e.g. 0054",
    )
    parser.add_argument("--receive-topic", default="0211")
    parser.add_argument('--stop-receive-topic', default='', help='optional stop subscription, e.g. 0332')
    parser.add_argument(
        "--position-hold-receive-topic",
        default="",
        help="optional position hold subscription, e.g. 0331",
    )
    parser.add_argument(
        "--extra-send-topics",
        default="",
        help="comma-separated extra publications, e.g. 0001,0234,0236,0237",
    )
    parser.add_argument(
        '--berth-receive-topic',
        default='',
        help='optional extra berth subscription, e.g. 0212',
    )
    parser.add_argument(
        "--full-route-receive-topic",
        default="",
        help="optional full-route query subscription, e.g. 0254",
    )
    parser.add_argument(
        "--segment-send-topic",
        default="",
        help="optional current-segment reply publication, e.g. 0255",
    )
    parser.add_argument(
        "--ownship-receive-topic",
        default="0411",
        help="LaDDS subscription for ownship 0411 JSON",
    )
    parser.add_argument(
        "--obstacle-receive-topic",
        default="0141",
        help="LaDDS subscription for obstacle 0141 JSON",
    )
    parser.add_argument(
        "--packet-log",
        default="",
        help="also append the per-packet receive log to this file",
    )
    parser.add_argument(
        "--quiet-topics",
        default=",".join(QUIET_TOPICS),
        help="comma-separated high-rate topics left out of the per-packet log",
    )
    parser.add_argument(
        "--summary-period",
        type=float,
        default=30.0,
        help="seconds between per-topic receive/send count summaries; 0 disables them",
    )
    parser.add_argument("--src", type=int, default=0)
    parser.add_argument("--dst", type=int, default=0)
    parser.add_argument("--max-payload-bytes", type=int, default=1_048_576)
    parser.add_argument("--queue-depth", type=int, default=100)
    parser.add_argument("--encryption", action="store_true")
    return parser


def main() -> None:
    args = _parser().parse_args()
    quiet = [topic.strip() for topic in args.quiet_topics.split(",") if topic.strip()]
    packet_log = PacketLog(quiet, args.packet_log)
    dds = LaDDSClient(
        args.library,
        domain_id=args.domain_id,
        bind_ip=args.bind_ip,
        ttl=args.ttl,
        qos=args.qos,
        send_topic=args.send_topic,
        ownship_send_topic=args.ownship_send_topic,
        obstacle_send_topic=args.obstacle_send_topic,
        status_send_topic=args.status_send_topic,
        progress_send_topic=args.progress_send_topic,
        thrust_send_topic=args.thrust_send_topic,
        receive_topic=args.receive_topic,
        stop_receive_topic=args.stop_receive_topic,
        berth_receive_topic=args.berth_receive_topic,
        ownship_receive_topic=args.ownship_receive_topic,
        obstacle_receive_topic=args.obstacle_receive_topic,
        full_route_receive_topic=args.full_route_receive_topic,
        segment_send_topic=args.segment_send_topic,
        position_hold_receive_topic=args.position_hold_receive_topic,
        extra_send_topics=split_topics(args.extra_send_topics),
        src=args.src,
        dst=args.dst,
        max_payload_bytes=args.max_payload_bytes,
        queue_depth=args.queue_depth,
        encryption=args.encryption,
        packet_observer=packet_log.observe,
    )
    server = RelayServer(
        dds,
        listen_host=args.listen,
        port=args.port,
        max_payload_bytes=args.max_payload_bytes,
        queue_depth=args.queue_depth,
        log=packet_log,
        summary_period=args.summary_period,
    )
    try:
        try:
            server.start()
        except LaDDSError as exc:
            packet_log.note(f"LaDDS 中继启动失败（加载或初始化 LaDDS SDK 出错）：{exc}")
            sys.exit(1)
        except OSError as exc:
            packet_log.note(f"LaDDS 中继启动失败：监听 {args.listen}:{args.port} 出错"
                            f"（端口被占用，可能已开着一个中继；或地址不是本机网卡）：{exc}")
            sys.exit(1)
        summary = (f"每 {args.summary_period:g} 秒汇总一次收发包数，并显示这些主题收到的最近一包"
                   if args.summary_period > 0 else "不做周期汇总")
        for line in (
            f"LaDDS 中继已启动：SDK {dds.version or '未知'}，DLL {args.library}，数据域 {args.domain_id}，"
            f"QoS {args.qos}，绑定 IP {args.bind_ip or '所有活跃网卡'}",
            f"  订阅（LaDDS → WSL）：{' '.join(dds.receive_topics)}",
            f"  发布（WSL → LaDDS）：{' '.join(dds.send_topics)}",
            f"  逐包日志：窗口{'、' + args.packet_log if args.packet_log else ''}；"
            f"{'、'.join(quiet) or '无'} 收到时只记第一包，{summary}",
            f"  等待 WSL 侧 LaDDS 桥（start_ccs.bash 等）连入 {server.address[0]}:{server.address[1]} …",
        ):
            packet_log.note(line)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            packet_log.note("收到 Ctrl+C，中继退出")
            server.close()
    finally:
        packet_log.close()


if __name__ == "__main__":
    main()
