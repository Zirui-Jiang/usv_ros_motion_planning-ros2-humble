# 按 CCS 协议 109 版模拟测试平台，只供本地联调和测试，不是 CCS 的本地验证程序 ccs_client_2024。
# 给出中继端口时还顶替后端和 Windows 中继：把平台的本船、目标、航线转成 LaDDS 0411、0141、0211 发给 usv_ladds_rx。
"""A stand-in for the CCS test platform server.

It answers every user line with the ``@`` reply of the same kind. By default
(``handshake`` false) another system is assumed to run the handshake, so the
user program only gets replies: the scenario's route goes out at once, own
ship and targets wait at their initial state and the scenario clock starts
with the first ``$OSJET``. With ``handshake`` it plays the whole 109 flow:
waits for ``$READY``, sends scenario, own-ship, control, speed-table, route
and target messages, ``@WTREQ,COLTYP`` (waiting for ``$COLTYP``), ``@BGNSC``,
one DATA100/DATA101/DATA200 batch per simulated second and ``@ENDSC``. The own
ship is the simplified NomotoVessel driven by ``$OSJET`` (each jet's throttle,
one nozzle azimuth as the rudder, a throttle difference turning the boat; as
on the platform the right azimuth overrides the left one and is port positive;
the bucket "power" fields are only range-checked);
targets keep course and speed. Message order and replies follow the 109
document; the real platform may differ in details the document leaves open.

With ``relay_port`` it also stands in for the back end and the Windows LaDDS
relay: the same state goes out as LaDDS 0411 (own ship, every second), 0141
(targets, every second) and 0211 (route, at @BGNSC, or at once without the
handshake) through the relay's TCP framing, so usv_ladds_rx connects to it
exactly as to the real relay.
"""
import argparse
import csv
from dataclasses import dataclass
import json
import math
import queue
import socket
import threading
import time

from common.geodesy import GeoReference

from .protocol import AZIMUTH_LIMIT, AZIMUTH_SIGN, KNOT, NAUTICAL_MILE, POWER_LIMIT, parse_line
from .vessel_model import STEERING_MODES, NomotoVessel, VesselParams

DEFAULT_ORIGIN = (30.50, 114.40)
# 由救助艇操纵手册的车令航速粗估（车钟百分比约为转速/2300），只是假服务器的示例表。
SPEED_TABLE = ((100, 38.0), (83, 29.5), (71, 22.9), (57, 16.1), (43, 10.4),
               (-43, -5.8), (-57, -8.0), (-71, -9.9), (-83, -11.5), (-100, -13.7))


# 一条匀速目标船：初始地图坐标（米）、航向（度）、航速（节）、船长船宽（米）。
@dataclass(frozen=True)
class TargetSpec:
    number: int
    x: float
    y: float
    course: float
    speed_knots: float
    length: float = 60.0
    beam: float = 12.0


# 一个场景：本船初始状态、航线（地图坐标，米）、目标船；route_chunk 为每条 @ROUTE 带的航路点数。
@dataclass(frozen=True)
class Scenario:
    scene: int = 1
    minutes: float = 10.0
    safe_distance_nm: float = 0.5
    start: tuple = (0.0, 0.0)
    heading: float = 90.0
    speed_knots: float = 16.0
    length: float = 12.2
    beam: float = 3.5
    route: tuple = ((0.0, 0.0), (3000.0, 0.0), (4500.0, 1500.0), (4500.0, 4000.0))
    targets: tuple = (TargetSpec(1, 2500.0, -1500.0, 0.0, 10.0), TargetSpec(2, 7000.0, 2500.0, 240.0, 12.0, 100.0, 18.0))
    route_chunk: int = 2


# 相对运动：目标相对本船的方位（度）、距离（海里）、DCPA（海里）、TCPA（分钟）、相对航速（节）、相对航向（度）。
def relative_motion(own_xy, own_velocity, target_xy, target_velocity):
    rx, ry = target_xy[0] - own_xy[0], target_xy[1] - own_xy[1]
    vx, vy = target_velocity[0] - own_velocity[0], target_velocity[1] - own_velocity[1]
    distance = math.hypot(rx, ry)
    speed = math.hypot(vx, vy)
    tcpa = max(0.0, -(rx * vx + ry * vy) / (speed * speed)) if speed > 1e-6 else 0.0
    dcpa = math.hypot(rx + vx * tcpa, ry + vy * tcpa)
    bearing = math.degrees(math.atan2(rx, ry)) % 360.0
    course = math.degrees(math.atan2(vx, vy)) % 360.0 if speed > 1e-6 else 0.0
    return bearing, distance / NAUTICAL_MILE, dcpa / NAUTICAL_MILE, tcpa / 60.0, speed / KNOT, course


def _velocity(course, speed_mps):
    return speed_mps * math.sin(math.radians(course)), speed_mps * math.cos(math.radians(course))


_HEAD = {"packageSeq": 1, "packageType": 0, "sendPlatform": 1000, "recvPlatform": 1001}


# 后端发来的 0411：经纬度（度）、航速（节）、艏向（真北顺时针度）、角速度（度/秒，逆时针为正，与桥的约定一致）。
def ownship_payload(latitude, longitude, speed_knots, heading, rot_deg_per_s):
    return {"head": dict(_HEAD), "content": {"longitude": longitude, "latitude": latitude, "speed": speed_knots,
                                             "heading": heading % 360.0, "angularZ": -rot_deg_per_s}}


# 后端发来的 0141：targets 为 (批号, 纬度, 经度, 航速节, 航向度, 船长, 船宽)；威胁半径取半个船体对角线加 10 米。
def targets_payload(targets):
    items = [{"batch": number, "longitude": longitude, "latitude": latitude, "absSpeed": speed, "absCourse": course,
              "heading": course, "shipLength": length, "shipWidth": beam,
              "threatingRadius": round(0.5 * math.hypot(length, beam) + 10.0, 1)}
             for number, latitude, longitude, speed, course, length, beam in targets]
    return {"head": dict(_HEAD), "content": {"count": len(items), "targets": items}}


# 后端把平台航线转成的 0211：points 为 (纬度, 经度)，各点航速相同（节）。
def route_payload(travel_id, points, speed_knots):
    items = [{"type": 1, "latitude": latitude, "longitude": longitude, "speed": speed_knots}
             for latitude, longitude in points]
    return {"head": dict(_HEAD), "content": {"travelId": travel_id, "taskType": 16, "count": len(items),
                                             "points": items}}


# 与 usv_ladds_bridge.ladds_client.ReceivedPacket 字段相同的收包记录，中继按这些字段转发。
@dataclass(frozen=True)
class FakePacket:
    domain_id: int
    topic: str
    payload: bytes
    src: int = 1001
    dst: int = 1000


# 顶替中继背后的 LaDDS 句柄：push 的报文由中继转给连上的桥；桥发出的报文（0051、0052 等）只记下来。
class FakeBackend:
    version = "fake-backend"

    def __init__(self, domain_id=1):
        self.domain_id = domain_id
        self.packets = queue.Queue()
        self.sent = []

    def start(self):
        pass

    def close(self):
        pass

    def receive(self):
        try:
            return self.packets.get_nowait()
        except queue.Empty:
            return None

    def send(self, payload, *, topic=None):
        self.sent.append((topic, payload))

    def push(self, topic, body):
        self.packets.put(FakePacket(self.domain_id, topic, json.dumps(body).encode("utf-8")))


# 单客户端的假平台：一个线程收用户报文并即时回执，主循环按场景推进（握手时每个仿真秒还发一批动态数据）。
class FakeCcsServer:
    """Serve scenarios to one user program, then close the connection."""

    def __init__(self, scenarios=(Scenario(),), host="127.0.0.1", port=13145, speedup=1.0, log_path=None,
                 origin=DEFAULT_ORIGIN, coltyp_timeout=30.0, speed_table=SPEED_TABLE, relay_port=None,
                 vessel_params=VesselParams(), handshake=False):
        self.scenarios = tuple(scenarios)
        self.vessel_params = vessel_params
        self.handshake = bool(handshake)
        self.host, self.port, self.speedup = host, port, float(speedup)
        self.log_path = log_path
        self.geo = GeoReference(origin[0], origin[1], 0.0)
        self.coltyp_timeout = coltyp_timeout
        self.speed_table = tuple(speed_table)
        # 最近一条 $OSJET：(左油门, 喷口角, 右油门, 喷口角)，喷口角已换回船模的右正。
        self.jet_orders = (0, 0.0, 0, 0.0)
        self.received = []
        # 收到的 $OSBHV、$OSCA（场景秒, 报文）与本场景各目标的最近距离（米）及其时刻（秒）。
        self.reports = []
        self.closest = {}
        self.second = 0
        self.ready = threading.Event()
        self.coltyp = threading.Event()
        # 收到过合格的 $OSJET（不握手时场景从这时开始计时）。
        self.controlled = threading.Event()
        self.closed = threading.Event()
        self._lock = threading.Lock()
        self._client = None
        self.listener = socket.create_server((host, port))
        self.port = self.listener.getsockname()[1]
        self.backend = self.relay = None
        if relay_port is not None:
            self._start_backend(host, relay_port)

    # 后端和中继替身：沿用 usv_ladds_bridge 的中继服务端，只把它背后的 LaDDS 句柄换成 FakeBackend。
    def _start_backend(self, host, relay_port):
        from usv_ladds_bridge.relay import RelayServer

        self.backend = FakeBackend()
        self.relay = RelayServer(self.backend, listen_host=host, port=int(relay_port))
        self.relay.start()
        self.relay_port = self.relay.address[1]
        threading.Thread(target=self.relay.serve_forever, name="fake-relay", daemon=True).start()

    def _push(self, topic, body):
        if self.backend is not None:
            self.backend.push(topic, body)

    def _push_state(self, vessel, targets):
        latitude, longitude, _ = self.geo.to_geographic(vessel.x, vessel.y)
        self._push("0411", ownship_payload(latitude, longitude, vessel.speed / KNOT, vessel.heading, vessel.rot))
        items = []
        for target, (x, y) in targets:
            latitude, longitude, _ = self.geo.to_geographic(x, y)
            items.append((target.number, latitude, longitude, target.speed_knots, target.course, target.length,
                          target.beam))
        self._push("0141", targets_payload(items))

    def _send(self, text):
        with self._lock:
            if self._client is None:
                return
            try:
                self._client.sendall((text + "\r\n").encode("ascii"))
            except OSError:
                self.closed.set()

    def _geo(self, x, y):
        latitude, longitude, _ = self.geo.to_geographic(x, y)
        return f"{latitude:.8f}", f"{longitude:.8f}"

    # 收用户报文并回执；舵令、车钟令立刻生效，下一个仿真秒起作用。
    def _read(self, connection):
        buffer = b""
        while not self.closed.is_set():
            try:
                chunk = connection.recv(4096)
            except OSError:
                break
            if not chunk:
                break
            buffer += chunk
            *lines, buffer = buffer.split(b"\n")
            for raw in lines:
                text = raw.rstrip(b"\r").decode("ascii", errors="replace").strip()
                if text:
                    self._handle(text)
        self.closed.set()

    def _handle(self, text):
        self.received.append(text)
        try:
            line = parse_line(text)
        except ValueError:
            return
        kind, fields = line.kind, line.fields
        ok = True
        if kind == "READY":
            self._send("@READY,1,109,")
            self.ready.set()
            return
        if kind == "OSJET":
            # 左主机转速（油门）、左动力（翻斗系数）、左方位角、左翻斗（已弃用），右侧同样四个；船模两台喷泵各按
            # 油门 × 翻斗系数出力（翻斗 -100 即倒车，推力差转艏），弃用的翻斗栏只校验范围。同平台：主机转速不收负值；
            # 左右方位角是同一个喷口角，后面的右方位角覆盖左方位角；报文左正右负，换回船模的右正。
            ok = (len(fields) == 8 and all(_bounded(fields[i], POWER_LIMIT) for i in (0, 1, 4, 5))
                  and all(int(fields[i]) >= 0 for i in (0, 4))
                  and all(_angle(fields[i], AZIMUTH_LIMIT) for i in (2, 6))
                  and all(_bounded(fields[i], 1) for i in (3, 7)))
            if ok:
                nozzle = AZIMUTH_SIGN * float(fields[6]) + 0.0
                left, right = (int(round(int(fields[i]) * int(fields[i + 1]) / POWER_LIMIT)) for i in (0, 4))
                self.jet_orders = (left, nozzle, right, nozzle)
                self.controlled.set()
        elif kind == "COLTYP":
            ok = len(fields) >= 1 and fields[0].isdigit() and len(fields) == 1 + 2 * int(fields[0])
            if ok:
                self.coltyp.set()
        elif kind == "OSBHV":
            ok = len(fields) == 1 and fields[0] in ("CA", "RV")
            if ok:
                self._report(text)
        elif kind == "OSCA":
            ok = len(fields) == 3
            try:
                ok = ok and int(fields[0]) >= 0 and abs(float(fields[1])) <= 180.0 and int(fields[2]) >= 0
            except ValueError:
                ok = False
            if ok:
                self._report(text)
        elif kind != "SCCNF":
            self._send(f"@{kind},0,ERR_NA")
            return
        self._send(f"@{kind},1," if ok else f"@{kind},0,ERR_FIELD")

    def _report(self, text):
        self.reports.append((self.second, text))
        print(f"fake CCS: t={self.second} s {text}", flush=True)

    # 场景开始前的初始化报文，顺序与 109 版文档的流程一致。
    def _announce(self, scenario):
        s = scenario
        lat, lon = self._geo(*s.start)
        self._send(f"@SCINFO,{s.scene},{len(s.targets)},{s.minutes:g},{s.safe_distance_nm:.1f},1000")
        self._send(f"@SCOS,{lat},{lon},{s.heading:.1f},{s.heading:.1f},{s.speed_knots:.1f},0.00,"
                   f"{s.length:.1f},{s.beam:.1f}")
        self._send("@OSCHAR,rescue_vessel_fake,OSJET,2,2")
        table = ",".join(f"{p}={k:.1f}" for p, k in self.speed_table)
        self._send(f"@SPDTB,OSJET,{len(self.speed_table)},{table}")
        points = []
        for number, (x, y) in enumerate(s.route, start=1):
            if number < len(s.route):
                nx, ny = s.route[number]
                bearing = math.degrees(math.atan2(nx - x, ny - y)) % 360.0
                distance = math.hypot(nx - x, ny - y) / NAUTICAL_MILE
            else:
                bearing = distance = 0.0
            points.append((number, *self._geo(x, y), f"{bearing:.1f}", f"{distance:.1f}"))
        chunks = [points[i:i + s.route_chunk] for i in range(0, len(points), s.route_chunk)]
        for index, chunk in enumerate(chunks, start=1):
            body = ",".join(",".join(str(v) for v in point) for point in chunk)
            self._send(f"@ROUTE,{index},{len(chunks)},{len(chunk)},{body}")
        own_velocity = _velocity(s.heading, s.speed_knots * KNOT)
        for target in s.targets:
            relative = relative_motion(s.start, own_velocity, (target.x, target.y),
                                       _velocity(target.course, target.speed_knots * KNOT))
            lat, lon = self._geo(target.x, target.y)
            self._send(f"@SCTS,{target.number},{lat},{lon},{target.course:.1f},{target.course:.1f},"
                       f"{target.speed_knots:.1f},{target.length:.1f},{target.beam:.1f},{relative[0]:.1f},"
                       f"{relative[1]:.1f},{relative[2]:.2f},{relative[3]:.2f},{relative[4]:.1f},{relative[5]:.1f}")
        self._send("@WTREQ,COLTYP")

    # 推进一个场景，每个仿真秒写一行本船日志；客户端断开时提前结束。
    def _run(self, scenario, writer):
        s = scenario
        self.coltyp.clear()
        self.controlled.clear()
        start_speed = s.speed_knots * KNOT
        vessel = NomotoVessel(s.start[0], s.start[1], s.heading, start_speed, self.speed_table, self.vessel_params)
        targets = {t.number: [t.x, t.y] for t in s.targets}
        # 后端在场景开始前就把本船和目标发过来，导航栈有船位才能受理航线。
        self._push_state(vessel, [(t, targets[t.number]) for t in s.targets])
        route = [self.geo.to_geographic(x, y)[:2] for x, y in s.route]
        if self.handshake:
            self._announce(s)
            if not self.coltyp.wait(self.coltyp_timeout):
                print(f"fake CCS: no $COLTYP within {self.coltyp_timeout:g} s; starting scenario {s.scene} anyway")
            self._send(f"@BGNSC,{s.scene}")
            self._push("0211", route_payload(s.scene, route, s.speed_knots))
            # 场景开始时车钟按初始航速摆好，与平台给出的初始对地航速一致。
            percent = _percent_for(self.speed_table, s.speed_knots)
            self.jet_orders = (percent, 0.0, percent, 0.0)
        else:
            # 握手由其他系统负责：不给用户程序发场景报文；航线（0211）直接下发，本船和目标停在初始状态，
            # 等第一条 $OSJET（导航栈有了航线任务）再开始计时，车钟、方位角就用它。
            self._push("0211", route_payload(s.scene, route, s.speed_knots))
            print(f"fake CCS: scenario {s.scene} waits for the first $OSJET", flush=True)
            while not self.controlled.wait(1.0 / self.speedup):
                if self.closed.is_set():
                    self._summary(s)
                    return
                self._push_state(vessel, [(t, targets[t.number]) for t in s.targets])
            print(f"fake CCS: scenario {s.scene} started by $OSJET", flush=True)
        self.closest = {}
        steps = int(round(s.minutes * 60.0))
        for second in range(1, steps + 1):
            self.second = second
            if self.closed.is_set():
                self._summary(s)
                return
            time.sleep(1.0 / self.speedup)
            vessel.step_jets(1.0, *self.jet_orders)
            stamp = second * 1000
            lat, lon = self._geo(vessel.x, vessel.y)
            rot = vessel.rot * 60.0
            left_power, left_order, right_power, right_order = self.jet_orders
            left, right = int(round(left_power)), int(round(right_power))
            rudder, order, telegraph = vessel.rudder, round(0.5 * (left_order + right_order), 1), (left + right) / 2
            # 动态数据只在握手时发给用户程序（不握手时归其他系统）。
            if self.handshake:
                self._send(f"@DATA100,{stamp},{lat},{lon},{vessel.heading:.1f},{vessel.heading:.1f},"
                           f"{vessel.speed / KNOT:.1f},{rot:.2f}")
                self._send(f"@DATA101,{stamp},FU,0.0,{left_order:.1f},{rudder:.1f},{right_order:.1f},{rudder:.1f},"
                           f"{left},{left * 23.0:.1f},1.00,{right},{right * 23.0:.1f},1.00,0,0")
            own_velocity = _velocity(vessel.heading, vessel.speed)
            for target in s.targets:
                position = targets[target.number]
                velocity = _velocity(target.course, target.speed_knots * KNOT)
                position[0] += velocity[0]
                position[1] += velocity[1]
                relative = relative_motion((vessel.x, vessel.y), own_velocity, position, velocity)
                distance = math.hypot(position[0] - vessel.x, position[1] - vessel.y)
                if target.number not in self.closest or distance < self.closest[target.number][0]:
                    self.closest[target.number] = (distance, second)
                lat, lon = self._geo(*position)
                if self.handshake:
                    self._send(f"@DATA200,{stamp},{target.number},{lat},{lon},{target.course:.1f},"
                               f"{target.course:.1f},{target.speed_knots:.1f},{relative[0]:.1f},{relative[1]:.1f},"
                               f"{relative[2]:.2f},{relative[3]:.2f},{relative[4]:.1f},{relative[5]:.1f}")
            self._push_state(vessel, [(t, targets[t.number]) for t in s.targets])
            if writer is not None:
                writer.writerow([s.scene, second, f"{vessel.x:.2f}", f"{vessel.y:.2f}", f"{vessel.heading:.2f}",
                                 f"{vessel.speed / KNOT:.2f}", f"{order:.1f}", f"{rudder:.2f}", f"{telegraph:g}",
                                 f"{vessel.rot:.3f}", left, right])
        if self.handshake:
            self._send(f"@ENDSC,{s.scene}")
        self._summary(s)

    # 场景结束时打印与各目标的最近距离（米、海里）和收到的避让报文条数。
    def _summary(self, s):
        limit = s.safe_distance_nm * NAUTICAL_MILE
        for number, (distance, second) in sorted(self.closest.items()):
            verdict = "ok" if distance >= limit else "BELOW SDA"
            print(f"fake CCS: scene {s.scene} target {number} closest {distance:.0f} m "
                  f"({distance / NAUTICAL_MILE:.2f} nm) at t={second} s, SDA {s.safe_distance_nm:g} nm: {verdict}",
                  flush=True)
        print(f"fake CCS: scene {s.scene} reports {len(self.reports)}: "
              + "; ".join(f"t={second} {text}" for second, text in self.reports), flush=True)

    # 等一个用户程序连上（握手时还要等它发 $READY），依次跑完全部场景后断开。
    def serve(self, ready_timeout=None):
        connection, _ = self.listener.accept()
        connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        with self._lock:
            self._client = connection
        reader = threading.Thread(target=self._read, args=(connection,), daemon=True)
        reader.start()
        log = open(self.log_path, "w", newline="", encoding="utf-8") if self.log_path else None
        try:
            writer = csv.writer(log) if log else None
            if writer is not None:
                writer.writerow(["scene", "second", "x", "y", "heading", "speed_knots", "rudder_order", "rudder",
                                 "telegraph", "rot_deg_s", "left_power", "right_power"])
            if self.handshake and not self.ready.wait(ready_timeout):
                return
            for scenario in self.scenarios:
                self._run(scenario, writer)
                if log:
                    log.flush()
            time.sleep(1.0 / self.speedup)
        finally:
            if log:
                log.close()
            self.close()

    def close(self):
        self.closed.set()
        with self._lock:
            client, self._client = self._client, None
        # 收包线程还阻塞在 recv 上时，只 close 不会让对端收到断开；先 shutdown 叫醒它并发出 FIN。
        if client is not None:
            try:
                client.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        for item in (client, self.listener):
            try:
                if item is not None:
                    item.close()
            except OSError:
                pass
        if self.relay is not None:
            self.relay.close()


def _bounded(text, limit):
    try:
        value = int(text)
    except ValueError:
        return False
    return abs(value) <= limit


# 带小数的角度字段（如 $OSJET 方位角）：有限且不超过 limit。
def _angle(text, limit):
    try:
        value = float(text)
    except ValueError:
        return False
    return math.isfinite(value) and abs(value) <= limit


# 速度表反查：达到 knots 的车钟百分比（只用前进段）。
def _percent_for(entries, knots):
    ahead = sorted((p, k) for p, k in entries if p > 0)
    previous = (0.0, 0.0)
    for p, k in ahead:
        if knots <= k:
            return previous[0] + (p - previous[0]) * (knots - previous[1]) / (k - previous[1])
        previous = (p, k)
    return ahead[-1][0]


def main(args=None):
    parser = argparse.ArgumentParser(description="Stand-in CCS test platform (protocol 109) for local tests")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=13145)
    parser.add_argument("--minutes", type=float, default=10.0, help="length of the scenario in simulated minutes")
    parser.add_argument("--speedup", type=float, default=1.0, help="simulated seconds per wall-clock second")
    parser.add_argument("--speed", type=float, default=16.0, help="initial own speed, knots")
    parser.add_argument("--no-targets", action="store_true", help="run the scenario without target vessels")
    parser.add_argument("--targets", default=None,
                        help="target vessels 'number,x,y,course,knots[,length,beam];...' in map metres, degrees, knots")
    parser.add_argument("--sda", type=float, default=None,
                        help="preset minimum safe distance (the pass line in the summary; sent in @SCINFO with "
                             "--handshake), nautical miles")
    parser.add_argument("--handshake", action="store_true",
                        help="play the whole 109 handshake ($READY, @SCINFO ... @BGNSC/@ENDSC, DATA messages) for an "
                             "adapter with handshake:=true or state_source:=platform; by default another system is "
                             "assumed to do it and the user program only gets replies")
    parser.add_argument("--route", default=None,
                        help="waypoints in map metres from the origin, 'x,y;x,y;...'; the first is the start")
    parser.add_argument("--origin", default=None,
                        help="LAT,LON of the scenario's map origin (default: 30.5,114.4)")
    parser.add_argument("--relay-port", type=int, default=None,
                        help="also stand in for the back end and the LaDDS relay on this port (0411/0141/0211)")
    parser.add_argument("--steering", default="jet", choices=STEERING_MODES,
                        help="own-ship steering model: jet (thrust-dependent, default) or rudder (speed-dependent)")
    parser.add_argument("--yaw-bias", type=float, default=0.0,
                        help="steady yaw disturbance as an equivalent rudder angle, degrees, starboard positive")
    parser.add_argument("--log", default=None, help="CSV file for the own-ship track")
    options = parser.parse_args(args)
    values = dict(minutes=options.minutes, speed_knots=options.speed)
    if options.no_targets:
        values["targets"] = ()
    if options.targets:
        targets = []
        for item in options.targets.split(";"):
            if not item:
                continue
            fields = [float(v) for v in item.split(",")]
            if len(fields) not in (5, 7):
                parser.error("--targets needs 'number,x,y,course,knots[,length,beam]' for each target")
            targets.append(TargetSpec(int(fields[0]), *fields[1:]))
        values["targets"] = tuple(targets)
    if options.sda is not None:
        values["safe_distance_nm"] = options.sda
    if options.route:
        route = tuple(tuple(float(v) for v in point.split(",")) for point in options.route.split(";") if point)
        if len(route) < 2 or any(len(point) != 2 for point in route):
            parser.error("--route needs at least two 'x,y' points")
        # 本船从第一个点出发，艏向对准第二个点。
        heading = math.degrees(math.atan2(route[1][0] - route[0][0], route[1][1] - route[0][1])) % 360.0
        values.update(route=route, start=route[0], heading=heading)
    origin = DEFAULT_ORIGIN
    if options.origin:
        origin = tuple(float(v) for v in options.origin.split(","))
        if len(origin) != 2:
            parser.error("--origin needs LAT,LON")
    scenario = Scenario(**values)
    server = FakeCcsServer((scenario,), options.host, options.port, options.speedup, options.log, origin=origin,
                           relay_port=options.relay_port,
                           vessel_params=VesselParams(steering=options.steering, rudder_bias=options.yaw_bias),
                           handshake=options.handshake)
    print(f"fake CCS platform listening on {options.host}:{server.port}", flush=True)
    if server.relay is not None:
        print(f"fake back end / LaDDS relay listening on {options.host}:{server.relay_port}", flush=True)
    try:
        server.serve()
    except KeyboardInterrupt:
        pass
    finally:
        server.close()


if __name__ == "__main__":
    main()
