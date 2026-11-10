# 按算法协议 1109 版模拟 CCS 测试平台和后端，只供本地联调和测试：顶替 Windows 中继，把本船、目标、航线作为
# LaDDS 0411、0141、0211 发给 usv_ladds_rx，并从桥发出的 COLTYP、OSBHV、OSCA、OSJET 里取油门和方位角推动船模。
"""A stand-in for the CCS test platform, the back end and the LaDDS relay.

usv_ladds_rx connects to it exactly as to the real relay. The scenario's route
goes out at once as 0211; own ship (0411) and targets (0141), one batch per
simulated second, wait at their initial state until the first ``OSJET``, which
starts the scenario clock. The own ship is the simplified NomotoVessel driven
by ``OSJET`` (each jet's throttle, one nozzle azimuth as the rudder, a throttle
difference turning the boat; as on the platform the right azimuth overrides the
left one and is port positive; the bucket fields are only range-checked);
targets keep course and speed. The document leaves open what the real platform
does with a bad message; this one counts it in ``rejected`` and ignores it.
"""
import argparse
import csv
from dataclasses import dataclass
import json
import math
import queue
import threading
import time

from common.geodesy import GeoReference

from .protocol import AZIMUTH_LIMIT, AZIMUTH_SIGN, COLTYP, KNOT, NAUTICAL_MILE, OSBHV, OSCA, OSJET, POWER_LIMIT, TOPICS
from .vessel_model import STEERING_MODES, NomotoVessel, VesselParams

DEFAULT_ORIGIN = (30.50, 114.40)
# 由救助艇操纵手册的车令航速粗估（车钟百分比约为转速/2300），只是假平台的示例表。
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


# 一个场景：本船初始状态、航线（地图坐标，米）、目标船；safe_distance_nm 只用于结束时的最近距离判定。
@dataclass(frozen=True)
class Scenario:
    scene: int = 1
    minutes: float = 10.0
    safe_distance_nm: float = 0.5
    start: tuple = (0.0, 0.0)
    heading: float = 90.0
    speed_knots: float = 16.0
    route: tuple = ((0.0, 0.0), (3000.0, 0.0), (4500.0, 1500.0), (4500.0, 4000.0))
    targets: tuple = (TargetSpec(1, 2500.0, -1500.0, 0.0, 10.0), TargetSpec(2, 7000.0, 2500.0, 240.0, 12.0, 100.0, 18.0))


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


# 顶替中继背后的 LaDDS 句柄：push 的报文由中继转给连上的桥；桥发出的报文都记下来，再交给 on_send。
class FakeBackend:
    version = "fake-backend"
    # 中继 hello 里报给桥的发布主题，与 start_ladds_route_relay.ps1 登记的一致。
    send_topics = ("0052", "0051", "0053", "0255", "0054", "0411", "0141", "0001", "0234", "0236", "0237", *TOPICS)

    def __init__(self, domain_id=1, on_send=None):
        self.domain_id = domain_id
        self.packets = queue.Queue()
        self.sent = []
        self.on_send = on_send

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
        if self.on_send is not None:
            self.on_send(topic, payload)

    def push(self, topic, body):
        self.packets.put(FakePacket(self.domain_id, topic, json.dumps(body).encode("utf-8")))


# 假平台：中继线程收桥发的报文，主循环按场景每个仿真秒推进一次并发本船、目标。
class FakeCcsServer:
    """Serve scenarios to one LaDDS bridge, then stop."""

    def __init__(self, scenarios=(Scenario(),), host="127.0.0.1", relay_port=17880, speedup=1.0, log_path=None,
                 origin=DEFAULT_ORIGIN, speed_table=SPEED_TABLE, vessel_params=VesselParams()):
        # 沿用 usv_ladds_bridge 的中继服务端，只把它背后的 LaDDS 句柄换成 FakeBackend；用到假平台时才要这个包。
        from usv_ladds_bridge.relay import RelayServer

        self.scenarios = tuple(scenarios)
        self.vessel_params = vessel_params
        self.speedup = float(speedup)
        self.log_path = log_path
        self.geo = GeoReference(origin[0], origin[1], 0.0)
        self.speed_table = tuple(speed_table)
        # 最近一条 OSJET：(左油门, 喷口角, 右油门, 喷口角)，喷口角已换回船模的右正。
        self.jet_orders = (0, 0.0, 0, 0.0)
        # 收到的四类报文 (主题, content.key)；其中不合格的另记在 rejected。
        self.received = []
        self.rejected = []
        # 收到的 OSBHV、OSCA（场景秒, 报文）与本场景各目标的最近距离（米）及其时刻（秒）。
        self.reports = []
        self.closest = {}
        self.second = 0
        # 收到过合格的 OSJET（场景从这时开始计时）。
        self.controlled = threading.Event()
        self.closed = threading.Event()
        self.backend = FakeBackend(on_send=self._on_send)
        self.relay = RelayServer(self.backend, listen_host=host, port=int(relay_port))
        self.relay.start()
        self.relay_port = self.relay.address[1]
        threading.Thread(target=self.relay.serve_forever, name="fake-relay", daemon=True).start()

    def _push_state(self, vessel, targets):
        latitude, longitude, _ = self.geo.to_geographic(vessel.x, vessel.y)
        self.backend.push("0411", ownship_payload(latitude, longitude, vessel.speed / KNOT, vessel.heading, vessel.rot))
        items = []
        for target, (x, y) in targets:
            latitude, longitude, _ = self.geo.to_geographic(x, y)
            items.append((target.number, latitude, longitude, target.speed_knots, target.course, target.length,
                          target.beam))
        self.backend.push("0141", targets_payload(items))

    # 中继线程上调用：只看四类平台报文，content.key 按 1109 版文档不带 CR LF；0051、0052 等是给后端的，不归这里。
    def _on_send(self, topic, payload):
        if topic not in TOPICS:
            return
        try:
            key = json.loads(payload)["content"]["key"]
        except (ValueError, KeyError, TypeError):
            self._reject(topic, payload)
            return
        self._handle(topic, key)

    def _reject(self, topic, text):
        self.rejected.append((topic, text))
        print(f"fake CCS: rejected {topic} {text!r}", flush=True)

    # 油门、方位角立刻生效，下一个仿真秒起作用。
    def _handle(self, topic, key):
        self.received.append((topic, key))
        fields = key.split(",") if isinstance(key, str) and not {"\r", "\n"} & set(key) else None
        if fields is None or not _valid(topic, fields):
            self._reject(topic, key)
            return
        if topic == OSJET:
            # 左主机转速（油门）、左动力（翻斗系数）、左方位角、左翻斗（已弃用），右侧同样四个；船模两台喷泵各按
            # 油门 × 翻斗系数出力（翻斗 -100 即倒车，推力差转艏）。同平台：左右方位角是同一个喷口角，后面的右方位角
            # 覆盖左方位角；报文左正右负，换回船模的右正。
            nozzle = AZIMUTH_SIGN * float(fields[6]) + 0.0
            left, right = (int(round(int(fields[i]) * int(fields[i + 1]) / POWER_LIMIT)) for i in (0, 4))
            self.jet_orders = (left, nozzle, right, nozzle)
            self.controlled.set()
        elif topic in (OSBHV, OSCA):
            text = f"${topic},{key}"
            self.reports.append((self.second, text))
            print(f"fake CCS: t={self.second} s {text}", flush=True)

    # 推进一个场景，每个仿真秒写一行本船日志。
    def _run(self, scenario, writer):
        s = scenario
        self.controlled.clear()
        vessel = NomotoVessel(s.start[0], s.start[1], s.heading, s.speed_knots * KNOT, self.speed_table,
                              self.vessel_params)
        targets = {t.number: [t.x, t.y] for t in s.targets}
        # 后端在场景开始前就把本船和目标发过来，导航栈有船位才能受理航线。
        self._push_state(vessel, [(t, targets[t.number]) for t in s.targets])
        route = [self.geo.to_geographic(x, y)[:2] for x, y in s.route]
        self.backend.push("0211", route_payload(s.scene, route, s.speed_knots))
        print(f"fake CCS: scenario {s.scene} waits for the first OSJET", flush=True)
        while not self.controlled.wait(1.0 / self.speedup):
            if self.closed.is_set():
                self._summary(s)
                return
            self._push_state(vessel, [(t, targets[t.number]) for t in s.targets])
        print(f"fake CCS: scenario {s.scene} started by OSJET", flush=True)
        self.closest = {}
        steps = int(round(s.minutes * 60.0))
        for second in range(1, steps + 1):
            self.second = second
            if self.closed.is_set():
                self._summary(s)
                return
            time.sleep(1.0 / self.speedup)
            vessel.step_jets(1.0, *self.jet_orders)
            left_power, left_order, right_power, right_order = self.jet_orders
            left, right = int(round(left_power)), int(round(right_power))
            rudder, order, telegraph = vessel.rudder, round(0.5 * (left_order + right_order), 1), (left + right) / 2
            for target in s.targets:
                position = targets[target.number]
                velocity = _velocity(target.course, target.speed_knots * KNOT)
                position[0] += velocity[0]
                position[1] += velocity[1]
                distance = math.hypot(position[0] - vessel.x, position[1] - vessel.y)
                if target.number not in self.closest or distance < self.closest[target.number][0]:
                    self.closest[target.number] = (distance, second)
            self._push_state(vessel, [(t, targets[t.number]) for t in s.targets])
            if writer is not None:
                writer.writerow([s.scene, second, f"{vessel.x:.2f}", f"{vessel.y:.2f}", f"{vessel.heading:.2f}",
                                 f"{vessel.speed / KNOT:.2f}", f"{order:.1f}", f"{rudder:.2f}", f"{telegraph:g}",
                                 f"{vessel.rot:.3f}", left, right])
        self._summary(s)

    # 场景结束时打印与各目标的最近距离（米、海里）和收到的避让报文条数。
    def _summary(self, s):
        limit = s.safe_distance_nm * NAUTICAL_MILE
        for number, (distance, second) in sorted(self.closest.items()):
            verdict = "ok" if distance >= limit else "BELOW SDA"
            print(f"fake CCS: scene {s.scene} target {number} closest {distance:.0f} m "
                  f"({distance / NAUTICAL_MILE:.2f} nm) at t={second} s, SDA {s.safe_distance_nm:g} nm: {verdict}",
                  flush=True)
        kinds = {topic: sum(1 for item, _ in self.received if item == topic) for topic in TOPICS}
        print(f"fake CCS: scene {s.scene} received {kinds}, rejected {len(self.rejected)}; "
              f"reports {len(self.reports)}: " + "; ".join(f"t={second} {text}" for second, text in self.reports),
              flush=True)

    # 依次跑完全部场景后停止中继。
    def serve(self):
        log = open(self.log_path, "w", newline="", encoding="utf-8") if self.log_path else None
        try:
            writer = csv.writer(log) if log else None
            if writer is not None:
                writer.writerow(["scene", "second", "x", "y", "heading", "speed_knots", "rudder_order", "rudder",
                                 "telegraph", "rot_deg_s", "left_power", "right_power"])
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
        self.relay.close()


# 四类报文的字段是否合格；同平台：主机转速不收负值。
def _valid(topic, fields):
    if topic == OSJET:
        return (len(fields) == 8 and all(_bounded(fields[i], POWER_LIMIT) for i in (0, 1, 4, 5))
                and all(int(fields[i]) >= 0 for i in (0, 4))
                and all(_angle(fields[i], AZIMUTH_LIMIT) for i in (2, 6))
                and all(_bounded(fields[i], 1) for i in (3, 7)))
    if topic == COLTYP:
        return len(fields) >= 1 and fields[0].isdigit() and len(fields) == 1 + 2 * int(fields[0])
    if topic == OSBHV:
        return len(fields) == 1 and fields[0] in ("CA", "RV")
    if topic == OSCA:
        return (len(fields) == 3 and fields[0].isdigit() and _angle(fields[1], 180.0) and fields[2].isdigit())
    return False


def _bounded(text, limit):
    try:
        value = int(text)
    except ValueError:
        return False
    return abs(value) <= limit


# 带小数的角度字段（如 OSJET 方位角）：有限且不超过 limit。
def _angle(text, limit):
    try:
        value = float(text)
    except ValueError:
        return False
    return math.isfinite(value) and abs(value) <= limit


def main(args=None):
    parser = argparse.ArgumentParser(description="Stand-in CCS test platform, back end and LaDDS relay for local tests")
    parser.add_argument("--host", default="127.0.0.1", help="address the stand-in relay listens on")
    parser.add_argument("--relay-port", type=int, default=17880, help="port the stand-in relay listens on")
    parser.add_argument("--minutes", type=float, default=10.0, help="length of the scenario in simulated minutes")
    parser.add_argument("--speedup", type=float, default=1.0, help="simulated seconds per wall-clock second")
    parser.add_argument("--speed", type=float, default=16.0, help="initial own speed, knots")
    parser.add_argument("--no-targets", action="store_true", help="run the scenario without target vessels")
    parser.add_argument("--targets", default=None,
                        help="target vessels 'number,x,y,course,knots[,length,beam];...' in map metres, degrees, knots")
    parser.add_argument("--sda", type=float, default=None,
                        help="minimum safe distance for the closest-approach verdict in the summary, nautical miles")
    parser.add_argument("--route", default=None,
                        help="waypoints in map metres from the origin, 'x,y;x,y;...'; the first is the start")
    parser.add_argument("--origin", default=None,
                        help="LAT,LON of the scenario's map origin (default: 30.5,114.4)")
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
    server = FakeCcsServer((scenario,), options.host, options.relay_port, options.speedup, options.log, origin=origin,
                           vessel_params=VesselParams(steering=options.steering, rudder_bias=options.yaw_bias))
    print(f"fake CCS platform / back end / LaDDS relay listening on {options.host}:{server.relay_port}", flush=True)
    try:
        server.serve()
    except KeyboardInterrupt:
        pass
    finally:
        server.close()


if __name__ == "__main__":
    main()
