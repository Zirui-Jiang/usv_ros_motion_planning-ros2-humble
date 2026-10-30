# CCS 测试平台用户程序通信协议（109 版）的报文分帧、解析与编码；与 ROS 无关。
"""Line protocol of the CCS test platform (protocol version 109).

Every message is one ASCII line ending in CR LF. The server sends lines that
start with ``@``, the user program sends lines that start with ``$``; fields
are comma separated and the first field is the message kind. Values keep the
protocol's units: degrees (true north, clockwise), knots, nautical miles,
degrees per minute, minutes and milliseconds.

The 109 document is inconsistent in a few places (field lists that disagree
with the tables or examples); the parsers accept both variants where noted.
"""
from dataclasses import dataclass
import math
from typing import Optional

KNOT = 1852.0 / 3600.0
NAUTICAL_MILE = 1852.0

# $COLTYP 会遇态势取值。
HEAD_ON, CROSSING, OVERTAKING, OVERTAKEN = "headon", "cross", "overtaking", "overtaken"
ENCOUNTER_KINDS = (HEAD_ON, CROSSING, OVERTAKING, OVERTAKEN)

# 服务器对每条 $ 消息回的同名 @ 处理结果（@READY 另带协议版本号）。
REPLY_KINDS = frozenset({"READY", "SCCNF", "COLTYP", "OSJET", "OSRUD", "OSAP", "OSTEL", "OSVTEL", "OSSPD",
                         "OSAZM", "OSTHRU", "OSBHV", "OSCA"})
# $OSJET 的方位角（舵角，度）、主机转速（油门，%）上限。
AZIMUTH_LIMIT = 45
POWER_LIMIT = 100
# $OSJET 的动力栏才是真正的翻斗：100 全速前进、0 挡板盖住无推力、-100 全速倒车（2026-10-30 与平台方确认）。平台的主机
# 转速栏不收负值，所以推力分配给出负油门（倒车）时，转速栏发其绝对值、该侧翻斗发 -JET_POWER；其余情况发 JET_POWER。
JET_POWER = 100
# 平台的方位角左正右负（2026-10-30 CCS 测试方反馈，与 109 版文档写的左负右正相反），与交付推力分配给出的角度同号；
# 本包自己的舵令（helm、喷口偏转分配、仿冒平台船模）同普通舵右正：平台方位角 = AZIMUTH_SIGN × 舵令。
AZIMUTH_SIGN = -1


# 一行报文：发送方标记、消息类型和其余字段（保留空字段）。
@dataclass(frozen=True)
class Line:
    sender: str
    kind: str
    fields: tuple


# @SCINFO 场景信息；109 版的格式行只有 4 个字段而表格有 5 个，数据响应时间缺省为 None。
@dataclass(frozen=True)
class ScenarioInfo:
    scene: int
    targets: int
    minutes: float
    safe_distance_nm: float
    response_ms: Optional[int]


# @SCOS 本船初始化数据；船长、船宽在格式行里缺 <7>，缺省为 None。
@dataclass(frozen=True)
class OwnShipInit:
    latitude: float
    longitude: float
    heading: float
    course: float
    speed_knots: float
    rot_deg_per_min: float
    length: Optional[float]
    beam: Optional[float]


# @OSCHAR 本船可用控制方式（如 OSJET）与主机、舵的数量。
@dataclass(frozen=True)
class OwnShipChar:
    name: str
    modes: tuple
    engines: int
    rudders: int


# @SPDTB 速度表：entries 为 (控制指令, 航速节)，指令可为百分比或车钟档位名。
@dataclass(frozen=True)
class SpeedTable:
    kind: str
    entries: tuple

    # 数字指令（无级车钟、全回转的百分比）的 (百分比, 航速节)，按百分比排序。
    def percent_entries(self):
        numeric = []
        for key, knots in self.entries:
            try:
                numeric.append((float(key), knots))
            except ValueError:
                continue
        return tuple(sorted(numeric))


# 航线中的一个航路点；最后一个点的下一点方位和距离为 0。
@dataclass(frozen=True)
class Waypoint:
    number: int
    latitude: float
    longitude: float
    next_bearing: float
    next_distance_nm: float


# @ROUTE 的一条消息：第 index 条（从 1 开始），共 total 条。
@dataclass(frozen=True)
class RouteChunk:
    index: int
    total: int
    waypoints: tuple


# @SCTS 目标船初始化数据。
@dataclass(frozen=True)
class TargetInit:
    number: int
    latitude: float
    longitude: float
    heading: float
    course: float
    speed_knots: float
    length: float
    beam: float
    bearing: float
    distance_nm: float
    dcpa_nm: float
    tcpa_min: float
    relative_speed: float
    relative_course: float


# @DATA100 本船动态，每秒一次；时间戳为场景开始后的毫秒数。
@dataclass(frozen=True)
class OwnShipData:
    stamp_ms: int
    latitude: float
    longitude: float
    heading: float
    course: float
    speed_knots: float
    rot_deg_per_min: float


# @DATA200 一条目标船的动态，每秒一次。
@dataclass(frozen=True)
class TargetData:
    stamp_ms: int
    number: int
    latitude: float
    longitude: float
    heading: float
    course: float
    speed_knots: float
    bearing: float
    distance_nm: float
    dcpa_nm: float
    tcpa_min: float
    relative_speed: float
    relative_course: float


# @WTREQ 服务器等待用户发送的请求（目前只有 COLTYP）。
@dataclass(frozen=True)
class WaitRequest:
    request: str


# @BGNSC / @ENDSC 场景开始、结束。
@dataclass(frozen=True)
class SceneEvent:
    kind: str
    scene: int


# 对 $ 消息的处理结果；@READY 的 extra 为 (协议版本号,)。
@dataclass(frozen=True)
class Reply:
    kind: str
    ok: bool
    error: str
    extra: tuple = ()


# 从接收缓冲区切出完整行：按 LF 切分、去掉 CR，返回 (行列表, 剩余未完成的字节)。
def split_lines(buffer):
    """Return complete text lines and the unfinished tail of ``buffer``."""
    *complete, rest = buffer.split(b"\n")
    lines = []
    for raw in complete:
        text = raw.rstrip(b"\r").decode("ascii", errors="replace").strip()
        if text:
            lines.append(text)
    return lines, rest


# 解析一行的外壳：首字符为 @ 或 $，类型为第一个逗号前的大写字母串。
def parse_line(text):
    """Split one protocol line into sender, kind and fields."""
    text = text.strip()
    if len(text) < 2 or text[0] not in "@$":
        raise ValueError(f"not a CCS protocol line: {text!r}")
    head, *fields = text[1:].split(",")
    if not head or not head.isalnum():
        raise ValueError(f"invalid message kind in {text!r}")
    return Line(text[0], head.upper(), tuple(field.strip() for field in fields))


def _number(text, name):
    try:
        value = float(text)
    except (TypeError, ValueError):
        raise ValueError(f"{name} is not a number: {text!r}") from None
    if not math.isfinite(value):
        raise ValueError(f"{name} is not finite: {text!r}")
    return value


def _integer(text, name):
    value = _number(text, name)
    if value != int(value):
        raise ValueError(f"{name} is not an integer: {text!r}")
    return int(value)


def _require(line, count):
    if len(line.fields) < count:
        raise ValueError(f"@{line.kind} needs {count} fields, got {len(line.fields)}")


def _scenario_info(line):
    _require(line, 4)
    f = line.fields
    response = _integer(f[4], "response time") if len(f) > 4 and f[4] else None
    return ScenarioInfo(_integer(f[0], "scene"), _integer(f[1], "targets"), _number(f[2], "minutes"),
                        _number(f[3], "safe distance"), response)


def _own_ship_init(line):
    _require(line, 6)
    f = line.fields
    values = [_number(f[i], name) for i, name in enumerate(
        ("latitude", "longitude", "heading", "course", "speed", "rot"))]
    length = _number(f[6], "length") if len(f) > 6 and f[6] else None
    beam = _number(f[7], "beam") if len(f) > 7 and f[7] else None
    return OwnShipInit(*values, length, beam)


def _own_ship_char(line):
    _require(line, 2)
    f = line.fields
    modes = tuple(mode.strip().upper() for mode in f[1].split("|") if mode.strip())
    engines = _integer(f[2], "engines") if len(f) > 2 and f[2] else 1
    rudders = _integer(f[3], "rudders") if len(f) > 3 and f[3] else 1
    return OwnShipChar(f[0], modes, engines, rudders)


# 速度表项为 key=value；协议示例里混有分号分隔和省略号，一并容忍。
def _speed_table(line):
    _require(line, 1)
    entries = []
    for field in line.fields[2:]:
        for item in field.split(";"):
            key, sep, value = item.partition("=")
            if not sep:
                continue
            entries.append((key.strip().upper(), _number(value, f"speed of {key}")))
    return SpeedTable(line.fields[0].upper(), tuple(entries))


# 每个航路点 5 个字段（编号、纬度、经度、下一点方位、下一点距离）；格式行只列了前 3 个，也接受每点 3 个字段。
def _route_chunk(line):
    _require(line, 3)
    f = line.fields
    index, total, count = (_integer(f[i], name) for i, name in enumerate(("index", "total", "count")))
    values = f[3:]
    if count <= 0 or len(values) not in (3 * count, 5 * count):
        raise ValueError(f"@ROUTE announces {count} waypoints but carries {len(values)} fields")
    per = len(values) // count
    waypoints = []
    for i in range(count):
        item = values[i * per:(i + 1) * per]
        bearing = _number(item[3], "bearing") if per == 5 else 0.0
        distance = _number(item[4], "distance") if per == 5 else 0.0
        waypoints.append(Waypoint(_integer(item[0], "waypoint number"), _number(item[1], "latitude"),
                                  _number(item[2], "longitude"), bearing, distance))
    return RouteChunk(index, total, tuple(waypoints))


def _target_init(line):
    _require(line, 14)
    f = line.fields
    names = ("latitude", "longitude", "heading", "course", "speed", "length", "beam", "bearing", "distance",
             "dcpa", "tcpa", "relative speed", "relative course")
    return TargetInit(_integer(f[0], "target"), *(_number(f[i + 1], name) for i, name in enumerate(names)))


def _own_ship_data(line):
    _require(line, 7)
    f = line.fields
    names = ("latitude", "longitude", "heading", "course", "speed", "rot")
    return OwnShipData(_integer(f[0], "stamp"), *(_number(f[i + 1], name) for i, name in enumerate(names)))


def _target_data(line):
    _require(line, 13)
    f = line.fields
    names = ("latitude", "longitude", "heading", "course", "speed", "bearing", "distance", "dcpa", "tcpa",
             "relative speed", "relative course")
    return TargetData(_integer(f[0], "stamp"), _integer(f[1], "target"),
                      *(_number(f[i + 2], name) for i, name in enumerate(names)))


# @READY,<成功>,<版本>,<错误码>；其余回执为 @类型,<成功>,<错误码>。
def _reply(line):
    _require(line, 1)
    f = line.fields
    ok = f[0] == "1"
    if line.kind == "READY":
        return Reply(line.kind, ok, f[2] if len(f) > 2 else "", (f[1] if len(f) > 1 else "",))
    return Reply(line.kind, ok, f[1] if len(f) > 1 else "")


_DECODERS = {
    "SCINFO": _scenario_info, "SCOS": _own_ship_init, "OSCHAR": _own_ship_char, "SPDTB": _speed_table,
    "ROUTE": _route_chunk, "SCTS": _target_init, "DATA100": _own_ship_data, "DATA200": _target_data,
}


# 把服务器发来的 @ 行解成对应的数据类；DATA101、DATA102 等暂不使用的消息原样返回 Line。
def decode(line):
    """Decode a server line; unknown or unused kinds come back as the Line."""
    if isinstance(line, str):
        line = parse_line(line)
    if line.sender != "@":
        raise ValueError(f"expected a server message, got ${line.kind}")
    if line.kind in _DECODERS:
        return _DECODERS[line.kind](line)
    if line.kind == "WTREQ":
        _require(line, 1)
        return WaitRequest(line.fields[0].upper())
    if line.kind in ("BGNSC", "ENDSC"):
        _require(line, 1)
        return SceneEvent(line.kind, _integer(line.fields[0], "scene"))
    if line.kind in REPLY_KINDS:
        return _reply(line)
    return line


# 拼接分多条发送的 @ROUTE；按消息编号去重，收齐 total 条后按编号顺序给出全部航路点。
class RouteAssembler:
    """Collect ``@ROUTE`` chunks until all ``total`` messages have arrived."""

    def __init__(self):
        self.chunks = {}
        self.total = None

    def add(self, chunk):
        if chunk.total <= 0 or not 1 <= chunk.index <= chunk.total:
            raise ValueError(f"@ROUTE index {chunk.index} of {chunk.total} is invalid")
        if self.total not in (None, chunk.total):
            raise ValueError(f"@ROUTE total changed from {self.total} to {chunk.total}")
        self.total = chunk.total
        self.chunks[chunk.index] = chunk.waypoints
        return self.waypoints()

    def waypoints(self):
        if self.total is None or len(self.chunks) < self.total:
            return None
        return tuple(point for index in sorted(self.chunks) for point in self.chunks[index])


def _line(kind, *fields):
    return ("$" + ",".join([kind, *(str(field) for field in fields)]) + "\r\n").encode("ascii")


# 准备就绪；预留字段默认 0。
def encode_ready():
    return _line("READY", 0)


# 报告用户设置的最小安全会遇距离（海里，保留 1 位小数）。
def encode_scenario_config(scene, safe_distance_nm):
    return _line("SCCNF", int(scene), f"{float(safe_distance_nm):.1f}")


# 各目标船的会遇态势：items 为 (目标编号, 态势) 序列。
def encode_collision_types(items):
    items = list(items)
    fields = []
    for number, kind in items:
        if kind not in ENCOUNTER_KINDS:
            raise ValueError(f"unknown encounter kind: {kind!r}")
        fields += [int(number), kind]
    return _line("COLTYP", len(items), *fields)


# waterjet 控制：一条报文 8 个字段，左右各一组 <主机转速>,<动力>,<方位角>,<翻斗>。油门取推力分配给出的 [-100, 100]
# 整数百分比，负为倒车：主机转速栏发绝对值（平台不收负值），动力栏（真翻斗）前进和停车发 JET_POWER、倒车发 -JET_POWER；
# 方位角即舵角，[-45, 45] 度、1 位小数、左正右负，推力分配给出什么就写什么（喷口偏转分配和 simple 的舵令先乘
# AZIMUTH_SIGN 换成这个约定）；名为翻斗的第 4、8 个字段已弃用，恒发 0。
# 平台的左右方位角是同一个喷口角，后面的右方位角覆盖左方位角；本包的各控制器都是两侧同值。
def encode_jet(left_throttle, left_azimuth, right_throttle, right_azimuth):
    jets = []
    for value in (left_throttle, right_throttle):
        if type(value) is not int or abs(value) > POWER_LIMIT:
            raise ValueError(f"jet throttle must be an integer within ±{POWER_LIMIT}: {value!r}")
        jets.append((abs(value), -JET_POWER if value < 0 else JET_POWER))
    azimuths = []
    for value in (left_azimuth, right_azimuth):
        if type(value) not in (int, float) or not math.isfinite(value) or abs(round(value, 1)) > AZIMUTH_LIMIT:
            raise ValueError(f"jet azimuth must be a finite angle within ±{AZIMUTH_LIMIT} degrees: {value!r}")
        # 加 0.0 把 -0.0 写成 0.0。
        azimuths.append(f"{round(float(value), 1) + 0.0:.1f}")
    (left_speed, left_power), (right_speed, right_power) = jets
    return _line("OSJET", left_speed, left_power, azimuths[0], 0, right_speed, right_power, azimuths[1], 0)


# 本船行为：CA 为开始避让，RV 为开始复航。
BEHAVIORS = ("CA", "RV")


def encode_behavior(mode):
    if mode not in BEHAVIORS:
        raise ValueError(f"behaviour must be one of {BEHAVIORS}: {mode!r}")
    return _line("OSBHV", mode)


# 本船避让信息：几秒后开始避让、改向角（度，左负右正，是要改的角度而不是改后的航向，1 位小数）、几秒后复航。
def encode_avoidance(start_s, alteration_deg, resume_s):
    if not math.isfinite(alteration_deg) or abs(alteration_deg) > 180.0:
        raise ValueError(f"alteration must be a finite angle within ±180 degrees: {alteration_deg!r}")
    return _line("OSCA", max(0, int(round(start_s))), f"{float(alteration_deg):.1f}", max(0, int(round(resume_s))))
