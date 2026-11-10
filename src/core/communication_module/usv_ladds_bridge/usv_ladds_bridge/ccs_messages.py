"""CCS 平台的四条报文（算法协议 1109）：编码、桨角转速换算 OSJET、决策会遇记录换 COLTYP、避碰机动换 OSBHV/OSCA；与 ROS 无关。

Each message goes over LaDDS on a topic named after it; its JSON content is
``{"key": "<fields>"}``, the document's ``$KIND,<fields>`` line without the
leading ``$KIND,`` and without the CR LF. The platform sends no replies. The
encoders, the encounter mapping and the avoidance reporter follow the CCS
delivery branch (usv_ccs_bridge), so both send the same messages.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import re

COLTYP, OSBHV, OSCA, OSJET = "COLTYP", "OSBHV", "OSCA", "OSJET"
TOPICS = (COLTYP, OSBHV, OSCA, OSJET)
HEAD_ON, CROSSING, OVERTAKING, OVERTAKEN = "headon", "cross", "overtaking", "overtaken"
ENCOUNTER_KINDS = (HEAD_ON, CROSSING, OVERTAKING, OVERTAKEN)
# OSJET 的方位角（度）、主机转速（%）上限；动力栏是真正的翻斗：100 前进、-100 倒车。
AZIMUTH_LIMIT = 45
POWER_LIMIT = 100
JET_POWER = 100
BEHAVIORS = ("CA", "RV")


# 一条要发给平台的报文：LaDDS 主题名和 content.key 的文本。
@dataclass(frozen=True)
class Message:
    topic: str
    key: str

    # 文档里的写法（$名称,字段），只用于日志。
    @property
    def text(self):
        return f"${self.topic},{self.key}"


def _message(topic, *fields):
    return Message(topic, ",".join(str(field) for field in fields))


# 各目标船的会遇态势：items 为 (目标编号, 态势) 序列。
def encode_collision_types(items):
    items = list(items)
    fields = []
    for number, kind in items:
        if kind not in ENCOUNTER_KINDS:
            raise ValueError(f"unknown encounter kind: {kind!r}")
        fields += [int(number), kind]
    return _message(COLTYP, len(items), *fields)


# 8 个字段，左右各一组 <主机转速>,<动力>,<方位角>,<翻斗>。油门为 [-100, 100] 整数，负为倒车：转速栏发绝对值、
# 动力栏发 -100；方位角 [-45, 45] 度、1 位小数、左正右负；第 4、8 栏已弃用，恒发 0。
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
        azimuths.append(f"{round(float(value), 1) + 0.0:.1f}")
    (left_speed, left_power), (right_speed, right_power) = jets
    return _message(OSJET, left_speed, left_power, azimuths[0], 0, right_speed, right_power, azimuths[1], 0)


def encode_behavior(mode):
    if mode not in BEHAVIORS:
        raise ValueError(f"behaviour must be one of {BEHAVIORS}: {mode!r}")
    return _message(OSBHV, mode)


# 几秒后开始避让、改向角（度，左负右正）、几秒后复航。
def encode_avoidance(start_s, alteration_deg, resume_s):
    if not math.isfinite(alteration_deg) or abs(alteration_deg) > 180.0:
        raise ValueError(f"alteration must be a finite angle within ±180 degrees: {alteration_deg!r}")
    return _message(OSCA, max(0, int(round(start_s))), f"{float(alteration_deg):.1f}", max(0, int(round(resume_s))))


# 一台推进器的 (桨角 弧度, 转速 rpm) 换成 OSJET 的 (油门 %, 方位角 度)。桨角 0 指向船艏、推力转向左舷为正，
# 与 OSJET 的左正右负相同；同一推力的 (桨角 ± π, −转速) 写法先换回桨角在 ±90° 以内，再把方位角限到 ±45°。
def jet_order(angle, rpm, rpm_max):
    if not (math.isfinite(angle) and math.isfinite(rpm) and rpm_max > 0.0):
        raise ValueError("thruster angle, rpm and rpm_max must be finite, rpm_max positive")
    angle = math.atan2(math.sin(angle), math.cos(angle))
    if abs(angle) > math.pi / 2.0:
        angle -= math.copysign(math.pi, angle)
        rpm = -rpm
    throttle = int(round(min(1.0, abs(rpm) / rpm_max) * POWER_LIMIT))
    azimuth = max(-AZIMUTH_LIMIT, min(AZIMUTH_LIMIT, math.degrees(angle)))
    return int(math.copysign(throttle, rpm)) if throttle else 0, round(azimuth, 1) + 0.0


# 航控的左右桨命令换成一条 OSJET。
def jet_message(left_angle, left_rpm, right_angle, right_rpm, left_rpm_max, right_rpm_max):
    left = jet_order(left_angle, left_rpm, left_rpm_max)
    right = jet_order(right_angle, right_rpm, right_rpm_max)
    return encode_jet(left[0], left[1], right[0], right[1])


# 避碰层的会遇局面与 COLTYP 取值；静止物、特殊船、能见度不良没有对应的取值。
_COLREGS_KINDS = {"HEAD_ON": HEAD_ON, "CROSSING_GIVE_WAY": CROSSING, "CROSSING_STAND_ON": CROSSING,
                  "OVERTAKING": OVERTAKING, "OVERTAKEN": OVERTAKEN}
# 决策目标 id 里的编号：0141 目标为 b<批号>，没有批号时为 m<MMSI> 或 i<序号>。
_TARGET_NUMBER = re.compile(r"[a-z]?(\d+)")


# 决策状态里的会遇记录换成 COLTYP 条目 (目标编号, 态势)，按编号排序；没有对应态势或编号的跳过。
def coltyp_items(encounters):
    items = {}
    for record in encounters or ():
        kind = _COLREGS_KINDS.get(record.get("situation"))
        match = _TARGET_NUMBER.fullmatch(str(record.get("id", "")))
        if kind is not None and match is not None:
            items[int(match.group(1))] = kind
    return tuple(sorted(items.items()))


NORMAL, AVOIDING, RESUMING = "NN", "CA", "RV"


# 一条避让机动的上报状态机：新机动报一次 OSCA 和 OSBHV CA；转入回航线、到回归起点或机动结束报一次 OSBHV RV。
class AvoidanceReporter:
    def __init__(self, arrive_distance=60.0, min_speed=0.5):
        self.arrive_distance = float(arrive_distance)
        self.min_speed = float(min_speed)
        self.phase = NORMAL
        self.started = None

    def reset(self):
        self.phase, self.started = NORMAL, None

    # summary 为决策状态的 avoidance 段（可为 None），own 为本船地图坐标 (x, y)，speed 为对地航速（米/秒）。
    def update(self, summary, own, speed):
        out = []
        detail = (summary or {}).get("maneuver_detail") if (summary or {}).get("active") else None
        if detail is None:
            if self.phase == AVOIDING:
                out.append(self._behavior(RESUMING))
            self.phase, self.started = NORMAL, None
            return out
        mode = detail.get("mode", "offset")
        started = detail.get("started")
        if mode == "dwa_return":
            if self.phase == AVOIDING:
                out.append(self._behavior(RESUMING))
            return out
        if started != self.started:
            self.started = started
            out.append(self._avoidance(detail, own, speed))
            out.append(self._behavior(AVOIDING))
            return out
        waypoint = detail.get("waypoint")
        if self.phase == AVOIDING and waypoint and own is not None and self._past(own, waypoint, detail.get("rejoin")):
            out.append(self._behavior(RESUMING))
        return out

    def _past(self, own, waypoint, rejoin):
        dx, dy = own[0] - waypoint[0], own[1] - waypoint[1]
        if math.hypot(dx, dy) <= self.arrive_distance:
            return True
        if rejoin:
            ax, ay = rejoin[0] - waypoint[0], rejoin[1] - waypoint[1]
            return ax * dx + ay * dy > 0.0 and math.hypot(ax, ay) > 1e-6
        return False

    def _avoidance(self, detail, own, speed):
        alteration = float(detail.get("offset_deg") or 0.0)
        waypoint = detail.get("waypoint")
        resume = 0.0
        if waypoint and own is not None:
            pace = max(speed * float(detail.get("speed_factor") or 1.0), self.min_speed)
            resume = math.hypot(waypoint[0] - own[0], waypoint[1] - own[1]) / pace
        return encode_avoidance(0, alteration, resume)

    def _behavior(self, mode):
        self.phase = mode
        return encode_behavior(mode)
