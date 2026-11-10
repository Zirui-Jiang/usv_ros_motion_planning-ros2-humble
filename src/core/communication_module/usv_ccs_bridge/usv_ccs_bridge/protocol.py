# CCS 测试平台四条报文（COLTYP、OSBHV、OSCA、OSJET）的编码和单位换算；与 ROS 无关。
"""CCS platform messages as they go over LaDDS (algorithm protocol 1109).

Each message has its own LaDDS topic named after it, and its JSON content is
``{"key": "<fields>"}``: the document's ``$KIND,<fields>\\r\\n`` line without
the leading ``$KIND,`` and without the CR LF. The platform sends no replies. Values
keep the protocol's units: degrees (true north, clockwise), knots and seconds.
"""
from dataclasses import dataclass
import math

KNOT = 1852.0 / 3600.0
NAUTICAL_MILE = 1852.0

# COLTYP 会遇态势取值。
HEAD_ON, CROSSING, OVERTAKING, OVERTAKEN = "headon", "cross", "overtaking", "overtaken"
ENCOUNTER_KINDS = (HEAD_ON, CROSSING, OVERTAKING, OVERTAKEN)

# OSJET 的方位角（舵角，度）、主机转速（油门，%）上限。
AZIMUTH_LIMIT = 45
POWER_LIMIT = 100
# OSJET 的动力栏才是真正的翻斗：100 全速前进、0 挡板盖住无推力、-100 全速倒车（2026-10-30 与平台方确认）。平台的主机
# 转速栏不收负值，所以推力分配给出负油门（倒车）时，转速栏发其绝对值、该侧翻斗发 -JET_POWER；其余情况发 JET_POWER。
JET_POWER = 100
# 平台的方位角左正右负（2026-10-30 CCS 测试方反馈），与交付推力分配给出的角度同号；
# 本包自己的舵令（helm、喷口偏转分配、仿冒平台船模）同普通舵右正：平台方位角 = AZIMUTH_SIGN × 舵令。
AZIMUTH_SIGN = -1
# 四条报文的 LaDDS 主题名。
COLTYP, OSBHV, OSCA, OSJET = "COLTYP", "OSBHV", "OSCA", "OSJET"
TOPICS = (COLTYP, OSBHV, OSCA, OSJET)


# 一条要发给平台的报文：LaDDS 主题名和 content.key 的文本（1109 版起末尾不带 CR LF）。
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


# waterjet 控制：8 个字段，左右各一组 <主机转速>,<动力>,<方位角>,<翻斗>。油门取推力分配给出的 [-100, 100]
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
    return _message(OSJET, left_speed, left_power, azimuths[0], 0, right_speed, right_power, azimuths[1], 0)


# 本船行为：CA 为开始避让，RV 为开始复航。
BEHAVIORS = ("CA", "RV")


def encode_behavior(mode):
    if mode not in BEHAVIORS:
        raise ValueError(f"behaviour must be one of {BEHAVIORS}: {mode!r}")
    return _message(OSBHV, mode)


# 本船避让信息：几秒后开始避让、改向角（度，左负右正，是要改的角度而不是改后的航向，1 位小数）、几秒后复航。
def encode_avoidance(start_s, alteration_deg, resume_s):
    if not math.isfinite(alteration_deg) or abs(alteration_deg) > 180.0:
        raise ValueError(f"alteration must be a finite angle within ±180 degrees: {alteration_deg!r}")
    return _message(OSCA, max(0, int(round(start_s))), f"{float(alteration_deg):.1f}", max(0, int(round(resume_s))))
