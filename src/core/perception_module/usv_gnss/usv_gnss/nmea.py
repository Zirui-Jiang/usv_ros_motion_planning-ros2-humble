# NMEA 0183 语句解析：校验和、RMC（位置、对地速度、航迹向）与 TRA（双天线艏向、俯仰、横滚）；不依赖 ROS。
"""Parse the NMEA sentences the lab boat's dual-antenna GNSS receiver emits.

Only two sentence types are used: ``RMC`` (any talker, e.g. ``$GNRMC``) for
position, speed and course over ground, and ``TRA`` (any talker: the receiver
has sent both ``$GPTRA`` and ``$GNTRA``) for the heading the two antennas
measure. Every sentence must carry a valid ``*hh`` checksum.
"""
from dataclasses import dataclass
import math
from typing import Optional, Union

# RMC 模式字段（NMEA 2.3 起）里视为有效定位的取值：自主、差分、RTK 浮点、RTK 固定、精密；N 无效、E 推算、M 手动、S 模拟一律不用。
VALID_RMC_MODES = frozenset("ADFRP")
KNOT = 1852.0 / 3600.0


class NmeaError(ValueError):
    """A sentence is malformed, fails its checksum or holds an unusable field."""


# RMC：status 为 A 且模式有效时 valid 为真；速度单位米/秒，航迹向为真北顺时针度，缺字段时为 None。
@dataclass(frozen=True)
class RmcSentence:
    valid: bool
    latitude: Optional[float]
    longitude: Optional[float]
    speed: Optional[float]
    course: Optional[float]
    status: str
    mode: str
    utc_time: str


# TRA：艏向为真北顺时针度（主天线指向从天线的基线方向），quality 为接收机给的解状态。
@dataclass(frozen=True)
class TraSentence:
    heading: float
    pitch: float
    roll: float
    quality: int
    satellites: int
    utc_time: str


# 校验 $...*hh 外壳并返回逗号分隔的字段；校验和为 $ 与 * 之间所有字符的异或。
def split_sentence(line: str) -> list:
    text = line.strip()
    if not text.startswith("$"):
        raise NmeaError("sentence does not start with $")
    body, star, checksum = text[1:].partition("*")
    if not star or len(checksum) != 2:
        raise NmeaError("sentence has no *hh checksum")
    try:
        expected = int(checksum, 16)
    except ValueError as error:
        raise NmeaError("checksum is not hexadecimal") from error
    actual = 0
    for character in body:
        actual ^= ord(character)
    if actual != expected:
        raise NmeaError(f"checksum mismatch: computed {actual:02X}, sentence says {checksum.upper()}")
    return body.split(",")


# 解析一条语句；不认识的语句类型返回 None，格式错误抛 NmeaError。
def parse_sentence(line: str) -> Union[RmcSentence, TraSentence, None]:
    fields = split_sentence(line)
    kind = fields[0][2:] if len(fields[0]) == 5 else ""
    if kind == "RMC":
        return _parse_rmc(fields)
    if kind == "TRA":
        return _parse_tra(fields)
    return None


def _parse_rmc(fields):
    if len(fields) < 12:
        raise NmeaError(f"RMC has {len(fields)} fields, expected at least 12")
    status = fields[2].strip().upper()
    mode = fields[12].strip().upper() if len(fields) > 12 else ""
    speed = _optional_float(fields[7], "RMC speed")
    course = _optional_float(fields[8], "RMC course")
    latitude = _coordinate(fields[3], fields[4], 2, "NS")
    longitude = _coordinate(fields[5], fields[6], 3, "EW")
    valid = (status == "A" and (not mode or mode in VALID_RMC_MODES)
             and latitude is not None and longitude is not None)
    return RmcSentence(valid, latitude, longitude, None if speed is None else speed * KNOT,
                       course, status, mode, fields[1].strip())


def _parse_tra(fields):
    if len(fields) < 7:
        raise NmeaError(f"GPTRA has {len(fields)} fields, expected at least 7")
    values = [_optional_float(fields[index], name) for index, name in
              ((2, "TRA heading"), (3, "TRA pitch"), (4, "TRA roll"))]
    try:
        quality = int(fields[5]) if fields[5].strip() else 0
        satellites = int(fields[6]) if fields[6].strip() else 0
    except ValueError as error:
        raise NmeaError("GPTRA quality or satellite count is not an integer") from error
    heading, pitch, roll = (0.0 if value is None else value for value in values)
    return TraSentence(heading % 360.0, pitch, roll, quality, satellites, fields[1].strip())


def _optional_float(text, name):
    text = text.strip()
    if not text:
        return None
    try:
        value = float(text)
    except ValueError as error:
        raise NmeaError(f"{name} is not a number: {text!r}") from error
    if not math.isfinite(value):
        raise NmeaError(f"{name} is not finite")
    return value


# ddmm.mmmm / dddmm.mmmm 加半球字母换成带符号的度；字段为空时返回 None。
def _coordinate(text, hemisphere, degree_digits, letters):
    text, hemisphere = text.strip(), hemisphere.strip().upper()
    if not text:
        return None
    if hemisphere not in letters or len(text.split(".")[0]) != degree_digits + 2:
        raise NmeaError(f"bad coordinate {text!r} {hemisphere!r}")
    try:
        degrees, minutes = int(text[:degree_digits]), float(text[degree_digits:])
    except ValueError as error:
        raise NmeaError(f"bad coordinate {text!r}") from error
    if not 0.0 <= minutes < 60.0:
        raise NmeaError(f"coordinate minutes out of range: {text!r}")
    value = degrees + minutes / 60.0
    if value > (90.0 if degree_digits == 2 else 180.0):
        raise NmeaError(f"coordinate out of range: {text!r}")
    return -value if hemisphere == letters[1] else value
