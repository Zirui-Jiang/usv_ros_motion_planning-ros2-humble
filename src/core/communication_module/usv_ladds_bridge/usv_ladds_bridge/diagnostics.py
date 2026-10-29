"""LaDDS 收包诊断：坐标不是度时给出推测和换算；按主题统计收包与问题包，问题报文原文另记一份日志文件。"""

from __future__ import annotations

from collections import Counter
from datetime import datetime
import math
import os
import re
from typing import Any, Callable, Dict, Mapping, Optional, Tuple


# Web 墨卡托（EPSG:3857）的球半径与坐标绝对值上限，米。
WEB_MERCATOR_RADIUS = 6378137.0
WEB_MERCATOR_LIMIT = math.pi * WEB_MERCATOR_RADIUS
# 接收节点汇总收包数的周期，秒；与 Windows 中继的收发汇总同一节奏。
REPORT_PERIOD_SEC = 30.0
# 日志里的报文原文（压掉空白后）最多保留这么多字符。
PAYLOAD_PREVIEW = 1000
# 判断"同一类问题"时忽略原因里的数值，免得每包坐标不同就各算一类。
_NUMBER = re.compile(r"[-+]?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?")


# 经纬度超出度的范围时推测原因：纬度、经度填反，或填成了 Web 墨卡托米（附换算出的度），便于让发送方改。
def coordinate_hint(latitude: Any, longitude: Any) -> str:
    """Explain out-of-range latitude/longitude values; empty when in range or unexplained."""
    try:
        lat, lon = float(latitude), float(longitude)
    except (TypeError, ValueError):
        return ""
    if not (math.isfinite(lat) and math.isfinite(lon)):
        return ""
    if -90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0:
        return ""
    if -90.0 <= lon <= 90.0 and -180.0 <= lat <= 180.0:
        return "（像是纬度、经度填反了）"
    if abs(lat) <= WEB_MERCATOR_LIMIT and abs(lon) <= WEB_MERCATOR_LIMIT:
        north = math.degrees(math.atan(math.sinh(lat / WEB_MERCATOR_RADIUS)))
        east = math.degrees(lon / WEB_MERCATOR_RADIUS)
        return (f"（像是 Web 墨卡托坐标 EPSG:3857，单位米，换算约为纬度 {north:.6f}°、经度 {east:.6f}°；"
                "协议要求填度）")
    return "（数值远超度的范围，单位不对）"


# 0141 里第一个经纬度无效的目标：序号、原值和推测原因；都有效时返回空串。
def bad_target_text(content: Mapping[str, Any]) -> str:
    """Describe the first target whose latitude/longitude cannot be used."""
    for index, target in enumerate(content.get("targets") or ()):
        if not isinstance(target, Mapping):
            continue
        latitude, longitude = target.get("latitude"), target.get("longitude")
        usable = all(
            isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)
            for value in (latitude, longitude)
        ) and -90.0 <= latitude <= 90.0 and -180.0 <= longitude <= 180.0
        if not usable:
            return (f"targets[{index}] latitude={latitude!r}, longitude={longitude!r}"
                    f"{coordinate_hint(latitude, longitude)}")
    return ""


# 报文原文压掉空白、截到 PAYLOAD_PREVIEW 字符；不是 UTF-8 的字节按替换字符显示。
def payload_preview(payload: Any) -> str:
    """Return one log-friendly line of packet text."""
    if isinstance(payload, (bytes, bytearray)):
        payload = bytes(payload[: PAYLOAD_PREVIEW * 4]).decode("utf-8", errors="replace")
    text = " ".join(str(payload).split())
    return text if len(text) <= PAYLOAD_PREVIEW else text[:PAYLOAD_PREVIEW] + "…"


# 问题报文日志：ROS 日志目录下每天一份 ladds_rx_problems_YYYYMMDD.log，接收节点和航路节点追加写同一份；
# 第一次有问题时才建文件，打不开就只在终端提示一次。
class ProblemFile:
    """Append-only record of rejected inbound LaDDS packets."""

    def __init__(self, directory: str, source: str, warn: Callable[[str], None]) -> None:
        self.path = (
            os.path.join(os.path.expanduser(directory), datetime.now().strftime("ladds_rx_problems_%Y%m%d.log"))
            if directory else ""
        )
        self._source = source
        self._warn = warn
        self._file = None
        self._failed = not self.path

    def write(self, text: str) -> None:
        if self._failed:
            return
        if self._file is None:
            try:
                os.makedirs(os.path.dirname(self.path), exist_ok=True)
                self._file = open(self.path, "a", encoding="utf-8")
            except OSError as error:
                self._failed = True
                self._warn(f"打不开报文问题日志 {self.path}（{error}），问题只在终端提示")
                return
        moment = datetime.now()
        try:
            self._file.write(f"[{moment:%Y-%m-%d %H:%M:%S}.{moment.microsecond // 1000:03d}] "
                             f"[{self._source}] {text}\n")
            self._file.flush()
        except (OSError, ValueError):
            pass

    def close(self) -> None:
        file, self._file = self._file, None
        if file is not None:
            file.close()


# 接收节点的收包统计：每个主题数收到多少包、多少包有问题。同一主题同一类问题（不计数值）第一次出现时立刻告警
# 并写问题日志（带原因和报文原文），之后只计数；每个汇总周期打一行各主题收包数，有问题时再逐个主题附上
# 最近一包问题报文的原因和原文，同样写进问题日志。
class ReceiveReport:
    """Per-topic receive counts plus first-of-kind and periodic problem reports."""

    def __init__(self, log: Callable[[str, str], None], problems: ProblemFile) -> None:
        self._log = log
        self._problems = problems
        self._received: Counter = Counter()
        self._bad: Counter = Counter()
        self._latest: Dict[str, Tuple[str, str]] = {}
        self._kinds = set()
        self._announced_file = False

    def received(self, topic: str) -> None:
        self._received[topic] += 1

    def problem(self, topic: str, text: str, payload: Any) -> None:
        self._bad[topic] += 1
        preview = payload_preview(payload)
        self._latest[topic] = (text, preview)
        kind = (topic, _NUMBER.sub("#", text))
        if kind in self._kinds:
            return
        self._kinds.add(kind)
        where = ""
        if not self._announced_file and self._problems.path:
            self._announced_file = True
            where = f"（问题报文另记在 {self._problems.path}）"
        self._warn(f"{text}；原文：{preview}{where}", f"{text}；原文：{preview}")

    def summary(self, period: float) -> None:
        received, bad, latest = self._received, self._bad, self._latest
        self._received, self._bad, self._latest = Counter(), Counter(), {}
        topics = sorted(set(received) | set(bad))
        if not topics:
            return
        counts = "、".join(
            f"{topic}×{received[topic]}" + (f"（有问题 {bad[topic]} 包）" if bad[topic] else "")
            for topic in topics
        )
        line = f"近 {period:g} 秒收到 LaDDS 报文：{counts}"
        if not bad:
            self._log("info", line)
            return
        self._warn(line)
        for topic in sorted(latest):
            text, preview = latest[topic]
            self._warn(f"{topic} 最近一包问题：{text}；原文：{preview}")

    def _warn(self, text: str, recorded: Optional[str] = None) -> None:
        self._log("warning", text)
        self._problems.write(text if recorded is None else recorded)


__all__ = [
    "PAYLOAD_PREVIEW",
    "REPORT_PERIOD_SEC",
    "ProblemFile",
    "ReceiveReport",
    "bad_target_text",
    "coordinate_hint",
    "payload_preview",
]
