"""0093 规划参数查询/控制（算法协议 1123 新增）：报文字段与决策避碰参数之间的换算，应答的编码；与 ROS 无关。

报文数值一律按协议示例用 UDP 表的整数单位（2026-11-24 用户定）：safetyDistance 3704 即 370.4 米、
dcpaFactor 15 即 1.5 倍、returnAngle 250 即 25.0 度、targetTimeout 50 即 5.0 秒。应答也用同样的单位。
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from typing import Mapping, Optional

from .route_task import _load_task

# paramOp：0 查询当前生效值，1 设置参数。
QUERY, SET = 0, 1
# applyState：0 已生效；1 已记录、下次启动生效（本系统不用）；2 校验失败、整帧拒绝；3 字段超出范围或编码非法。
APPLIED, RECORDED, REJECTED, INVALID = 0, 1, 2, 3


# 一个报文字段：parameter 为对应的决策避碰参数（不带 collision_avoidance. 前缀），preferredMargin 没有直接对应的参数
# （为空串，按 sda_maneuver_margin × safety_distance 换算）；报文值 ÷ divisor 得工程量；low～high 为报文单位的取值范围；
# unset 为“全 1”（1 字节 255、2 字节 65535），和没带一样表示保持原值；flag 为 0/1 开关。
@dataclass(frozen=True)
class ParamField:
    key: str
    parameter: str
    divisor: int
    low: int
    high: int
    unset: int
    flag: bool = False


# 按协议顺序。actionLead 有符号，-1 表示不开时机门（对应 dwa_action_lead 为负），它的“全 1”按 65535 认。
FIELDS = (
    ParamField("avoidSwitch", "enabled", 1, 0, 1, 255, flag=True),
    ParamField("visibilityMode", "restricted_visibility", 1, 0, 1, 255, flag=True),
    ParamField("ruleMode", "colregs_enabled", 1, 0, 1, 255, flag=True),
    ParamField("safetyDistance", "safety_distance", 10, 50, 20000, 65535),
    ParamField("preferredMargin", "", 10, 0, 20000, 65535),
    ParamField("actionLead", "dwa_action_lead", 1, -1, 600, 65535),
    ParamField("avoidRange", "consider_range", 1, 100, 65000, 65535),
    ParamField("targetTimeout", "target_timeout", 10, 1, 250, 65535),
    ParamField("tcpaGate", "encounter_tcpa", 1, 1, 3600, 65535),
    ParamField("dcpaFactor", "encounter_dcpa_factor", 10, 10, 99, 255),
    ParamField("passMarginTime", "dwa_pass_margin_time", 1, 0, 600, 65535),
    ParamField("returnAngle", "dwa_return_angle_deg", 10, 1, 899, 65535),
)
# 应答里要用到的决策参数（决策 navigation/avoidance_parameters 服务返回的就是这些）。
PARAMETERS = tuple(field.parameter for field in FIELDS if field.parameter) + ("sda_maneuver_margin",)


# 一帧 0093：platform 执行平台编码（没带为 None）；operation 为 QUERY 或 SET；values 为设置帧里带了、且不是全 1 的字段
# （报文单位的整数）；error 非空表示帧不合法（字段超范围、不是整数、paramOp 不认识），应答 applyState 3、什么都不改。
@dataclass(frozen=True)
class ParamRequest:
    """One 0093 planning-parameter query or set frame."""

    platform: Optional[int]
    operation: int
    values: dict
    error: str = ""
    sender: Optional[int] = None


# 0093 解析。JSON 本身解不开时抛 ValueError（调用方照样回 applyState 3）；paramOp 没带按查询。查询帧不看其余字段。
# 数值须是整数（3704.0 这种整值浮点也收），开关只认 0、1。
def parse_request(text: str) -> ParamRequest:
    """Parse one 0093 frame; field problems are reported in ``error``."""
    if not isinstance(text, str):
        raise ValueError("0093 frame must be JSON text")
    content, head, _ = _load_task(text, "0093")
    sender = head.get("sendPlatform") if head is not None else None
    platform = content.get("platform")
    if platform is not None and type(platform) is not int:
        platform = None
    operation = content.get("paramOp", QUERY)
    if operation not in (QUERY, SET) or type(operation) is not int:
        return ParamRequest(platform, QUERY, {}, f"paramOp must be 0 (query) or 1 (set), got {operation!r}", sender)
    if operation == QUERY:
        return ParamRequest(platform, QUERY, {}, "", sender)
    values = {}
    for field in FIELDS:
        raw = content.get(field.key)
        if raw is None:
            continue
        number = _integer(raw)
        if number is None:
            return ParamRequest(platform, SET, {}, f"{field.key} must be an integer, got {raw!r}", sender)
        if number == field.unset:
            continue
        if not field.low <= number <= field.high:
            return ParamRequest(platform, SET, {}, (
                f"{field.key} {number} is out of [{field.low}, {field.high}] (unit 1/{field.divisor})"), sender)
        values[field.key] = number
    return ParamRequest(platform, SET, values, "", sender)


# 设置帧的字段换成决策避碰参数的改动（工程量）。current 为当前生效的参数（PARAMETERS 全集）：preferredMargin（理想通过富余，
# P − R，米）换成 sda_maneuver_margin = 富余 ÷ 要求净距，要求净距取同一帧里的 safetyDistance，没带时取当前值。
def to_parameters(values: Mapping[str, int], current: Mapping[str, float]) -> dict:
    changes = {}
    for field in FIELDS:
        if field.key not in values or not field.parameter:
            continue
        raw = values[field.key]
        changes[field.parameter] = bool(raw) if field.flag else raw / field.divisor
    if "preferredMargin" in values:
        safety = float(changes.get("safety_distance", current["safety_distance"]))
        changes["sda_maneuver_margin"] = values["preferredMargin"] / 10 / safety
    return changes


# 0093 应答：全部字段按协议顺序给出当前生效值，最后是 applyState。effective 为当前生效的决策参数，不知道（决策没回）时
# 为 None，只带 platform、paramOp、applyState。
def make_reply(platform: int, operation: int, effective: Optional[Mapping[str, object]], apply_state: int) -> dict:
    reply = {"platform": int(platform), "paramOp": int(operation)}
    if effective is not None:
        for field in FIELDS:
            if field.flag:
                reply[field.key] = int(bool(effective[field.parameter]))
                continue
            if field.parameter:
                value = float(effective[field.parameter])
            else:
                value = float(effective["sda_maneuver_margin"]) * float(effective["safety_distance"])
            if field.key == "actionLead" and value < 0.0:
                reply[field.key] = -1
            else:
                reply[field.key] = int(round(value * field.divisor))
    reply["applyState"] = int(apply_state)
    return reply


# 决策给出的当前生效参数（服务应答的 effective_json 文本，或导航状态里 avoidance.parameters 那个字典）整理成参数字典；
# 缺项或不是数时返回 None（当作不知道当前值）。
def parse_effective(value) -> Optional[dict]:
    if isinstance(value, str):
        try:
            value = json.loads(value)
        except ValueError:
            return None
    data = value
    if not isinstance(data, dict) or any(key not in data for key in PARAMETERS):
        return None
    for key in PARAMETERS:
        value = data[key]
        if isinstance(value, bool):
            continue
        if not isinstance(value, (int, float)) or not math.isfinite(value):
            return None
    return {key: data[key] for key in PARAMETERS}


# 一帧报文的业务内容（有 content 外壳时去掉 head）按键排序压成一行，用来认出收到的是不是自己发过的应答；解不开时返回 None。
def content_key(text: str) -> Optional[str]:
    try:
        root = json.loads(text)
    except (TypeError, ValueError):
        return None
    if not isinstance(root, dict):
        return None
    return reply_key(root["content"] if "content" in root else root)


# 应答（业务内容）压成与 content_key 同样格式的一行。
def reply_key(content) -> str:
    return json.dumps(content, ensure_ascii=False, sort_keys=True, separators=(",", ":"))


# 报文里的整数：int 原样，整值浮点转 int，其余（布尔、字符串、小数）返回 None。
def _integer(value) -> Optional[int]:
    if type(value) is int:
        return value
    if type(value) is float and math.isfinite(value) and value == int(value):
        return int(value)
    return None
