# 0093 规划参数查询/控制（1123 版）：报文按协议示例的整数单位，与决策避碰参数之间的换算和应答编码。
import json

import pytest

from usv_ladds_bridge.planning_params import (APPLIED, FIELDS, INVALID, PARAMETERS, QUERY, REJECTED, SET,
                                              content_key, make_reply, parse_effective, parse_request, reply_key,
                                              to_parameters)

# 协议文档里的示例帧（设置）。
EXAMPLE = dict(platform=1001, paramOp=1, avoidSwitch=1, visibilityMode=0, ruleMode=1, safetyDistance=3704,
               preferredMargin=1015, actionLead=60, avoidRange=20000, targetTimeout=50, tcpaGate=900, dcpaFactor=15,
               passMarginTime=30, returnAngle=250, applyState=0)
# 决策当前生效的参数（主目录默认值附近）。
CURRENT = dict(enabled=True, restricted_visibility=False, colregs_enabled=True, safety_distance=20.0,
               sda_maneuver_margin=0.274, dwa_action_lead=-1.0, consider_range=2500.0, target_timeout=2.0,
               encounter_tcpa=120.0, encounter_dcpa_factor=1.5, dwa_pass_margin_time=5.0, dwa_return_angle_deg=25.0)


def _text(**content):
    return json.dumps({"head": {"sendPlatform": 1000, "recvPlatform": 1001}, "content": content})


def test_fields_follow_the_protocol_order():
    assert [field.key for field in FIELDS] == [
        "avoidSwitch", "visibilityMode", "ruleMode", "safetyDistance", "preferredMargin", "actionLead", "avoidRange",
        "targetTimeout", "tcpaGate", "dcpaFactor", "passMarginTime", "returnAngle"]
    assert set(PARAMETERS) == set(CURRENT)


# 示例帧按整数单位换算：3704 → 370.4 米、50 → 5.0 秒、15 → 1.5 倍、250 → 25.0 度；理想通过富余 101.5 米换成系数。
def test_example_set_frame_converts_to_avoidance_parameters():
    request = parse_request(_text(**EXAMPLE))
    assert (request.platform, request.operation, request.error, request.sender) == (1001, SET, "", 1000)
    changes = to_parameters(request.values, CURRENT)
    assert changes == pytest.approx(dict(
        enabled=True, restricted_visibility=False, colregs_enabled=True, safety_distance=370.4,
        sda_maneuver_margin=101.5 / 370.4, dwa_action_lead=60.0, consider_range=20000.0, target_timeout=5.0,
        encounter_tcpa=900.0, encounter_dcpa_factor=1.5, dwa_pass_margin_time=30.0, dwa_return_angle_deg=25.0))
    assert type(changes["enabled"]) is bool and type(changes["safety_distance"]) is float


# 没带、全 1（1 字节 255、2 字节 65535）的字段保持原值；只带 preferredMargin 时按当前要求净距换算。
def test_unset_fields_keep_their_values():
    request = parse_request(_text(paramOp=1, avoidSwitch=255, safetyDistance=65535, preferredMargin=100,
                                  actionLead=-1, dcpaFactor=255))
    assert request.values == {"preferredMargin": 100, "actionLead": -1}
    changes = to_parameters(request.values, CURRENT)
    assert changes == pytest.approx({"sda_maneuver_margin": 10.0 / 20.0, "dwa_action_lead": -1.0})


@pytest.mark.parametrize("content, message", [
    (dict(paramOp=2), "paramOp"),
    (dict(paramOp=True), "paramOp"),
    (dict(paramOp=1, safetyDistance=49), "safetyDistance 49 is out of"),
    (dict(paramOp=1, returnAngle=900), "returnAngle 900 is out of"),
    (dict(paramOp=1, actionLead=-2), "actionLead -2 is out of"),
    (dict(paramOp=1, avoidSwitch=2), "avoidSwitch 2 is out of"),
    (dict(paramOp=1, dcpaFactor=1.5), "dcpaFactor must be an integer"),
    (dict(paramOp=1, avoidRange="20000"), "avoidRange must be an integer"),
])
def test_invalid_set_frames_report_an_error(content, message):
    request = parse_request(_text(**content))
    assert message in request.error and request.values == {}


# 查询帧不看其余字段（哪怕超范围）；paramOp 没带按查询；整值浮点也收。JSON 本身解不开时抛异常。
def test_query_frames_and_lenient_numbers():
    request = parse_request(_text(paramOp=0, safetyDistance=1))
    assert (request.operation, request.values, request.error) == (QUERY, {}, "")
    assert parse_request(json.dumps({"platform": 1001})).operation == QUERY
    assert parse_request(_text(paramOp=1, tcpaGate=900.0)).values == {"tcpaGate": 900}
    with pytest.raises(ValueError):
        parse_request("{")


# 应答按协议顺序给全部字段的当前生效值（整数单位），时机门关着报 -1，最后是 applyState。
def test_reply_uses_protocol_units_and_order():
    reply = make_reply(1001, QUERY, CURRENT, APPLIED)
    assert list(reply) == ["platform", "paramOp"] + [field.key for field in FIELDS] + ["applyState"]
    assert reply == dict(platform=1001, paramOp=0, avoidSwitch=1, visibilityMode=0, ruleMode=1, safetyDistance=200,
                         preferredMargin=55, actionLead=-1, avoidRange=2500, targetTimeout=20, tcpaGate=120,
                         dcpaFactor=15, passMarginTime=5, returnAngle=250, applyState=0)
    applied = dict(CURRENT, **to_parameters(parse_request(_text(**EXAMPLE)).values, CURRENT))
    echoed = make_reply(1001, SET, applied, APPLIED)
    assert {key: echoed[key] for key in EXAMPLE if key not in ("applyState",)} == {
        key: value for key, value in EXAMPLE.items() if key != "applyState"}
    assert make_reply(1001, SET, None, REJECTED) == {"platform": 1001, "paramOp": 1, "applyState": 2}
    assert make_reply(1001, QUERY, None, INVALID)["applyState"] == 3


# 决策给的当前值：服务应答的文本、导航状态里的字典都收；缺项或不是数时当作不知道。
def test_effective_parameters():
    assert parse_effective(json.dumps(CURRENT)) == CURRENT
    assert parse_effective(CURRENT) == CURRENT
    assert parse_effective(dict(CURRENT, consider_range="far")) is None
    assert parse_effective({key: value for key, value in CURRENT.items() if key != "enabled"}) is None
    assert parse_effective("not json") is None and parse_effective(None) is None


# 收到的帧去掉 head 后与发出的应答比对：同样的内容得到同样的一行。
def test_content_key_matches_the_reply_key():
    reply = make_reply(1001, QUERY, CURRENT, APPLIED)
    wrapped = json.dumps({"head": {"sendPlatform": 1001, "packageSeq": 9}, "content": reply})
    assert content_key(wrapped) == reply_key(reply) == content_key(json.dumps(reply))
    assert content_key("[") is None and content_key("[1]") is None
