# 验证适配节点终端里的中文提示：舵令方向、会遇类型、避让上报说明、机动描述和一行状态摘要。
"""Chinese console text of the CCS adapter."""
from usv_ccs_bridge.console import (command_text, encounter_detail_text, encounter_short_text, encounter_text,
                                    maneuver_text, report_text, review_failure_text, rudder_text, status_line)

# 2026-10-26 联调时决策日志里的会遇记录。
STAND_ON = dict(id="b1", situation="CROSSING_STAND_ON", role="STAND_ON", since=1793000604.6, bearing_deg=111.9,
                sector="left_abeam")


# 舵令右正，零舵不写方向。
def test_rudder_sides():
    assert rudder_text(5) == "左 5.0°"
    assert rudder_text(-12.4) == "右 12.4°"
    assert rudder_text(0) == "0°"
    assert rudder_text(-0.04) == "0°"


# $OSJET 指令：两台同令只写一份；差速分配时油门分左右舷写，方位角为 0。
def test_command_text():
    assert command_text(dict(power=[62, 62], azimuth=[-3.0, -3.0])) == "油门 62%，方位角 右 3.0°"
    assert command_text(dict(power=[62, 51], azimuth=[0.0, 0.0])) == "油门 左舷 62%、右舷 51%，方位角 0°"
    assert command_text(dict(power=[10, -12], azimuth=[-2.0, 1.5])) == \
        "油门 左舷 10%、右舷 -12%，方位角 左舷 右 2.0°、右舷 左 1.5°"
    assert command_text(dict()) == "油门 0%，方位角 0°"


# 会遇类型用平台编号译成中文，未知类型原样保留。
def test_encounter_names():
    assert encounter_text([(1, "cross"), (2, "headon")]) == "1 号交叉、2 号对遇"
    assert encounter_text([(3, "weird")]) == "3 号weird"
    assert encounter_text([]) == "无目标"


# $OSCA 的三个字段与 $OSBHV 的行为都能译出；不认识的报文返回空串。
def test_report_lines():
    assert report_text("$OSCA,0,55.0,667") == "避让：0 秒后开始，改向右 55°，预计 667 秒后复航"
    assert report_text("$OSCA,0,-20,30") == "避让：0 秒后开始，改向左 20°，预计 30 秒后复航"
    assert report_text("$OSCA,0,0,120") == "避让：0 秒后开始，保持航向，预计 120 秒后复航"
    assert report_text("$OSBHV,CA") == "开始避让"
    assert report_text("$OSBHV,RV") == "开始复航"
    assert report_text("$OSJET,57,1.0,0,57,1.0,0") == ""
    assert report_text("$OSCA,x,y,z") == ""


# 机动描述：偏出方向按横向偏移的符号（负为右舷），平行航线、回航、减速各有说法。
def test_maneuver_descriptions():
    assert maneuver_text(dict(mode="offset", offset_deg=55.0, lateral=-1190.0, speed_factor=1.0)) == \
        "向右偏出航线 1190 米（改向 55°）"
    assert maneuver_text(dict(mode="offset", offset_deg=0.0, lateral=300.0, speed_factor=0.5)) == \
        "在航线左侧 300 米平行航行，减速到 0.5 倍"
    assert maneuver_text(dict(mode="offset", offset_deg=0.0, lateral=0.0, speed_factor=0.25)) == "沿原航线，减速到 0.25 倍"
    assert maneuver_text(dict(mode="dwa_return")) == "回到原航线"
    assert maneuver_text(None) == ""


def _status(**changes):
    status = dict(connected=True, platform="127.0.0.1:13145", ready_pending=False, state_source="dds", scene=1,
                  started=True, ended=False, own=dict(x=0.0, y=0.0, heading=87.0, knots=15.9), odom_age=0.4,
                  orders=dict(task="tracking", power=[62, 62], azimuth=[-3.0, -3.0], heading=90.0, knots=16.0),
                  avoidance=dict(phase="NN"), reply_errors=0, last_error="", odom_timeout=3.0,
                  require_scenario_start=True)
    status.update(changes)
    return status


# 跟踪航线时：连接、场景、本船、期望值、油门和方位角都在一行里。
def test_status_line_while_tracking():
    line = status_line(_status())
    assert line == ("状态 | 平台：已连接 | 场景 1：进行中 | 本船：艏向 87.0° 航速 15.9 节（0411 0.4 秒前） | "
                    "任务：跟踪航线，期望艏向 90.0° 航速 16.0 节 | 指令：油门 62%，方位角 右 3.0°")


# 还没连上、场景未开始、等任务、0411 过期、平台拒收，各自给出提示。
def test_status_line_other_states():
    assert "平台：未连接（127.0.0.1:13145，重试中）" in status_line(_status(connected=False))
    assert "平台：已连接，等导航栈就绪后发 $READY" in status_line(_status(ready_pending=True))
    assert "场景 1：未开始（等 @BGNSC）" in status_line(_status(started=False))
    assert "场景 1：未开始（等 @SCOS）" in status_line(_status(started=False, require_scenario_start=False))
    assert "场景 1：已结束" in status_line(_status(started=False, ended=True))
    assert "场景：未收到场景信息" in status_line(_status(scene=0, started=False))
    assert "任务：等待航线任务（前端下发 0211），不发舵令车钟" in status_line(
        _status(orders=dict(task="waiting", waiting_for_task=True)))
    assert "本船：未收到 0411" in status_line(_status(own=None, odom_age=None, orders=None))
    assert "已过期，停发指令" in status_line(_status(odom_age=5.2))
    assert "平台拒收 2 次（最近：$OSJET: ERR_FIELD）" in status_line(_status(reply_errors=2,
                                                                         last_error="$OSJET: ERR_FIELD"))
    assert "任务：未连上平台，暂不控制" in status_line(_status(connected=False, orders=None))


# 握手归其他系统时不报场景；回执按类型列出成功、失败次数。
def test_status_line_without_handshake():
    line = status_line(_status(handshake=False, scene=0, replies=dict(OSJET=dict(ok=120, failed=1),
                                                                         OSBHV=dict(ok=1, failed=0))))
    assert line == ("状态 | 平台：已连接 | 本船：艏向 87.0° 航速 15.9 节（0411 0.4 秒前） | "
                    "任务：跟踪航线，期望艏向 90.0° 航速 16.0 节 | 指令：油门 62%，方位角 右 3.0° | "
                    "回执（成功/失败）：OSBHV 1/0、OSJET 120/1")


# 避碰摘要：目标数、国标风险等级、避让中的机动和紧急状态。
def test_status_line_avoidance():
    summary = dict(enabled=True, targets=2, gb_level="COLLISION_RISK", active=True,
                   maneuver_detail=dict(mode="offset", offset_deg=55.0, lateral=-1190.0, speed_factor=1.0))
    line = status_line(_status(avoidance=dict(phase="CA")), summary)
    assert line.endswith("避碰：目标 2 条，存在碰撞危险，避让中：向右偏出航线 1190 米（改向 55°）")
    calm = status_line(_status(), dict(enabled=True, targets=0, gb_level="NO_RISK", active=False))
    assert calm.endswith("避碰：目标 0 条，无碰撞危险")
    urgent = status_line(_status(), dict(enabled=True, targets=1, emergency=True, takeover_request=True))
    assert urgent.endswith("避碰：目标 1 条，紧急处置，请求人工接管")
    assert status_line(_status(), dict(enabled=False)).endswith("避碰：未启用")
    assert status_line(_status(), dict(enabled=True, safety_distance=1389.0, targets=0)).endswith(
        "避碰：安全会遇距离 0.75 海里，目标 0 条")
    passed = status_line(_status(avoidance=dict(phase="CA")),
                         dict(enabled=True, targets=1, gb_level="NO_RISK", active=True, encounters=[STAND_ON],
                              maneuver_detail=dict(mode="offset", offset_deg=0.0, lateral=0.0, speed_factor=0.5)))
    assert passed.endswith("避碰：目标 1 条，无碰撞危险，会遇：b1 交叉（本船直航），避让中：沿原航线，减速到 0.5 倍")


# 会遇记录：局面与规则、本船责任、进入会遇时的方位（左舷为正）和扇区；简称用于状态摘要。
def test_encounter_records():
    assert encounter_detail_text(STAND_ON) == ("目标 b1：交叉相遇（规则 17），本船为直航船（保向保速，对方不让路时可独自行动）；"
                                               "进入会遇时目标在左舷 112°（左正横区）")
    give_way = dict(id="b2", situation="CROSSING_GIVE_WAY", role="GIVE_WAY", bearing_deg=-40.0, sector="right_crossing")
    assert encounter_detail_text(give_way) == "目标 b2：交叉相遇（规则 15），本船为让路船；进入会遇时目标在右舷 40°（右舷交叉区）"
    head_on = dict(id="3", situation="HEAD_ON", role="GIVE_WAY", bearing_deg=0.2, sector="head_on")
    assert encounter_detail_text(head_on).endswith("进入会遇时目标在正前方（对遇区）")
    assert encounter_detail_text(dict(id="s", situation="STATIC", role="NONE", bearing_deg=10.0)) == "目标 s：静止目标"
    assert encounter_short_text(STAND_ON) == "b1 交叉（本船直航）"
    assert encounter_short_text(dict(id="x", situation="NEW_KIND")) == "x NEW_KIND"


# 独立安全复核的失败原因译成中文。
def test_review_failures():
    assert review_failure_text("target clearance 99.54 m < 100 m") == "与目标净距 99.54 米，小于碰撞净距 100 米"
    assert review_failure_text("terminal braking clearance 12.00 m < 100 m") == "终点制动段与目标净距 12 米，小于碰撞净距 100 米"
    assert review_failure_text("stale targets ['b1']") == "目标数据过期 ['b1']"
    assert review_failure_text("yaw rate limit") == "转艏角速度超限"
    assert review_failure_text("something new") == "something new"
