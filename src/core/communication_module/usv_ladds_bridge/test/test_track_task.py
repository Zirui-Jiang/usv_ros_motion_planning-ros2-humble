"""0221 目标跟踪：报文解析、接收主题的配置和分流、0236/0238 报文、目标丢失的状态处理。"""
import json
import math

import pytest

from common.geodesy import GeoReference
from usv_ladds_bridge.config import BridgeConfig, receive_channel
from usv_ladds_bridge.leg_state import LegBook
from usv_ladds_bridge.target_tracks import TrackConverter
from usv_ladds_bridge.task_feedback import (EXECUTION_TRACK_TARGET, TARGET_TRACKING, TASK_FINISHED,
                                            make_track_feedback, make_track_path)
from usv_ladds_bridge.track_task import parse_track

ORIGIN = GeoReference(30.5, 114.4)


def _body(**changes):
    body = dict(taskType=32, batch=7, targetFrom=1, protectTargetId=0, protectTargetFrom=0, maintainDistance=50,
                relativeDirect=180, trackTime=600, berthDirection=0, areasCount=0, areas=[])
    body.update(changes)
    return {key: value for key, value in body.items() if value is not None}


def _parse(**changes):
    return parse_track(json.dumps({"content": _body(**changes)}), ORIGIN)


def test_document_form():
    task = parse_track(json.dumps({"head": {"sendPlatform": 1001, "recvPlatform": 2000}, "content": _body()}), ORIGIN)
    assert task.protocol == "0221" and task.task_type == 32
    assert (task.sender, task.platform, task.travel_id) == (1001, 2000, 0)
    assert not task.guard_on_arrival and not task.timed and task.berth is None
    order = task.track
    assert (order.batch, order.target_from, order.distance, order.bearing, order.duration) == (7, 1, 50.0, 180.0, 600.0)
    # 正后方 50 米：目标船体系里向前 -50、向左 0。
    assert (order.forward, order.left) == (pytest.approx(-50.0), pytest.approx(0.0, abs=1e-9))
    # 跟踪没有固定航点：只有一个占位点。
    assert len(task.points) == 1 and task.warnings == ()


# 相对方位：目标正前方为 0 度、顺时针。右舷正横（90 度）在目标右边，即向左为负。
@pytest.mark.parametrize("bearing, forward, left", [(0, 40, 0), (90, 0, -40), (270, 0, 40), (45, 28.2843, -28.2843)])
def test_relative_bearing_is_clockwise_from_the_target_bow(bearing, forward, left):
    order = _parse(maintainDistance=40, relativeDirect=bearing).track
    assert (order.forward, order.left) == (pytest.approx(forward, abs=1e-3), pytest.approx(left, abs=1e-3))


# directType：没带按相对跟踪；1 为绝对跟踪，方位按真方位（正北为 0、顺时针），偏移换成以正北为船头的北、西，
# 换算与相对跟踪相同；0 和 1 的两条任务内容不同。
def test_direct_type_selects_relative_or_absolute_tracking():
    relative = _parse()
    assert relative.track.direct_type is None and not relative.track.absolute
    assert _parse(directType=0).track.direct_type == 0 and not _parse(directType=0).track.absolute
    absolute = _parse(directType=1, maintainDistance=40, relativeDirect=90)
    assert absolute.track.absolute and absolute.track.direct_type == 1
    # 真方位 90 度：目标正东 40 米，即向北 0、向西 -40。
    assert (absolute.track.forward, absolute.track.left) == (pytest.approx(0.0, abs=1e-9), pytest.approx(-40.0))
    assert absolute.fingerprint != _parse(directType=0, maintainDistance=40, relativeDirect=90).fingerprint


@pytest.mark.parametrize("value", [2, -1, "1", 1.0, True])
def test_invalid_direct_type_is_rejected(value):
    with pytest.raises(ValueError, match="directType"):
        _parse(directType=value)
    with pytest.raises(ValueError, match="clockwise from true north"):
        _parse(directType=1, relativeDirect=400)


# 360 度与 0 度是同一个方位；裸 JSON（不带 content 外壳）也收。
def test_bare_json_and_full_circle():
    task = parse_track(json.dumps(_body(relativeDirect=360)), ORIGIN)
    assert task.track.bearing == 0.0 and not task.wrapped


# 可缺的字段：批号来源按本艇态势，跟踪时长按 0（不限时）；带了 taskId 原样带回。
def test_optional_fields():
    task = _parse(targetFrom=None, trackTime=None, protectTargetId=None, protectTargetFrom=None, berthDirection=None,
                  areasCount=None, areas=None, taskId="T-9")
    assert (task.track.target_from, task.track.duration) == (1, 0.0)
    assert task.echo_task_id == "T-9" and task.warnings == ()


# 本版本不执行的内容只告警、不拒收。
def test_unapplied_fields_warn():
    task = _parse(targetFrom=0, protectTargetId=12, berthDirection=1)
    text = " ".join(task.warnings)
    assert "集群态势" in text and "protectTargetId" in text and "berthDirection" in text


# 禁航区在 0221 是 funcId 4，其余区域只告警。
def test_keepout_areas():
    polygon = []
    for x, y in ((100, 100), (200, 100), (200, 200), (100, 200)):
        latitude, longitude, _ = ORIGIN.to_geographic(x, y)
        polygon.append(dict(areaLongitude=longitude, areaLatitude=latitude))
    task = _parse(areasCount=2, areas=[dict(funcId=4, polygonCount=4, polygon=polygon),
                                       dict(funcId=3, polygonCount=4, polygon=polygon)])
    assert len(task.keepouts) == 1 and len(task.keepouts[0]) == 4
    assert task.keepouts[0][0] == (pytest.approx(100, abs=0.01), pytest.approx(100, abs=0.01))
    assert any("任务区域" in warning for warning in task.warnings)


@pytest.mark.parametrize("changes, message", [
    (dict(taskType=16), "taskType"), (dict(taskType=33), "taskType"), (dict(taskType=None), "taskType"),
    (dict(batch=None), "batch"), (dict(batch=7.0), "batch"), (dict(batch=-1), "batch"), (dict(batch=65536), "batch"),
    (dict(targetFrom=2), "targetFrom"),
    (dict(maintainDistance=None), "maintainDistance"), (dict(maintainDistance=0), "maintainDistance"),
    (dict(maintainDistance=-5), "maintainDistance"), (dict(maintainDistance="50"), "maintainDistance"),
    (dict(maintainDistance=30000), "maintainDistance"),
    (dict(relativeDirect=None), "relativeDirect"), (dict(relativeDirect=-1), "relativeDirect"),
    (dict(relativeDirect=361), "relativeDirect"),
    (dict(trackTime=-1), "trackTime"), (dict(trackTime=70000), "trackTime"),
    (dict(areas=[dict(funcId=4, polygon=[])]), "polygon"),
])
def test_invalid_commands_are_rejected(changes, message):
    with pytest.raises(ValueError, match=message):
        _parse(**changes)


def test_invalid_json_is_rejected():
    with pytest.raises(ValueError, match="invalid 0221 JSON"):
        parse_track("{", ORIGIN)
    with pytest.raises(ValueError):
        parse_track(None, ORIGIN)


# 接收主题：0221 分到 track 通道；不能与其它接收主题重复，也不能出现在通用发送主题里。
def test_receive_topic_configuration():
    config = BridgeConfig.from_mapping({"stop_receive_topic": "0332", "track_receive_topic": "0221"})
    assert receive_channel("0221", config.receive_topic, config.stop_receive_topic,
                           track_topic=config.track_receive_topic) == "track"
    assert receive_channel("0211", config.receive_topic, config.stop_receive_topic,
                           track_topic=config.track_receive_topic) == "route"
    assert BridgeConfig.from_mapping({}).track_receive_topic == ""
    with pytest.raises(ValueError, match="track_receive_topic must be different"):
        BridgeConfig.from_mapping({"terminate_receive_topic": "0235", "track_receive_topic": "0235"})
    with pytest.raises(ValueError, match="track_receive_topic must be different"):
        BridgeConfig.from_mapping({"track_receive_topic": "0211"})
    with pytest.raises(ValueError, match="extra_send_topics"):
        BridgeConfig.from_mapping({"track_receive_topic": "0221", "extra_send_topics": "0001,0221"})


# 1123 版的 0014、0093：各分到自己的通道；不能与其它接收主题重复。0093 的应答发回同一主题，
# 所以只有它可以同时出现在通用发送主题里，0014 不行。
def test_permission_and_param_topics():
    config = BridgeConfig.from_mapping({"stop_receive_topic": "0332", "permission_receive_topic": "0014",
                                        "param_receive_topic": "0093", "extra_send_topics": "0001,0093"})
    assert receive_channel("0014", config.receive_topic, config.stop_receive_topic,
                           permission_topic=config.permission_receive_topic,
                           param_topic=config.param_receive_topic) == "permission"
    assert receive_channel("0093", config.receive_topic, config.stop_receive_topic,
                           permission_topic=config.permission_receive_topic,
                           param_topic=config.param_receive_topic) == "param"
    defaults = BridgeConfig.from_mapping({})
    assert defaults.permission_receive_topic == defaults.param_receive_topic == ""
    with pytest.raises(ValueError, match="param_receive_topic must be different"):
        BridgeConfig.from_mapping({"permission_receive_topic": "0014", "param_receive_topic": "0014"})
    with pytest.raises(ValueError, match="extra_send_topics"):
        BridgeConfig.from_mapping({"permission_receive_topic": "0014", "extra_send_topics": "0014"})


# 0236 的目标跟踪形式：批号、距离、方位原样回；任务类型由调用方给（航路适配器传与 0234 相同的 32）。
def test_track_feedback():
    assert make_track_feedback(7, 50.0, 180.0, 3, 1001) == {
        "taskState": 1, "cmdNum": 3, "platform": 1001, "taskType": TARGET_TRACKING, "batch": 7,
        "maintainDistance": 50.0, "relativeDirect": 180.0}
    finished = make_track_feedback(7, 50.0, 180.0, 4, 1001, TASK_FINISHED, EXECUTION_TRACK_TARGET)
    assert (finished["taskState"], finished["taskType"]) == (2, 32) and "directType" not in finished
    # 0221 带了 directType 才原样带回。
    assert make_track_feedback(7, 50.0, 90.0, 5, 1001, direct_type=1)["directType"] == 1


# 0238：局部路径换成经纬度，最多 5 个点，首尾保留；耗时取整到毫秒，无效时为 0；没有路径时 count 为 0。
def test_track_path():
    path = [(float(x), 2.0 * x) for x in range(50)]
    content = make_track_path(path, 12.6, ORIGIN, 1001)
    assert content["platform"] == 1001 and content["count"] == 5 == len(content["points"])
    assert content["elapsedTime"] == 13
    first = ORIGIN.to_local(content["points"][0]["latitude"], content["points"][0]["longitude"])
    last = ORIGIN.to_local(content["points"][-1]["latitude"], content["points"][-1]["longitude"])
    assert first[:2] == pytest.approx((0.0, 0.0), abs=0.01) and last[:2] == pytest.approx((49.0, 98.0), abs=0.01)
    assert set(content["points"][0]) == {"longitude", "latitude"}
    empty = make_track_path((), math.nan, ORIGIN, 1001)
    assert (empty["count"], empty["points"], empty["elapsedTime"]) == (0, [], 0)


def _status(state, request_id, task_id=3, reason=""):
    return dict(state=state, reason=reason, request_id=request_id, task_id=task_id, current_task_id=task_id,
                modules=dict(decision="session"))


# 决策报 TRACKING 时任务在执行；报 TARGET_LOST 时任务中途结束，原因里带上决策给的说明；时长用完报 GOAL_REACHED 算完成。
def test_leg_book_follows_tracking_states():
    book = LegBook()
    _, record = book.receive(_parse(), "session")
    book.begin_submission(record.request_id)
    book.acknowledge(record.request_id, True, "session", 3, "ACCEPTED", record.generation)
    assert book.observe(_status("TRACKING", record.request_id, reason="FOLLOW: Following the target station")) is None
    assert record.state == "ACTIVE" and book.active is record
    assert book.observe(_status("TARGET_LOST", record.request_id, reason="Target b7 has not been reported for 11 s")) is None
    assert record.state == "ABORTED" and record.reason.startswith("TARGET_LOST: Target b7")
    assert book.active is None

    _, finished = book.receive(_parse(trackTime=5), "session")
    book.begin_submission(finished.request_id)
    book.acknowledge(finished.request_id, True, "session", 4, "ACCEPTED", finished.generation)
    assert book.observe(_status("GOAL_REACHED", finished.request_id, task_id=4)) is finished
    assert finished.state == "COMPLETED"


# 0141 的艏向（正北起顺时针，度）随目标一起换成地图系 yaw；-1 或没带为未知。
def test_converter_passes_the_reported_heading():
    converter = TrackConverter(ORIGIN, hold_unknown=False)

    def target(batch, **fields):
        latitude, longitude, _ = ORIGIN.to_geographic(100.0 * batch, 50.0)
        return dict(batch=batch, latitude=latitude, longitude=longitude, absSpeed=4, absCourse=90, **fields)

    tracks, skipped = converter.convert(dict(count=3, targets=[target(1, heading=90), target(2, heading=-1),
                                                               target(3)]), 10.0)
    assert skipped == 0 and [track["id"] for track in tracks] == ["b1", "b2", "b3"]
    # 艏向 90 度（正东）是地图系 yaw 0。
    assert tracks[0]["heading_known"] and tracks[0]["heading"] == pytest.approx(0.0, abs=1e-9)
    assert not tracks[1]["heading_known"] and not tracks[2]["heading_known"]
