"""算法发布协议 0001、0234、0236、0237、0612 的业务对象。"""
from datetime import datetime
from types import SimpleNamespace

import pytest

from common.geodesy import GeoReference
from usv_ladds_bridge.task_feedback import (describe_abort, make_execution, make_hold_feedback, make_path_feedback, make_permission,
                                            make_platform_status,
                                            make_receipt, make_route_execution, make_trajectory_feedback,
                                            route_remaining, sample_path, track_error)

ORIGIN = GeoReference(30.5, 114.4)
KNOT = 1852.0 / 3600.0


def point(x, y, knots=10.0, point_type=1):
    return SimpleNamespace(x=x, y=y, speed_mps=knots * KNOT, point_type=point_type)


ROUTE = (point(1000.0, 0.0), point(1000.0, 1000.0, 20.0), point(2000.0, 1000.0, 5.0, 6))


def test_receipt_and_execution_field_names_follow_the_document():
    assert make_receipt(True) == {"state": 1} and make_receipt(False) == {"state": 0}
    assert make_execution(False, 2, 3, True, False) == {
        "taskState": 1, "taskType": 2, "taskPointIndex": 3, "trackErrorAlarm": 1, "isAvoidingObstacle": 0,
        "errorInfo": ""}
    assert make_execution(True, 7, 1, False, True)["taskState"] == 2
    # 0211 的 0 修改航路原样报 0。
    assert make_execution(False, 0, 0, False, False)["taskType"] == 0


# 异常结束：taskState 3，errorInfo 带说明；认识的原因换成中文，决策给的细节附在后面，不认识的原样上报。
def test_abnormal_end_reports_state_3_with_error_info():
    failed = make_execution(True, 16, 2, False, False, "靠离泊失败")
    assert (failed["taskState"], failed["errorInfo"]) == (3, "靠离泊失败")
    assert describe_abort("BERTH_FAILED") == "靠离泊失败"
    assert describe_abort("MODULE_RESTART: control restarted; submit a new goal") == (
        "感知或航控模块重启，任务中断：control restarted; submit a new goal")
    assert describe_abort("Navigation decision session changed") == "决策模块重启，任务中断"
    assert describe_abort("something new") == "something new"
    assert describe_abort("") == "任务异常结束（原因未知）"


def test_path_feedback_keeps_point_types_and_speeds():
    feedback = make_path_feedback(ROUTE, 7, 1000, 59.6, ORIGIN, 1234.9)
    assert (feedback["taskType"], feedback["cmdNum"], feedback["platform"]) == (2, 7, 1000)
    assert feedback["pathTrackTime"] == 1234 and feedback["loopCount"] == 1
    assert feedback["totalCount"] == feedback["pathTrackCount"] == 3
    assert feedback["uintCount"] == feedback["uintSeq"] == 1
    last = feedback["pathTrackPoints"][-1]
    assert (last["id"], last["type"], last["speed"], last["precision"]) == (3, 6, 5.0, 60)
    latitude, longitude, _ = ORIGIN.to_geographic(2000.0, 1000.0)
    assert last["latitude"] == pytest.approx(latitude) and last["longitude"] == pytest.approx(longitude)


# 时间航渡的 0236 用轨迹跟踪形式：受理时刻加各点的到达耗时，不限时的点填全 1。
def test_trajectory_feedback_reports_start_time_and_arrival_times():
    route = (SimpleNamespace(x=1000.0, y=0.0, point_type=0, arrive_time=60.4),
             SimpleNamespace(x=1000.0, y=1000.0, point_type=6, arrive_time=None))
    feedback = make_trajectory_feedback(route, 7, 1001, ORIGIN, 1234.9)
    assert (feedback["taskState"], feedback["taskType"], feedback["cmdNum"], feedback["platform"]) == (1, 20, 7, 1001)
    assert feedback["trajectoryTrackTime"] == 1234 and feedback["trajectoryTrackCount"] == 2
    first, last = feedback["trajectoryTrackPoints"]
    assert (first["type"], first["arriveTime"]) == (0, 60) and (last["type"], last["arriveTime"]) == (6, 0xFFFFFFFF)
    latitude, longitude, _ = ORIGIN.to_geographic(1000.0, 1000.0)
    assert last["latitude"] == pytest.approx(latitude) and last["longitude"] == pytest.approx(longitude)
    assert "pathTrackPoints" not in feedback


# 时间航渡的点不带航速（speed_mps 为 0）：各段都按给定的航速估航时。
def test_route_remaining_with_one_speed_for_timed_points():
    route = tuple(SimpleNamespace(x=p.x, y=p.y, speed_mps=0.0) for p in ROUTE)
    remaining = route_remaining(route, 1, 1000.0, 500.0, start=(0.0, 0.0), speed=5.0)
    assert remaining.leg_time == pytest.approx(100.0) and remaining.total_time == pytest.approx(300.0)


# 各段航速取该段终点的航速；总航程从接任务时的船位算起。
def test_route_remaining():
    remaining = route_remaining(ROUTE, 1, 1000.0, 500.0, start=(0.0, 0.0))
    assert remaining.leg == 1
    assert remaining.leg_voyage == pytest.approx(500.0)
    assert remaining.leg_time == pytest.approx(500.0 / (20.0 * KNOT))
    assert remaining.total_voyage == pytest.approx(1500.0)
    assert remaining.total_time == pytest.approx(500.0 / (20.0 * KNOT) + 1000.0 / (5.0 * KNOT))
    assert remaining.progress == 50
    # 到了最后一个点之后序号不越界，完成度不超过 100、不低于 0。
    assert route_remaining(ROUTE, 3, 2000.0, 1000.0, start=(0.0, 0.0)).progress == 100
    assert route_remaining(ROUTE, 0, -5000.0, 0.0, start=(0.0, 0.0)).progress == 0


def test_track_error_measures_distance_from_the_current_leg():
    assert track_error(ROUTE, 1, 1030.0, 500.0) == pytest.approx(30.0)
    # 超过航段两端时量到端点。
    assert track_error(ROUTE, 1, 1000.0, 1100.0) == pytest.approx(100.0)
    assert track_error(ROUTE, 0, 500.0, 40.0, start=(0.0, 0.0)) == pytest.approx(40.0)
    # 第一段没有起点时没法算。
    assert track_error(ROUTE, 0, 500.0, 40.0) is None


def test_sample_path_keeps_both_ends_and_the_limit():
    path = [(float(i), 0.0) for i in range(101)]
    sampled = sample_path(path, limit=20)
    assert len(sampled) == 20 and sampled[0] == path[0] and sampled[-1] == path[-1]
    assert sample_path(path[:5], limit=20) == path[:5]


def test_route_execution_times_are_seconds_of_the_day():
    remaining = route_remaining(ROUTE, 1, 1000.0, 500.0, start=(0.0, 0.0))
    execution = make_route_execution(remaining, datetime(2026, 11, 6, 1, 0, 0), [(0.0, 0.0), (5.0, 5.0)], 20.0, ORIGIN,
                                     1001)
    # 1111 版 0237 第一项是执行平台编码。
    assert list(execution)[0] == "platform" and execution["platform"] == 1001
    assert execution["currentLeg"] == 1 and execution["totalProgress"] == 50
    assert execution["remainVoyage"] == 500 and execution["totalRemainVoyage"] == 1500
    assert execution["arriveTime"] == 3600 + execution["remainTime"]
    assert execution["totalArriveTime"] == 3600 + execution["totalRemainTime"]
    assert execution["count"] == 2 and [item["type"] for item in execution["points"]] == [0, 6]
    assert execution["points"][0]["speed"] == 20.0


# 0612 推进设备权限状态：字段名按 1111 版文档；驾驶模式只有 0、1，控制权 1～7。
def test_permission_report():
    assert make_permission(1001, 0, 6) == {"platform": 1001, "driveMode": 0, "currentPermission": 6}
    for drive_mode, permission in ((2, 6), (0, 0), (0, 8), (1, -1)):
        with pytest.raises(ValueError, match="0612"):
            make_permission(1001, drive_mode, permission)


# 阵位保持形式的 0236；期望艏向不限制时填 361。
def test_hold_feedback():
    feedback = make_hold_feedback(point(1000.0, 0.0), 45.0, 7, 1000, ORIGIN)
    assert (feedback["taskType"], feedback["cmdNum"], feedback["platform"], feedback["expectedHeading"]) == (6, 7, 1000, 45.0)
    latitude, longitude, _ = ORIGIN.to_geographic(1000.0, 0.0)
    assert feedback["expectedLatitude"] == pytest.approx(latitude) and feedback["expectedLongitude"] == pytest.approx(longitude)
    assert make_hold_feedback(point(0.0, 0.0), None, 0, 1000, ORIGIN)["expectedHeading"] == 361


# 0236 的任务状态可指定：0235 终止后发 2（结束），默认 1（执行中）。
def test_feedback_task_state():
    assert make_path_feedback(ROUTE, 7, 1001, 3.0, ORIGIN, 0.0)["taskState"] == 1
    assert make_path_feedback(ROUTE, 7, 1001, 3.0, ORIGIN, 0.0, 2)["taskState"] == 2
    assert make_hold_feedback(point(0.0, 0.0), None, 0, 1001, ORIGIN, 2)["taskState"] == 2


# 0236 的 taskType 由调用方给（前端要求回 0211 下发的编码）；不给时仍是协议 0236 表的 2 / 6。
def test_feedback_task_type_follows_caller():
    assert make_path_feedback(ROUTE, 7, 1001, 3.0, ORIGIN, 0.0)["taskType"] == 2
    assert make_path_feedback(ROUTE, 7, 1001, 3.0, ORIGIN, 0.0, 1, 16)["taskType"] == 16
    assert make_hold_feedback(point(0.0, 0.0), None, 0, 1001, ORIGIN)["taskType"] == 6
    assert make_hold_feedback(point(0.0, 0.0), None, 0, 1001, ORIGIN, 1, 48)["taskType"] == 48


# 0012 平台状态：六个转速字段都按 25.5 × 航速（节）+ 600；只有自主航控报正常，没有错误。
def test_platform_status():
    status = make_platform_status(16.0)
    assert {status[key] for key in ("dieselEngineRPML", "dieselEngineRPMR", "electricMotorRPML",
                                    "electricMotorRPMR", "propellerRPM1", "propellerRPM2")} == {1008}
    assert make_platform_status(0.0)["propellerRPM2"] == 600
    assert make_platform_status(float("nan"))["propellerRPM1"] == 600
    assert status["autoNavigationState"] == 1 and status["LiDARState"] == 0
    assert status["errorNum"] == 0 and status["errorInfo"] == []
