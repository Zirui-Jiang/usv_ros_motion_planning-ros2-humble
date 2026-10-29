"""收包诊断：坐标推测、问题报文日志、接收节点的收包统计。"""

import json
from pathlib import Path

import pytest

from common.geodesy import GeoReference
from usv_ladds_bridge.diagnostics import (
    PAYLOAD_PREVIEW,
    ProblemFile,
    ReceiveReport,
    bad_target_text,
    coordinate_hint,
    payload_preview,
)
from usv_ladds_bridge.ownship import odometry_from_ownship_payload


# 2026-10-28 现场 0211 的航点：Web 墨卡托米，正好是北纬 31°、东经 123°。
MERCATOR_31N_123E = (3632749.14, 13692297.37)


# 在度的范围内不提示；填反、墨卡托米、其他超范围各给一种说法；非数值不猜。
def test_coordinate_hint_explains_common_mistakes():
    assert coordinate_hint(31.0, 123.0) == ""
    assert coordinate_hint(123.0, 31.0) == "（像是纬度、经度填反了）"
    hint = coordinate_hint(*MERCATOR_31N_123E)
    assert "Web 墨卡托" in hint and "纬度 31.000000°、经度 123.000000°" in hint
    assert coordinate_hint(1e9, 1e9) == "（数值远超度的范围，单位不对）"
    assert coordinate_hint(None, 1.0) == ""
    assert coordinate_hint(float("nan"), 500.0) == ""


# 0411 坐标超范围的报错带原值和推测。
def test_ownship_range_error_names_values_and_hint():
    payload = {"latitude": MERCATOR_31N_123E[0], "longitude": MERCATOR_31N_123E[1],
               "speed": 3.0, "heading": 45.0, "angularZ": 0.0}
    with pytest.raises(ValueError, match=r"latitude=3632749\.14, longitude=13692297\.37（像是 Web 墨卡托"):
        odometry_from_ownship_payload(payload, GeoReference(31.0, 123.0))


# 0141 里第一个经纬度无效的目标；全部有效时为空。
def test_bad_target_text_points_at_first_unusable_target():
    good = {"latitude": 31.0, "longitude": 123.0}
    assert bad_target_text({"targets": [good]}) == ""
    text = bad_target_text({"targets": [good, {"latitude": None, "longitude": 1.0},
                                        {"latitude": 3632749.14, "longitude": 13692297.37}]})
    assert text == "targets[1] latitude=None, longitude=1.0"
    text = bad_target_text({"targets": [{"latitude": 3632749.14, "longitude": 13692297.37}]})
    assert text.startswith("targets[0] latitude=3632749.14, longitude=13692297.37（像是 Web 墨卡托")


# 原文压成一行；过长截断；非 UTF-8 字节不报错。
def test_payload_preview_is_one_bounded_line():
    assert payload_preview(b'{\n  "a": 1\n}') == '{ "a": 1 }'
    assert payload_preview("x" * (PAYLOAD_PREVIEW + 5)) == "x" * PAYLOAD_PREVIEW + "…"
    assert payload_preview(b"\xff\xfe") == "��"


# 问题日志：有问题才建文件，每行带时刻和来源节点；目录不可写时只提示一次。
def test_problem_file_is_created_on_first_write(tmp_path):
    warnings = []
    problems = ProblemFile(str(tmp_path / "log"), "usv_ladds_rx", warnings.append)
    assert problems.path.startswith(str(tmp_path / "log"))
    assert not (tmp_path / "log").exists()
    problems.write("第一条")
    problems.write("第二条")
    problems.close()
    lines = Path(problems.path).read_text(encoding="utf-8").splitlines()
    assert [line.split("] ", 2)[2] for line in lines] == ["第一条", "第二条"]
    assert all("] [usv_ladds_rx] " in line for line in lines)
    assert warnings == []

    blocked = tmp_path / "blocked"
    blocked.write_text("不是目录", encoding="utf-8")
    problems = ProblemFile(str(blocked), "usv_ladds_rx", warnings.append)
    problems.write("a")
    problems.write("b")
    assert len(warnings) == 1 and "打不开报文问题日志" in warnings[0]


# 同一主题同一类问题（只差数值）只当场告警一次并写日志；汇总列出各主题收包数，有问题时附最近一包的原因和原文。
def test_receive_report_dedupes_problems_and_summarizes(tmp_path):
    logged = []
    problems = ProblemFile(str(tmp_path), "usv_ladds_rx", logged.append)
    report = ReceiveReport(lambda level, text: logged.append((level, text)), problems)

    for latitude in (3632749.14, 3632750.0):
        report.received("0411")
        report.problem("0411", f"0411 本船数据无效，已丢弃：latitude={latitude}",
                       json.dumps({"latitude": latitude}).encode())
    report.received("0141")
    report.summary(30.0)
    report.received("0141")
    report.summary(30.0)
    report.summary(30.0)
    problems.close()

    assert logged[0] == (
        "warning",
        '0411 本船数据无效，已丢弃：latitude=3632749.14；原文：{"latitude": 3632749.14}'
        f"（问题报文另记在 {problems.path}）",
    )
    assert logged[1:] == [
        ("warning", "近 30 秒收到 LaDDS 报文：0141×1、0411×2（有问题 2 包）"),
        ("warning", '0411 最近一包问题：0411 本船数据无效，已丢弃：latitude=3632750.0；原文：{"latitude": 3632750.0}'),
        ("info", "近 30 秒收到 LaDDS 报文：0141×1"),
    ]
    recorded = [line.split("] ", 2)[2] for line in
                Path(problems.path).read_text(encoding="utf-8").splitlines()]
    assert recorded == [
        '0411 本船数据无效，已丢弃：latitude=3632749.14；原文：{"latitude": 3632749.14}',
        "近 30 秒收到 LaDDS 报文：0141×1、0411×2（有问题 2 包）",
        '0411 最近一包问题：0411 本船数据无效，已丢弃：latitude=3632750.0；原文：{"latitude": 3632750.0}',
    ]
