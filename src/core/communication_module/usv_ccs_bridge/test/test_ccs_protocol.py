# 验证 CCS 协议 109 版报文的分帧、解析与编码，样例取自协议文档。
import pytest

from usv_ccs_bridge import protocol as p


def test_split_lines_keeps_the_unfinished_tail():
    lines, rest = p.split_lines(b"@BGNSC,9\r\n@DATA100,36,24.1,118.1,1.0,2.0,3.0,0.00\r\n@ENDS")
    assert lines == ["@BGNSC,9", "@DATA100,36,24.1,118.1,1.0,2.0,3.0,0.00"]
    assert rest == b"@ENDS"


def test_document_examples_decode():
    info = p.decode("@SCINFO,1,3,30,2,1000")
    assert info == p.ScenarioInfo(1, 3, 30.0, 2.0, 1000)
    # 109 版格式行只有 4 个字段。
    assert p.decode("@SCINFO,1,3,30,2").response_ms is None
    own = p.decode("@SCOS,24.12345678,118.12345678,270.0,270.0,12.1,0.00,127.5,34.7")
    assert (own.heading, own.speed_knots, own.length, own.beam) == (270.0, 12.1, 127.5, 34.7)
    char = p.decode("@OSCHAR,test002,OSTEL|OSRUD|OSAP,1,1")
    assert char.modes == ("OSTEL", "OSRUD", "OSAP") and (char.engines, char.rudders) == (1, 1)
    target = p.decode("@SCTS,1,35.12345678,120.12345678,324.1,235.4,12.3,134.3,23.4,234.1,1,0.51,2.05,12.2,324.1")
    assert (target.number, target.length, target.dcpa_nm, target.tcpa_min) == (1, 134.3, 0.51, 2.05)
    data = p.decode("@DATA100,36,24.12345678,-118.12345678,12.3,310.4,270.3,-5.23")
    assert (data.stamp_ms, data.longitude, data.rot_deg_per_min) == (36, -118.12345678, -5.23)
    other = p.decode("@DATA200,36,2,-35.12345678,-120.12345678,324.1,235.4,12.3,234.1,1853.3,952.6,123.4,12.2,324.1")
    assert (other.number, other.course, other.speed_knots) == (2, 235.4, 12.3)
    assert p.decode("@WTREQ,COLTYP") == p.WaitRequest("COLTYP")
    assert p.decode("@BGNSC,9") == p.SceneEvent("BGNSC", 9)
    assert p.decode("@READY,1,101,") == p.Reply("READY", True, "", ("101",))
    assert p.decode("@OSRUD,0,ERR_xxx") == p.Reply("OSRUD", False, "ERR_xxx")
    assert p.decode("@OSJET,1,") == p.Reply("OSJET", True, "")
    assert isinstance(p.decode("@DATA101,36,AP,350.1,0,0.0,0,0.0,FAH,105.0,1.3,STOP,0.0,1.3,0,0"), p.Line)


# 文档示例里混有分号和省略号；百分比项按数值排序，档位名项不进百分比表。
def test_speed_table_tolerates_the_document_example():
    table = p.decode("@SPDTB,OSAZM,10,100=15.2,80=14.1,60=12.4,40=9.8;20=5.9,-20=-2.0;...")
    assert table.kind == "OSAZM"
    assert table.percent_entries() == ((-20.0, -2.0), (20.0, 5.9), (40.0, 9.8), (60.0, 12.4), (80.0, 14.1),
                                       (100.0, 15.2))
    gears = p.decode("@SPDTB,OSTEL,10,FSAH=15,FAH=12.1")
    assert gears.entries == (("FSAH", 15.0), ("FAH", 12.1)) and gears.percent_entries() == ()


def test_route_chunks_are_assembled_in_order():
    first = p.decode("@ROUTE,1,2,3,1,24.0,118.0,134.5,2.0,2,24.01,118.01,127.5,3.5,3,24.02,118.02,80.1,4.1")
    last = p.decode("@ROUTE,2,2,1,4,24.03,118.03,0,0")
    assembler = p.RouteAssembler()
    assert assembler.add(last) is None
    route = assembler.add(first)
    assert [w.number for w in route] == [1, 2, 3, 4]
    assert route[0].next_bearing == 134.5 and route[-1].next_distance_nm == 0.0
    # 格式行只列编号和经纬度时每点 3 个字段。
    short = p.decode("@ROUTE,1,1,2,1,24.0,118.0,2,24.1,118.1")
    assert [w.latitude for w in short.waypoints] == [24.0, 24.1]


@pytest.mark.parametrize("text", ["@SCOS,1,2", "@ROUTE,1,1,2,1,24.0,118.0", "@DATA100,36,abc,1,1,1,1,1",
                                  "SCINFO,1", "@DATA100,36,nan,1,1,1,1,1"])
def test_malformed_lines_are_rejected(text):
    with pytest.raises(ValueError):
        p.decode(text)


def test_encoders_follow_the_document():
    assert p.encode_ready() == b"$READY,0\r\n"
    assert p.encode_scenario_config(1, 2.5) == b"$SCCNF,1,2.5\r\n"
    assert p.encode_collision_types([(1, "cross"), (2, "headon"), (3, "overtaken")]) == \
        b"$COLTYP,3,1,cross,2,headon,3,overtaken\r\n"
    assert p.encode_collision_types([]) == b"$COLTYP,0\r\n"
    with pytest.raises(ValueError):
        p.encode_collision_types([(1, "crossing")])


# $OSJET：左主机转速（油门绝对值）、左动力（翻斗：前进 100、倒车 -100）、左方位角、左翻斗（弃用，恒 0），右侧同样四个；
# 方位角已是平台的左正右负，原样写 1 位小数。
def test_jet_order_encoding():
    assert p.encode_jet(57, 12.34, 20, -45) == b"$OSJET,57,100,12.3,0,20,100,-45.0,0\r\n"
    assert p.encode_jet(0, -0.04, 0, 0.0) == b"$OSJET,0,100,0.0,0,0,100,0.0,0\r\n"
    assert p.encode_jet(100, 45.04, 100, -45.04) == b"$OSJET,100,100,45.0,0,100,100,-45.0,0\r\n"
    # 负油门（倒车）：平台不收负的主机转速，发绝对值、该侧翻斗改为 -100。
    assert p.encode_jet(83, 0.0, -83, 0.0) == b"$OSJET,83,100,0.0,0,83,-100,0.0,0\r\n"
    assert p.encode_jet(-100, 0.0, 27, 0.0) == b"$OSJET,100,-100,0.0,0,27,100,0.0,0\r\n"
    for bad in (lambda: p.encode_jet(101, 0.0, 0, 0.0), lambda: p.encode_jet(50.0, 0.0, 0, 0.0),
                lambda: p.encode_jet(-101, 0.0, 0, 0.0),
                lambda: p.encode_jet(0, 45.1, 0, 0.0), lambda: p.encode_jet(0, 0.0, 0, float("nan")),
                lambda: p.encode_jet(0, True, 0, 0.0)):
        with pytest.raises(ValueError):
            bad()
