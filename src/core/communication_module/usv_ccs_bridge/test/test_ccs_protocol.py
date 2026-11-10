# 验证发给平台的四条报文：主题名就是报文名，content.key 是文档 $ 行去掉 "$名称," 和行尾 CR LF；样例取自算法协议 1109 版。
import pytest

from usv_ccs_bridge import protocol as p


def test_document_examples():
    assert p.encode_collision_types([(1, "cross"), (2, "headon"), (3, "overtaken")]) == \
        p.Message("COLTYP", "3,1,cross,2,headon,3,overtaken")
    assert p.encode_behavior("CA") == p.Message("OSBHV", "CA")
    assert p.encode_behavior("RV") == p.Message("OSBHV", "RV")
    assert p.encode_avoidance(12, 25.54, 359.6) == p.Message("OSCA", "12,25.5,360")


def test_empty_encounter_list_and_bad_values():
    assert p.encode_collision_types([]) == p.Message("COLTYP", "0")
    with pytest.raises(ValueError):
        p.encode_collision_types([(1, "crossing")])
    with pytest.raises(ValueError):
        p.encode_behavior("NN")
    with pytest.raises(ValueError):
        p.encode_avoidance(0, float("nan"), 0)


# 日志里用文档的 $ 写法。
def test_message_text_is_the_document_line():
    assert p.encode_avoidance(0, -30.0, 100).text == "$OSCA,0,-30.0,100"


# OSJET：左主机转速（油门绝对值）、左动力（翻斗：前进 100、倒车 -100）、左方位角、左翻斗（弃用，恒 0），右侧同样四个；
# 方位角已是平台的左正右负，原样写 1 位小数。
@pytest.mark.parametrize("orders, key", [
    ((57, 12.34, 20, -45), "57,100,12.3,0,20,100,-45.0,0"),
    ((0, -0.04, 0, 0.0), "0,100,0.0,0,0,100,0.0,0"),
    ((100, 45.04, 100, -45.04), "100,100,45.0,0,100,100,-45.0,0"),
    # 负油门（倒车）：平台不收负的主机转速，发绝对值、该侧翻斗改为 -100。
    ((83, 0.0, -83, 0.0), "83,100,0.0,0,83,-100,0.0,0"),
    ((-100, 0.0, 27, 0.0), "100,-100,0.0,0,27,100,0.0,0"),
])
def test_jet_order_encoding(orders, key):
    assert p.encode_jet(*orders) == p.Message("OSJET", key)


@pytest.mark.parametrize("orders", [(101, 0.0, 0, 0.0), (50.0, 0.0, 0, 0.0), (-101, 0.0, 0, 0.0), (0, 45.1, 0, 0.0),
                                    (0, 0.0, 0, float("nan")), (0, True, 0, 0.0)])
def test_jet_order_limits(orders):
    with pytest.raises(ValueError):
        p.encode_jet(*orders)
