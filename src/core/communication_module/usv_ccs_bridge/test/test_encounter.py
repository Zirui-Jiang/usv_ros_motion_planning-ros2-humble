# 验证 $COLTYP 会遇态势粗分的四种局面。
import pytest

from usv_ccs_bridge.encounter import classify, classify_colregs, coltyp_items, true_bearing

OWN = (0.0, 0.0, 0.0, 0.0, 12.0)


def test_true_bearing():
    assert true_bearing(0, 0, 0, 100) == pytest.approx(0.0)
    assert true_bearing(0, 0, 100, 0) == pytest.approx(90.0)
    assert true_bearing(0, 0, -100, -100) == pytest.approx(225.0)


@pytest.mark.parametrize("target, expected", [
    # 正前方、航向相反：对遇。
    ((50.0, 3000.0, 180.0, 180.0, 12.0), "headon"),
    # 右舷来船横越：交叉。
    ((2000.0, 2000.0, 270.0, 270.0, 10.0), "cross"),
    # 正前方同向慢船：本船追越它。
    ((0.0, 1500.0, 0.0, 0.0, 6.0), "overtaking"),
    # 正后方同向快船：本船被追越。
    ((0.0, -1500.0, 0.0, 0.0, 20.0), "overtaken"),
    # 前方同向但更快：不是追越，算交叉（远离的情况由平台判断有没有风险）。
    ((0.0, 1500.0, 0.0, 0.0, 20.0), "cross"),
])
def test_classification(target, expected):
    assert classify(OWN, target) == expected


@pytest.mark.parametrize("target, expected", [
    # 正前方、航向相反：对遇。
    ((50.0, 3000.0, 180.0, 180.0, 12.0), "headon"),
    # 右舷首向来船、航向相反（目标在右舷 6° 以外）：国标按右舷交叉，本船让路。
    ((600.0, 3000.0, 180.0, 180.0, 12.0), "cross"),
    # 右舷来船横越：交叉。
    ((2000.0, 2000.0, 270.0, 270.0, 10.0), "cross"),
    # 正前方同向慢船：本船追越它。
    ((0.0, 1500.0, 0.0, 0.0, 6.0), "overtaking"),
    # 正后方同向快船：本船被追越。
    ((0.0, -1500.0, 0.0, 0.0, 20.0), "overtaken"),
    # 静止目标没有会遇局面：退回粗分（正前方的静止物按粗分是追越）。
    ((0.0, 1500.0, 0.0, 0.0, 0.0), "overtaking"),
])
def test_colregs_classification(target, expected):
    assert classify_colregs(OWN, target) == expected


# 不握手时 $COLTYP 由决策的会遇记录生成：编号取 0141 批号，按编号排序；没有对应态势或编号的跳过。
def test_coltyp_items_from_decision_encounters():
    records = [dict(id="b2", situation="HEAD_ON"), dict(id="b1", situation="CROSSING_STAND_ON"),
               dict(id="b7", situation="OVERTAKEN"), dict(id="m412345678", situation="OVERTAKING"),
               dict(id="b3", situation="STATIC"), dict(id="b4", situation="PRIVILEGED_VESSEL"),
               dict(id="radar", situation="HEAD_ON"), dict(situation="HEAD_ON")]
    assert coltyp_items(records) == ((1, "cross"), (2, "headon"), (7, "overtaken"), (412345678, "overtaking"))
    assert coltyp_items(None) == ()
