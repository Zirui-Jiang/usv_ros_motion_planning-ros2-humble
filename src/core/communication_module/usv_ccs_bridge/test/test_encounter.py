# 验证 COLTYP 由决策的会遇记录生成。
from usv_ccs_bridge.encounter import coltyp_items


# 编号取 0141 批号，按编号排序；没有对应态势或编号的跳过。
def test_coltyp_items_from_decision_encounters():
    records = [dict(id="b2", situation="HEAD_ON"), dict(id="b1", situation="CROSSING_STAND_ON"),
               dict(id="b7", situation="OVERTAKEN"), dict(id="m412345678", situation="OVERTAKING"),
               dict(id="b3", situation="STATIC"), dict(id="b4", situation="PRIVILEGED_VESSEL"),
               dict(id="radar", situation="HEAD_ON"), dict(situation="HEAD_ON")]
    assert coltyp_items(records) == ((1, "cross"), (2, "headon"), (7, "overtaken"), (412345678, "overtaking"))
    assert coltyp_items(None) == ()
