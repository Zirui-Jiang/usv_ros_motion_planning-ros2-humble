# 把决策的会遇记录换成 COLTYP 的条目；与 ROS 无关。
"""Turn the decision's encounter records into ``COLTYP`` items."""
import re

from .protocol import CROSSING, HEAD_ON, OVERTAKEN, OVERTAKING

# 避碰层的会遇局面与 COLTYP 取值的对应；静止物、特殊船、能见度不良没有对应的取值。
_COLREGS_KINDS = {"HEAD_ON": HEAD_ON, "CROSSING_GIVE_WAY": CROSSING, "CROSSING_STAND_ON": CROSSING,
                  "OVERTAKING": OVERTAKING, "OVERTAKEN": OVERTAKEN}


# 决策目标 id 里的编号：0141 目标为 b<批号>，没有批号时为 m<MMSI> 或 i<序号>。
_TARGET_NUMBER = re.compile(r"[a-z]?(\d+)")


# 决策状态里的会遇记录（collision_avoidance.encounters 的 as_dict）换成 COLTYP 条目 (目标编号, 态势)，按编号排序；
# 静止目标、特殊船、能见度不良没有对应的态势，id 里没有编号的也报不了，都跳过。
def coltyp_items(encounters):
    """``[(number, kind), ...]`` for ``COLTYP`` from the decision's encounter records."""
    items = {}
    for record in encounters or ():
        kind = _COLREGS_KINDS.get(record.get("situation"))
        match = _TARGET_NUMBER.fullmatch(str(record.get("id", "")))
        if kind is not None and match is not None:
            items[int(match.group(1))] = kind
    return tuple(sorted(items.items()))
