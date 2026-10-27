# 回 $COLTYP 用的会遇态势粗分（对遇、交叉、追越、被追越），只按两船相对方位、艏向和航速判断；与 ROS 无关。
"""Coarse COLREGs encounter classification for the ``$COLTYP`` reply.

Positions are map metres (x east, y north); headings and courses are degrees
from true north, clockwise. The sectors follow COLREGs rules 13 and 14:

* overtaking: we approach the target from more than 22.5 degrees abaft its
  beam (relative bearing of us from the target beyond 112.5 degrees) while
  faster than it;
* overtaken: the same with the roles swapped;
* head-on: the target is within ``head_on_bearing`` of our bow and the courses
  are reciprocal within ``head_on_course``;
* crossing: everything else.

This is only the initial classification the platform asks for before the
scenario starts; it is not the collision-avoidance logic. When another system
does the handshake, ``coltyp_items`` turns the decision's own encounter records
into the ``$COLTYP`` items instead.
"""
import math
import re

from .helm import wrap_degrees
from .protocol import CROSSING, HEAD_ON, OVERTAKEN, OVERTAKING

# 追越扇区：正横后 22.5 度，即相对方位超过 112.5 度。
OVERTAKING_SECTOR = 112.5


# 从 (x0, y0) 看 (x1, y1) 的真方位，真北顺时针度。
def true_bearing(x0, y0, x1, y1):
    return math.degrees(math.atan2(x1 - x0, y1 - y0)) % 360.0


# own、target 为 (x, y, 艏向, 航向, 航速节)；返回协议的会遇态势字符串。
def classify(own, target, head_on_bearing=22.5, head_on_course=30.0):
    """Return ``headon``, ``cross``, ``overtaking`` or ``overtaken``."""
    ox, oy, own_heading, own_course, own_speed = own
    tx, ty, target_heading, target_course, target_speed = target
    bearing = true_bearing(ox, oy, tx, ty)
    target_from_us = wrap_degrees(bearing - own_heading)
    us_from_target = wrap_degrees(bearing + 180.0 - target_heading)
    if abs(us_from_target) > OVERTAKING_SECTOR and own_speed > target_speed:
        return OVERTAKING
    if abs(target_from_us) > OVERTAKING_SECTOR and target_speed > own_speed:
        return OVERTAKEN
    reciprocal = abs(wrap_degrees(target_course - own_course - 180.0)) <= head_on_course
    if abs(target_from_us) <= head_on_bearing and reciprocal:
        return HEAD_ON
    return CROSSING


# 避碰层的会遇局面与 $COLTYP 取值的对应；静止物、特殊船、能见度不良没有对应的取值，退回上面的粗分。
_COLREGS_KINDS = {"HEAD_ON": HEAD_ON, "CROSSING_GIVE_WAY": CROSSING, "CROSSING_STAND_ON": CROSSING,
                  "OVERTAKING": OVERTAKING, "OVERTAKEN": OVERTAKEN}


# 按避碰层自己的会遇分类（collision_avoidance.encounters，GB/T 46851 口径）回 $COLTYP，使上报的局面与实际的
# 让路/直航行为一致；own、target 同 classify。
def classify_colregs(own, target, config=None):
    """Return the ``$COLTYP`` kind from the collision-avoidance classification."""
    from collision_avoidance import AvoidanceConfig, Target
    from collision_avoidance.encounters import classify as classify_encounter

    config = config or AvoidanceConfig.from_mapping({})
    ox, oy, _, own_course, own_speed = own
    tx, ty, _, target_course, target_speed = target
    course = math.radians(90.0 - own_course)
    heading = math.radians(90.0 - target_course)
    speed = target_speed * 0.514444
    vessel = Target("t", float(tx), float(ty), speed * math.cos(heading), speed * math.sin(heading), 0.0, 0.0)
    situation, _ = classify_encounter((ox, oy), course, own_speed * 0.514444, vessel, 0.0, config)
    return _COLREGS_KINDS.get(situation) or classify(own, target)


# 决策目标 id 里的编号：0141 目标为 b<批号>，没有批号时为 m<MMSI> 或 i<序号>。
_TARGET_NUMBER = re.compile(r"[a-z]?(\d+)")


# 决策状态里的会遇记录（collision_avoidance.encounters 的 as_dict）换成 $COLTYP 条目 (目标编号, 态势)，按编号排序；
# 静止目标、特殊船、能见度不良没有对应的态势，id 里没有编号的也报不了，都跳过。
def coltyp_items(encounters):
    """``[(number, kind), ...]`` for ``$COLTYP`` from the decision's encounter records."""
    items = {}
    for record in encounters or ():
        kind = _COLREGS_KINDS.get(record.get("situation"))
        match = _TARGET_NUMBER.fullmatch(str(record.get("id", "")))
        if kind is not None and match is not None:
            items[int(match.group(1))] = kind
    return tuple(sorted(items.items()))
