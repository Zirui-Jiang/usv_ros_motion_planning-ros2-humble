# 会遇局面分类与责任记忆（COLREGs 13–17）：进入会遇时按当时几何关系定局面并锁定，驶过让清或目标丢失后解除。
"""COLREGs encounter classification and its persistent memory.

Angles follow the map convention (east = 0, counter-clockwise positive), so a
negative relative bearing is on the own vessel's starboard side. A situation
is fixed when risk is first detected and kept while the own vessel manoeuvres:
the rules assign responsibility from the geometry at that moment, and a give
way vessel does not become stand-on merely because it has turned away.
The geometry is taken from the two positions and the own vessel's actual
heading, never from the planned route: before the vessel has turned onto its
route a vessel dead ahead on a reciprocal course is a head-on encounter.
"""
from dataclasses import dataclass, replace
import math

from common.math_helper import wrap_angle
from .targets import PRIVILEGED_CATEGORIES, STATIC_CATEGORIES

# 会遇局面与本船责任。
HEAD_ON = "HEAD_ON"                      # 对遇（规则 14）：双方右转，左舷对左舷通过
CROSSING_GIVE_WAY = "CROSSING_GIVE_WAY"  # 交叉、目标在本船右舷（规则 15）：本船让路，避免横越其船首
CROSSING_STAND_ON = "CROSSING_STAND_ON"  # 交叉、目标在本船左舷（规则 17）：本船直航
OVERTAKING = "OVERTAKING"                # 本船追越（规则 13）：本船让路
OVERTAKEN = "OVERTAKEN"                  # 本船被追越（规则 13、17）：本船直航
PRIVILEGED_VESSEL = "PRIVILEGED_VESSEL"  # 对方是失控、操纵受限、限于吃水、捕鱼或帆船（规则 18）：本船让路，避免横越其船首
RESTRICTED_VISIBILITY = "RESTRICTED_VISIBILITY"  # 能见度不良（规则 19）：没有让路/直航之分，按方位限制改向方向
STATIC = "STATIC"                        # 静止目标：没有会遇规则，只要求安全距离
GIVE_WAY, STAND_ON, NONE = "GIVE_WAY", "STAND_ON", "NONE"
ROLES = {HEAD_ON: GIVE_WAY, CROSSING_GIVE_WAY: GIVE_WAY, OVERTAKING: GIVE_WAY, PRIVILEGED_VESSEL: GIVE_WAY,
         RESTRICTED_VISIBILITY: GIVE_WAY, CROSSING_STAND_ON: STAND_ON, OVERTAKEN: STAND_ON, STATIC: NONE}


# 对一个目标的会遇记录：局面、责任、进入时刻与最近一次看到的时刻（秒），以及进入时目标相对本船艏向的方位
# （弧度，右舷为负）。方位随局面一起锁定：规则 18 的特殊船在哪一舷决定能否向左让路，不能因本船转向后方位变了就改判。
# sector 为 GB/T 46851 附录 C 的扇区（sector_of），安全会遇距离与首次改向角按它查表。
@dataclass(frozen=True)
class Encounter:
    target_id: str
    situation: str
    role: str
    since: float
    last_seen: float
    bearing: float = 0.0
    sector: str = ""

    def as_dict(self):
        return dict(id=self.target_id, situation=self.situation, role=self.role, since=self.since,
                    bearing_deg=round(math.degrees(self.bearing), 1), sector=self.sector)


# GB/T 46851 附录 C 的扇区：对遇、追越、被追越、静止物按局面；其余按进入会遇时目标相对本船艏向的方位（顺时针，度）：
# 6～67.5 右舷交叉、67.5～180 右正横（含正横后）、180～292.5 左正横、292.5～350 左舷交叉，350～6 按对遇查表。
def sector_of(situation, bearing):
    if situation in (HEAD_ON, OVERTAKING, OVERTAKEN, STATIC):
        return {HEAD_ON: "head_on", OVERTAKING: "overtaking", OVERTAKEN: "overtaken", STATIC: "static"}[situation]
    clockwise = (-math.degrees(bearing)) % 360.0
    if clockwise < 6.0 or clockwise >= 350.0:
        return "head_on"
    if clockwise < 67.5:
        return "right_crossing"
    if clockwise < 180.0:
        return "right_abeam"
    if clockwise < 292.5:
        return "left_abeam"
    return "left_crossing"


# 按当前几何关系分类：own_course 为本船对地航向（弧度），速度米/秒。返回 (局面, 责任)。
# 优先级：静止物 → 能见度不良（规则 19，第二节各条不适用）→ 本船追越（规则 13）→ 让路给特殊船（规则 18；GB/T 46851 3.11
# 特殊船“需被主动避让”，被它追越时本船也让）→ 被追越 → 对遇 → 交叉。
def classify(own_position, own_course, own_speed, target, time, config):
    """Classify the encounter with ``target`` at ``time``."""
    if (not config.colregs_enabled or target.speed < config.static_speed
            or target.category in STATIC_CATEGORIES):
        return STATIC, NONE
    if config.restricted_visibility:
        return RESTRICTED_VISIBILITY, GIVE_WAY
    tx, ty = target.position_at(time)
    rx, ry = tx - own_position[0], ty - own_position[1]
    bearing = wrap_angle(math.atan2(ry, rx) - own_course)            # 目标相对本船艏向的方位
    aspect = wrap_angle(math.atan2(-ry, -rx) - target.course)        # 本船相对目标艏向的方位
    course_difference = wrap_angle(target.course - own_course)
    sector = math.radians(config.overtaking_sector_deg)
    own_velocity = (own_speed * math.cos(own_course), own_speed * math.sin(own_course))
    relative_velocity = (target.vx - own_velocity[0], target.vy - own_velocity[1])
    closing = rx * relative_velocity[0] + ry * relative_velocity[1] < 0
    # 规则 13：从对方正横后 22.5 度以外赶上即为追越，一直到驶过让清。
    if abs(aspect) > sector and closing:
        return OVERTAKING, GIVE_WAY
    # 规则 18：机动船给失控、操纵受限、限于吃水、捕鱼和帆船让路；GB/T 46851 3.11 要求主动避让特殊船，被它追越时也让。
    if target.category in PRIVILEGED_CATEGORIES:
        return PRIVILEGED_VESSEL, GIVE_WAY
    if abs(bearing) > sector and closing:
        return OVERTAKEN, STAND_ON
    # 规则 14：航向相反或接近相反、对方在正前方附近（左舷 head_on_bearing_deg、右舷 head_on_starboard_deg 以内；
    # 方位左正右负）。右舷再偏一点是右舷交叉，本船同样让路、向右转。
    if (abs(course_difference) > math.pi - math.radians(config.head_on_course_deg)
            and -math.radians(config.head_on_starboard_deg) <= bearing < math.radians(config.head_on_bearing_deg)):
        return HEAD_ON, GIVE_WAY
    # 规则 15/17：交叉相遇，看见对方在本船右舷的让路。
    if bearing < 0:
        return CROSSING_GIVE_WAY, GIVE_WAY
    return CROSSING_STAND_ON, STAND_ON


# 目标相对本船航向的方位（弧度，右舷为负）。
def _bearing(own_position, own_course, target, time):
    tx, ty = target.position_at(time)
    return wrap_angle(math.atan2(ty - own_position[1], tx - own_position[0]) - own_course)


# 更新会遇记忆：已有记录保持局面，距离拉开到解除距离以外或久未见到则删除；有风险的新目标按当前几何分类。
# risky 是本拍判定有碰撞风险的目标编号集合；safe_radius(target) 返回该目标的期望中心距离（米）。
# 新局面按两船位置和本船此刻的艏向 own_course 定，不按航线方向（船还没转上航线时，按航线方向会把正前方对驶的来船
# 判成交叉）；planned_speed 为分类用的本船航速（起步时实际航速为 0，按计划航速才判得出追越），缺省用实际航速。
# 解除判断总用实际运动。
def update_encounters(previous, targets, risky, own_position, own_course, own_speed, now, config, safe_radius,
                      *, planned_speed=None):
    """Return the new tuple of :class:`Encounter`, sorted by target id."""
    seen = {target.id: target for target in targets}
    course, speed = own_course, own_speed if planned_speed is None else planned_speed
    result = {}
    for encounter in previous:
        target = seen.get(encounter.target_id)
        if target is None:
            if now - encounter.last_seen <= config.forget_time:
                result[encounter.target_id] = encounter
            continue
        tx, ty = target.position_at(now)
        rx, ry = tx - own_position[0], ty - own_position[1]
        own_velocity = (own_speed * math.cos(own_course), own_speed * math.sin(own_course))
        opening = rx * (target.vx - own_velocity[0]) + ry * (target.vy - own_velocity[1]) > 0
        distance = math.hypot(rx, ry)
        if opening and distance > safe_radius(target) * config.release_factor and target.id not in risky:
            continue
        if encounter.situation == STATIC and target.speed >= config.static_speed:
            # 先前静止的目标开始运动：按此刻几何重新定局面（只有船舶会遇才锁定局面）。
            situation, role = classify(own_position, course, speed, target, now, config)
            bearing = _bearing(own_position, course, target, now)
            encounter = Encounter(target.id, situation, role, now, now, bearing, sector_of(situation, bearing))
        result[encounter.target_id] = replace(encounter, last_seen=now)
    for target in targets:
        if target.id in risky and target.id not in result:
            situation, role = classify(own_position, course, speed, target, now, config)
            bearing = _bearing(own_position, course, target, now)
            result[target.id] = Encounter(target.id, situation, role, now, now, bearing, sector_of(situation, bearing))
    return tuple(result[key] for key in sorted(result))
