# 海事规则对候选机动的评价：每个候选得到一组规则标志（按位，表示它违反了哪条行动规则或会造成哪种违规的会遇结果）
# 和对应的规则代价。代价参与选优；标志由选择环节当作硬约束复核，不受权重影响（报告 4.5“规则状态机 → 硬约束”）。
"""COLREGs evaluation of candidate manoeuvres: rule flags and rule costs.

Flags are facts about a candidate (it alters to port while giving way, the
stand-on vessel manoeuvres before the emergency, the predicted passage is
starboard to starboard, ...). The selection treats them as hard constraints:
a flagged candidate may only be chosen when no unflagged candidate avoids a
predicted collision (rule 2(b)); a stand-on vessel never manoeuvres before
the emergency. Costs rank candidates and keep their historical weights.
"""
from dataclasses import dataclass
import math

import numpy as np

from common.math_helper import wrap_angle
from .encounters import (CROSSING_GIVE_WAY, CROSSING_STAND_ON, GIVE_WAY, HEAD_ON, NONE, PRIVILEGED_VESSEL,
                         RESTRICTED_VISIBILITY, STAND_ON)

# 规则标志（按位）。
PORT_TURN = 1            # 规则 14/15/18：让路船为避让对遇、右舷来船或特殊船而向左改向
STAND_ON_MANEUVER = 2    # 规则 17(a)(i)：直航船在紧迫危险之前机动
STAND_ON_PORT = 4        # 规则 17(c)：交叉直航船紧迫时向左改向避让左舷来船
RV_PORT = 8              # 规则 19(d)(i)：能见度不良时为正横前的船（被本船追越的除外）向左改向
RV_TOWARD = 16           # 规则 19(d)(ii)：能见度不良时朝正横或正横后的船改向
STARBOARD_PASSING = 32   # 规则 14：对遇预测为右舷对右舷通过
CROSS_AHEAD = 64         # 规则 15/18：预测横越直航船（或特殊船）船首
NOT_APPARENT = 128       # 规则 8(b)：让路船改向不够明显（改向小于 apparent_course_deg 且未降速到一半以下）
REVERSAL = 256           # 规则 8：机动中途改到另一舷，对方无法判断本船意图

NAMES = {PORT_TURN: "rule 14/15/18 alteration to port", STAND_ON_MANEUVER: "rule 17(a) stand-on vessel manoeuvred",
         STAND_ON_PORT: "rule 17(c) stand-on vessel altered to port", RV_PORT: "rule 19(d)(i) alteration to port",
         RV_TOWARD: "rule 19(d)(ii) alteration towards a vessel abeam or abaft",
         STARBOARD_PASSING: "rule 14 starboard-to-starboard passage", CROSS_AHEAD: "rule 15/18 crossing ahead",
         NOT_APPARENT: "rule 8(b) alteration not readily apparent", REVERSAL: "rule 8 reversal to the other side"}
# 方向性标志：违反它们的候选只在没有合规且不碰撞的候选时才可选（规则 2(b)）。直航标志另行处理（紧迫危险前一律不可选）。
STEERING = (PORT_TURN | STAND_ON_PORT | RV_PORT | RV_TOWARD | STARBOARD_PASSING | CROSS_AHEAD | NOT_APPARENT
            | REVERSAL)


# 标志的文字说明列表。
def describe(flags):
    return [name for bit, name in NAMES.items() if int(flags) & bit]


# 规则评价结果：代价 (K,)、标志 (K,)、各直航对象是否已紧迫、是否已有让路或紧迫义务（规则 2(b)、17(b)）。
@dataclass(frozen=True)
class RuleEvaluation:
    cost: np.ndarray
    flags: np.ndarray
    emergencies: dict
    obliged: bool


# 评价全部候选。offset 为改向角（度，右舷为正）、factor 为航速系数、new 为是否新机动；clearance 为 tactical._clearances
# 的结果（按匀速模式的最近点、目标位置与期望距离）；side 为本轮会遇中上一次改向的舷别（右舷 1、左舷 -1、没有 0）。
# intended 为本船打算的运动（航向弧度, 航速米/秒），用于判断能见度不良时是否在追越对方。
# default 为本船“保向保速”时对应的候选：没有机动时是原航线（0），机动中是继续当前机动（KEEP）。直航船的紧迫危险按它判断；
# 机动中回到原航线本身也是改向变速，直航船在紧迫危险前同样不做。
# alteration 为各候选第一段相对此刻艏向的实际改向角（度），用于判断改向是否明显（规则 8(b)）；缺省按改向角 offset。
# apparent 为假时不查改向是否明显（新机动只是对已在避让的目标的调整，不是首次行动）。
# side_targets 为上一次改向（舷别 side）所针对的目标编号。
# stand_on_emergencies（{目标编号: 是否紧迫}）给出时直接用它作直航船的出手条件（dwa 按 GB/T 46851 的口径算），
# 否则按 stand_on_action_time / stand_on_action_margin 判断。
def evaluate_rules(offset, factor, new, encounters, targets, xs, ys, ps, clearance, relative, config, side=0.0,
                   intended=None, default=0, alteration=None, apparent=True, side_targets=(), stand_on_emergencies=None):
    count = len(offset)
    cost = np.zeros(count)
    flags = np.zeros(count, dtype=np.int64)
    if not config.colregs_enabled:
        return RuleEvaluation(cost, flags, {}, False)
    by_id = {e.target_id: e for e in encounters}
    port = offset < 0
    starboard = offset > 0
    # 规则 14/15/18 的左转标志：rule_port_continue 时继续执行中的左转机动也记，否则只记新出手的左转。
    turned_port = port if config.rule_port_continue else new & port
    own_x, own_y, own_heading = xs[0, 0], ys[0, 0], ps[0, 0]
    # 对一条船的直航义务不能妨碍对另一条船的让路义务或紧迫避让（规则 17(b)、2(b)）：
    # 先看全部目标，只要有让路责任或任何一条已经紧迫，就不再罚直航船的机动。
    emergencies, giving_way = {}, False
    for i, target in enumerate(targets):
        encounter = by_id.get(target.id)
        if encounter is None:
            continue
        closest = clearance["closest"][0, i]
        if encounter.role == STAND_ON and stand_on_emergencies is not None:
            emergencies[target.id] = bool(stand_on_emergencies.get(target.id, False))
        elif encounter.role == STAND_ON:
            # 紧迫危险（规则 17(b)）：保向保速（default）会进入 硬净距 + 余量，且在 stand_on_action_time 秒内到达；
            # 或者已经处在近距离（此刻中心距离小于期望距离）而保向保速还会更近——相对速度很小的缓慢逼近按时间判断会太晚。
            danger = clearance["hard"][i] + config.stand_on_action_margin
            close_now = clearance["distance"][default, i, 0] < clearance["safe"][i, 0]
            keep_closest = clearance["closest"][default, i]
            emergencies[target.id] = bool(clearance["minimum"][default, i] < danger
                                          and (relative[keep_closest] <= config.stand_on_action_time or close_now))
        elif encounter.role == GIVE_WAY and clearance["minimum"][0, i] < clearance["safe"][i, closest]:
            # 只算原航线上仍与之冲突的让路对象；已经让清、尚未解除记录的不算。
            giving_way = True
    obliged = giving_way or any(emergencies.values())
    rows = np.arange(count)
    last = clearance["distance"].shape[2] - 1
    any_give_way = starboard_required = False
    for i, target in enumerate(targets):
        encounter = by_id.get(target.id)
        if encounter is None or encounter.role == NONE:
            continue
        n = clearance["closest"][:, i]
        ox, oy, heading = xs[rows, n], ys[rows, n], ps[rows, n]
        tx, ty = clearance["tx"][i, n], clearance["ty"][i, n]
        rx, ry = tx - ox, ty - oy
        on_port = np.cos(heading) * ry - np.sin(heading) * rx > 0
        course = target.course
        ahead = (ox - tx) * math.cos(course) + (oy - ty) * math.sin(course) > 0
        # 推演结束时仍在接近（最近点就是推演末端）的候选还没有会遇，从哪一侧通过、是否横越船首都还看不出来：
        # 目标在正前方时末端的左右只取决于很小的横向差别，按它定方向会让同一运动的候选时而合规、时而违规。
        # 这类候选不判方向，等会遇进入推演时域再判断。
        if last > 0:
            truncated = (n == last) & (clearance["distance"][:, i, last] < clearance["distance"][:, i, last - 1])
        else:
            truncated = np.zeros(count, dtype=bool)
        relevant = (clearance["minimum"][:, i] < clearance["safe"][i, n] * config.rule_distance_factor) & ~truncated
        # 此刻目标相对本船艏向的方位（右舷为负）。
        bearing = wrap_angle(math.atan2(clearance["ty"][i, 0] - own_y, clearance["tx"][i, 0] - own_x) - own_heading)
        if encounter.role == GIVE_WAY:
            any_give_way = True
        # 换舷例外只看别的船：同一条船驶过后再次进入会遇、被重新判成要求向右的局面（例如左舷特殊船横越到了右舷），
        # 向右仍是对它先左后右。
        if (encounter.situation in (HEAD_ON, CROSSING_GIVE_WAY) or (
                encounter.situation == PRIVILEGED_VESSEL and encounter.bearing < 0)) and target.id not in side_targets:
            starboard_required = True
        if encounter.situation == HEAD_ON:
            cost += config.weight_rule * (relevant & ~on_port) + 0.5 * config.weight_rule * port
            flags |= np.where(relevant & ~on_port, STARBOARD_PASSING, 0) | np.where(turned_port, PORT_TURN, 0)
        elif encounter.situation == CROSSING_GIVE_WAY:
            cost += config.weight_rule * (relevant & ahead) + 0.5 * config.weight_rule * port
            flags |= np.where(relevant & ahead, CROSS_AHEAD, 0) | np.where(turned_port, PORT_TURN, 0)
        elif encounter.situation == PRIVILEGED_VESSEL:
            # 规则 18 只要求让路、不规定方向；不向左转只对右舷的特殊船（向左转会横越其船首）。
            # 特殊船在左舷、自左向右横穿时，向左从它船尾通过才是正确的让路。舷别按进入会遇时锁定。
            right_side = encounter.bearing < 0
            cost += config.weight_rule * (relevant & ahead) + 0.5 * config.weight_rule * port * right_side
            flags |= np.where(relevant & ahead, CROSS_AHEAD, 0)
            if right_side:
                flags |= np.where(turned_port, PORT_TURN, 0)
        elif encounter.situation == RESTRICTED_VISIBILITY:
            # 按此刻目标相对本船艏向的方位：正横前（且不是本船在追越它）不左转；正横或正横后不朝它那一侧转。
            aspect = wrap_angle(math.atan2(own_y - clearance["ty"][i, 0], own_x - clearance["tx"][i, 0]) - course)
            course_own, speed_own = intended if intended is not None else (own_heading, 0.0)
            rx0, ry0 = clearance["tx"][i, 0] - own_x, clearance["ty"][i, 0] - own_y
            closing = (rx0 * (target.vx - speed_own * math.cos(course_own))
                       + ry0 * (target.vy - speed_own * math.sin(course_own))) < 0
            overtaken_by_us = (abs(aspect) > math.radians(config.overtaking_sector_deg)
                               and target.speed > config.static_speed and closing)
            if abs(bearing) < math.pi / 2:
                if not overtaken_by_us:
                    cost += config.weight_rule * port
                    flags |= np.where(new & port, RV_PORT, 0)
            else:
                toward = starboard if bearing < 0 else port
                cost += config.weight_rule * toward
                flags |= np.where(new & toward, RV_TOWARD, 0)
        elif encounter.role == STAND_ON:
            if not obliged:
                change = new.copy()
                if default != 0:
                    # 机动中回到原航线也是改向变速，但只在回到原航线会与这条船形成碰撞风险（最近距离进入
                    # 期望距离 × trigger_factor）时才算：没有碰撞风险时规则 17 不适用。原来一律不许回航线，
                    # 为别的船让路后、一条已在后方且无风险的直航对象会把本船困在避让航向上一直往外走。
                    first = clearance["closest"][0, i]
                    change[0] = clearance["minimum"][0, i] < clearance["safe"][i, first] * config.trigger_factor
                cost += config.weight_stand_on * change
                flags |= np.where(change, STAND_ON_MANEUVER, 0)
            elif encounter.situation == CROSSING_STAND_ON:
                # 规则 17(c)：交叉局面的直航船采取行动时（不论是因紧迫危险，还是因为要给别的船让路），不向左转避让左舷来船。
                cost += config.weight_rule * port
                flags |= np.where(new & port, STAND_ON_PORT, 0)
    if any_give_way and apparent:
        # 规则 8(b)：让路船的改向要大到对方容易察觉；降速到一半及以下也算明显的行动。改向下限按局面取 GB/T 46851 表 A.1
        # 的常用改向角与 apparent_course_deg 中较大的（多条让路对象取最大）。
        needed = max((config.initial_turn(e.sector) for e in encounters if e.role == GIVE_WAY),
                     default=config.apparent_course_deg)
        if alteration is None:
            small = new & (np.abs(offset) > 0) & (np.abs(offset) < needed) & (factor > 0.5)
        else:
            # 沿原航线的降速候选系数都不超过 0.5，不会落进来；航速不变的新机动按实际改向角判断。
            small = new & (alteration < needed + config.apparent_margin_deg) & (factor > 0.5)
        flags |= np.where(small, NOT_APPARENT, 0)
    if side != 0.0 and not (side < 0 and starboard_required):
        # 规则 8：已为仍在会遇中的目标向一舷改向，又向另一舷改向。例外：先前向左（为别的船或规则背离），现在另一条船
        # 的对遇、右舷交叉或右舷特殊船局面要求向右——改回规则要求的一侧不算让对方看不明白。
        reversal = new & (np.sign(offset) == -side)
        flags |= np.where(reversal, REVERSAL, 0)
        cost += config.weight_reversal * reversal
    return RuleEvaluation(cost, flags, emergencies, obliged)
