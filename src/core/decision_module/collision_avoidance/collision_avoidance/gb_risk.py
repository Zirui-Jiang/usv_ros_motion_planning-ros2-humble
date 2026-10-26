# GB/T 46851—2025 附录 A 的碰撞风险等级：按相对运动求本船最晚什么时候开始改向，仍能在给定距离外驶过。
# 以初始改向角 ACi 在安全会遇理想距离 SDApref 外驶过的最晚时刻为碰撞危险临界时刻 T(DCRC)，以最大改向角 ACm 在 SDA 外
# 驶过的最晚时刻为紧迫局面临界时刻 T(DCQS)；那一刻两船的距离就是 DCRC / DCQS。附录 A 用旋回圈参数的解析式，这里用
# 同一套运动学数值求解（以给定转艏角速度转到改向角后直航、航速不变，目标匀速），对任意会遇局面都适用。
"""Collision risk levels of GB/T 46851 Annex A, solved numerically.

``T(DCRC)`` is the latest time at which the own vessel can start an
alteration of the initial angle ``ACi`` and still pass the target outside
the preferred safe distance ``SDApref``; ``T(DCQS)`` the same with the
maximum alteration ``ACm`` and the safe distance ``SDA``. The ranges at those
times are the critical distances DCRC and DCQS of the standard. Instead of
the annex's closed form with turning-circle data, the own vessel turns at a
given yaw rate to the alteration and holds it at constant speed, and the
target keeps its course and speed. Levels follow Table A.2: no risk before
T(DCRC), collision risk between T(DCRC) and T(DCQS), close quarters after.
"""
import math

import numpy as np

NO_RISK, COLLISION_RISK, CLOSE_QUARTERS = "NO_RISK", "COLLISION_RISK", "CLOSE_QUARTERS"
NEVER = math.inf     # 保向保速就能在界限外驶过：不需要改向


# 本船从 position 沿 course 以 speed 直航，延迟 delays（秒）后以 yaw_rate 向 side 一侧（右舷 −1、左舷 +1）转过 turn（弧度）
# 再直航，各时刻 relative（秒）的位置，形状 (G, N)。
def _tracks(position, course, speed, relative, delays, turn, yaw_rate, side):
    middle = 0.5 * (relative[:-1] + relative[1:])
    dt = np.diff(relative)
    turned = np.clip(yaw_rate * (middle[None, :] - delays[:, None]), 0.0, turn)
    heading = course + side * turned
    x = position[0] + np.concatenate((np.zeros((len(delays), 1)), np.cumsum(speed * np.cos(heading) * dt, axis=1)),
                                     axis=1)
    y = position[1] + np.concatenate((np.zeros((len(delays), 1)), np.cumsum(speed * np.sin(heading) * dt, axis=1)),
                                     axis=1)
    return x, y


# 各目标最晚开始改向的时刻（秒，相对此刻）：保向保速就能在 limits 外驶过为 NEVER，现在开始改向也来不及为 −1。
# tx、ty 为目标匀速预测 (M, N)；limits (M,) 为中心距离界限；turn 为改向角（弧度，标量或每条目标一个）；
# sides 为每条目标可选的改向舷别（取其中最晚的），只给一组时各目标共用。
def latest_turn(position, course, speed, tx, ty, relative, limits, turn, yaw_rate, sides=((-1.0,),), step=2.0):
    count = len(limits)
    if not count:
        return np.zeros(0)
    relative = np.asarray(relative, dtype=float)
    limits = np.asarray(limits, dtype=float)
    hold_x, hold_y = _tracks(position, course, speed, relative, np.array([np.inf]), 0.0, yaw_rate, -1.0)
    hold = np.hypot(tx - hold_x, ty - hold_y).min(axis=1) >= limits
    delays = np.arange(0.0, relative[-1] + 1e-9, step)
    result = np.full(count, -1.0)
    for i in range(count):
        if hold[i]:
            result[i] = NEVER
            continue
        for side in sides[i] if len(sides) == count else sides[0]:
            angle = float(np.broadcast_to(np.asarray(turn, dtype=float), (count,))[i])
            x, y = _tracks(position, course, speed, relative, delays, angle, yaw_rate, side)
            clear = np.hypot(tx[i][None, :] - x, ty[i][None, :] - y).min(axis=1) >= limits[i]
            if not clear[0]:
                continue
            failed = np.flatnonzero(~clear)
            latest = delays[failed[0] - 1] if len(failed) else delays[-1]
            result[i] = max(result[i], float(latest))
    return result


# 由两个临界时刻定等级（表 A.2）：还没到 T(DCRC) 为无危险，T(DCRC) 与 T(DCQS) 之间为碰撞危险，过了 T(DCQS) 为紧迫局面。
def level_of(t_rc, t_qs):
    if t_rc == NEVER or t_rc > 0.0:
        return NO_RISK
    if t_qs >= 0.0:
        return COLLISION_RISK
    return CLOSE_QUARTERS


# 某一时刻（秒，相对此刻）两船沿保向保速运动的距离（米），用来报告 DCRC / DCQS；时刻为 NEVER 或负值时返回 None。
def range_at(position, course, speed, tx, ty, relative, when):
    if not math.isfinite(when) or when < 0.0:
        return None
    k = min(int(round(when / max(relative[1] - relative[0], 1e-9))), len(relative) - 1)
    x = position[0] + speed * math.cos(course) * relative[k]
    y = position[1] + speed * math.sin(course) * relative[k]
    return float(math.hypot(tx[k] - x, ty[k] - y))
