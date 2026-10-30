# 适配节点终端里的中文提示：把状态（与 ccs/status 话题同一份）写成一行中文摘要，把会遇类型、避让上报译成中文，方便现场观察。
"""Chinese console text for the CCS adapter.

Pure formatting only: the node passes the same status dictionary it publishes
on ``ccs/status`` plus the decision's avoidance summary, and logs the result.
"""
import re

ENCOUNTER_NAMES = {"headon": "对遇", "cross": "交叉", "overtaking": "追越", "overtaken": "被追越"}
# 决策会遇记录（collision_avoidance.encounters）的局面、责任和 GB/T 46851 附录 C 的扇区。
SITUATION_NAMES = {
    "HEAD_ON": "对遇（规则 14，双方各自右转）", "CROSSING_GIVE_WAY": "交叉相遇（规则 15）",
    "CROSSING_STAND_ON": "交叉相遇（规则 17）", "OVERTAKING": "追越他船（规则 13）",
    "OVERTAKEN": "被他船追越（规则 13、17）", "PRIVILEGED_VESSEL": "对方为失控、操纵受限、限于吃水、捕鱼或帆船（规则 18）",
    "RESTRICTED_VISIBILITY": "能见度不良（规则 19）", "STATIC": "静止目标"}
SITUATION_SHORT = {
    "HEAD_ON": "对遇（双方右转）", "CROSSING_GIVE_WAY": "交叉（本船让路）", "CROSSING_STAND_ON": "交叉（本船直航）",
    "OVERTAKING": "追越（本船让路）", "OVERTAKEN": "被追越（本船直航）", "PRIVILEGED_VESSEL": "特殊船（本船让路）",
    "RESTRICTED_VISIBILITY": "能见度不良", "STATIC": "静止目标"}
ROLE_NAMES = {"GIVE_WAY": "本船为让路船", "STAND_ON": "本船为直航船（保向保速，对方不让路时可独自行动）", "NONE": ""}
SECTOR_NAMES = {"head_on": "对遇区", "right_crossing": "右舷交叉区", "right_abeam": "右正横区", "left_abeam": "左正横区",
                "left_crossing": "左舷交叉区", "overtaking": "追越区", "overtaken": "被追越区", "static": "静止目标"}
RISK_NAMES = {"NO_RISK": "无碰撞危险", "COLLISION_RISK": "存在碰撞危险", "CLOSE_QUARTERS": "紧迫局面"}
PHASE_NAMES = {"NN": "未避让", "CA": "避让中", "RV": "复航中"}
BEHAVIOR_NAMES = {"CA": "开始避让", "RV": "开始复航", "NN": "正常航行"}


# 方位角（舵角）同 $OSJET 报文左正右负、1 位小数：+5 写成"左 5.0°"，-5 写成"右 5.0°"。
def rudder_text(degrees):
    """Azimuth (rudder) order as Chinese text; port positive as in ``$OSJET``."""
    degrees = round(float(degrees), 1)
    if degrees == 0.0:
        return "0°"
    return f"{'左' if degrees > 0 else '右'} {abs(degrees):.1f}°"


# $OSJET 指令：两台相同时只写一份（"油门 57%，方位角 右 3.0°"），不同时分左右舷（"油门 左舷 62%、右舷 51%，方位角 0°"）。
def command_text(orders):
    """``orders['power']`` and ``orders['azimuth']`` ([left, right]) as Chinese text."""
    left, right = (int(value) for value in orders.get("power") or (0, 0))
    port, starboard = (round(float(value), 1) for value in orders.get("azimuth") or (0.0, 0.0))
    power = f"{left}%" if left == right else f"左舷 {left}%、右舷 {right}%"
    azimuth = (rudder_text(port) if port == starboard
               else f"左舷 {rudder_text(port)}、右舷 {rudder_text(starboard)}")
    return f"油门 {power}，方位角 {azimuth}"


# $COLTYP 的条目：(编号, 类型) → "1 号交叉"。
def encounter_text(items):
    """``[(number, kind), ...]`` as Chinese text."""
    if not items:
        return "无目标"
    return "、".join(f"{number} 号{ENCOUNTER_NAMES.get(kind, kind)}" for number, kind in items)


# 决策的一条会遇记录写成中文：局面与规则、本船责任、进入会遇时目标的方位（bearing_deg 左舷为正）和扇区。
def encounter_detail_text(encounter):
    """Chinese description of one decision encounter record."""
    situation = encounter.get("situation", "")
    text = f"目标 {encounter.get('id', '?')}：{SITUATION_NAMES.get(situation, situation)}"
    role = ROLE_NAMES.get(encounter.get("role"), encounter.get("role") or "")
    if role:
        text += f"，{role}"
    bearing = encounter.get("bearing_deg")
    if bearing is not None and situation != "STATIC":
        bearing = float(bearing)
        side = "正前方" if abs(bearing) < 0.5 else f"{'左' if bearing > 0 else '右'}舷 {abs(bearing):.0f}°"
        sector = SECTOR_NAMES.get(encounter.get("sector"), "")
        text += f"；进入会遇时目标在{side}" + (f"（{sector}）" if sector else "")
    return text


# 会遇记录的简称，用在状态摘要和解除提示里：b1 交叉（本船直航）。
def encounter_short_text(encounter):
    """Short Chinese label of one decision encounter record."""
    situation = encounter.get("situation", "")
    return f"{encounter.get('id', '?')} {SITUATION_SHORT.get(situation, situation)}"


# 独立安全复核的失败原因译成中文；不认识的原样保留。
def review_failure_text(failure):
    """Translate one safety-review failure of the collision avoidance."""
    match = re.fullmatch(r"(terminal braking |target )clearance ([\d.]+) m < ([\d.]+) m", failure)
    if match:
        where = "终点制动段与目标" if match.group(1).startswith("terminal") else "与目标"
        return f"{where}净距 {float(match.group(2)):g} 米，小于碰撞净距 {float(match.group(3)):g} 米"
    if failure.startswith("stale targets"):
        return "目标数据过期 " + failure[len("stale targets"):].strip()
    return {"speed limit": "航速超限", "yaw rate limit": "转艏角速度超限"}.get(failure, failure)


# 已发出的避让上报行（ASCII，不含行尾）译成中文说明；不认识的报文返回空串。
def report_text(line):
    """Explain an ``$OSCA`` or ``$OSBHV`` line in Chinese."""
    fields = line.strip().lstrip("$").split(",")
    try:
        if fields[0] == "OSCA" and len(fields) >= 4:
            alteration = float(fields[2])
            turn = "保持航向" if alteration == 0.0 else f"改向{'右' if alteration > 0 else '左'} {abs(alteration):g}°"
            return f"避让：{float(fields[1]):g} 秒后开始，{turn}，预计 {float(fields[3]):g} 秒后复航"
        if fields[0] == "OSBHV" and len(fields) >= 2:
            return BEHAVIOR_NAMES.get(fields[1], fields[1])
    except ValueError:
        pass
    return ""


# 决策的避让机动（maneuver_detail）写成中文：方向、偏离量、改向角、减速。
def maneuver_text(detail):
    """Chinese description of the decision's manoeuvre detail, or an empty string."""
    if not detail:
        return ""
    mode = detail.get("mode", "offset")
    offset = float(detail.get("offset_deg") or 0.0)
    lateral = float(detail.get("lateral") or 0.0)
    factor = float(detail.get("speed_factor") or 1.0)
    slow = "" if factor >= 1.0 else f"，减速到 {factor:g} 倍"
    if mode == "offset":
        if abs(lateral) < 0.5:
            return "沿原航线" + slow
        side = "右" if lateral < 0 else "左"
        if offset == 0.0:
            return f"在航线{side}侧 {abs(lateral):.0f} 米平行航行{slow}"
        return f"向{side}偏出航线 {abs(lateral):.0f} 米（改向 {abs(offset):.0f}°）{slow}"
    if mode in ("dwa_return", "return"):
        return "回到原航线"
    if mode == "hold":
        if offset == 0.0:
            return "平行航线保向" + slow
        return f"向{'右' if offset > 0 else '左'}改向 {abs(offset):g}° 后保向{slow}"
    if mode == "slow":
        return "保持航向" + (slow or "")
    return str(detail.get("label") or mode)


# 一行中文状态摘要；status 为 ccs/status 的字典，avoidance 为决策状态里的避碰摘要（可为 None）。
def status_line(status, avoidance=None):
    """One-line Chinese summary of the adapter status."""
    parts = [_platform(status), _scenario(status), _own(status), _task(status), _avoidance(status, avoidance),
             _replies(status)]
    errors = status.get("reply_errors") or 0
    if errors:
        parts.append(f"平台拒收 {errors} 次（最近：{status.get('last_error') or '?'}）")
    return "状态 | " + " | ".join(part for part in parts if part)


# 各类回执的成功、失败次数：回执（成功/失败）：OSBHV 1/0、OSJET 120/0。
def _replies(status):
    counts = status.get("replies") or {}
    if not counts:
        return ""
    return "回执（成功/失败）：" + "、".join(f"{kind} {c.get('ok', 0)}/{c.get('failed', 0)}"
                                     for kind, c in sorted(counts.items()))


def _platform(status):
    if not status.get("connected"):
        return f"平台：未连接（{status.get('platform', '?')}，重试中）"
    if status.get("ready_pending"):
        return "平台：已连接，等导航栈就绪后发 $READY"
    return "平台：已连接"


def _scenario(status):
    # 握手由其他系统负责时没有场景信息可报。
    if not status.get("handshake", True):
        return ""
    scene = status.get("scene") or 0
    if not scene:
        return "场景：未收到场景信息"
    if status.get("started"):
        return f"场景 {scene}：进行中"
    if status.get("ended"):
        return f"场景 {scene}：已结束"
    wait = "@BGNSC" if status.get("require_scenario_start", True) else "@SCOS"
    return f"场景 {scene}：未开始（等 {wait}）"


def _own(status):
    own, age = status.get("own"), status.get("odom_age")
    feed = "0411" if status.get("state_source", "dds") == "dds" else "平台本船数据"
    if not own:
        return f"本船：未收到 {feed}"
    text = f"本船：艏向 {own.get('heading', 0.0):.1f}° 航速 {own.get('knots', 0.0):.1f} 节"
    if age is not None:
        timeout = status.get("odom_timeout")
        stale = timeout is not None and age > timeout
        text += f"（{feed} {age:.1f} 秒前{'，已过期，停发指令' if stale else ''}）"
    return text


def _task(status):
    if not status.get("started"):
        return ""
    orders = status.get("orders")
    if not orders:
        return "任务：未连上平台，暂不控制" if status.get("own") else "任务：本船数据未到，暂不控制"
    task = orders.get("task")
    if task == "waiting":
        return "任务：等待航线任务（前端下发 0211），不发舵令车钟"
    command = command_text(orders)
    if task == "tracking":
        return (f"任务：跟踪航线，期望艏向 {orders.get('heading', 0.0):.1f}° 航速 {orders.get('knots', 0.0):.1f} 节"
                f" | 指令：{command}")
    if task == "stopped":
        return f"任务：参考轨迹已结束，停船并保持艏向 {orders.get('heading', 0.0):.1f}° | 指令：{command}"
    if task == "braking":
        return f"任务：0331 刹停，油门归零，等船速降下来 | 指令：{command}"
    if task == "idle":
        return f"任务：已撤销（取消或刹停完成），油门归零，等下一条航线 | 指令：{command}"
    if task == "holding":
        return (f"任务：无航线任务，按 {orders.get('knots', 0.0):.1f} 节保持艏向 {orders.get('heading', 0.0):.1f}°"
                f" | 指令：{command}")
    return f"指令：{command}"


def _avoidance(status, summary):
    phase = (status.get("avoidance") or {}).get("phase", "NN")
    if not summary:
        return "" if phase == "NN" else f"避碰：{PHASE_NAMES.get(phase, phase)}"
    if summary.get("enabled") is False:
        return "避碰：未启用"
    parts = [f"目标 {int(summary.get('targets') or 0)} 条"]
    distance = summary.get("safety_distance")
    if distance:
        parts.insert(0, f"安全会遇距离 {float(distance) / 1852.0:.2f} 海里")
    level = summary.get("gb_level")
    if level:
        parts.append(RISK_NAMES.get(level, level))
    encounters = summary.get("encounters") or []
    if encounters:
        parts.append("会遇：" + "、".join(encounter_short_text(e) for e in encounters))
    if summary.get("active"):
        parts.append(f"{PHASE_NAMES.get(phase, '避让中') if phase != 'NN' else '机动中'}：{maneuver_text(summary.get('maneuver_detail'))}")
    if summary.get("emergency"):
        parts.append("紧急处置")
    if summary.get("takeover_request"):
        parts.append("请求人工接管")
    return "避碰：" + "，".join(parts)
