"""0221 目标跟踪（taskType 32）的解析：跟着 0141 里的一个目标走，保持在它周围指定的距离和方位上；与 ROS 无关。"""

from __future__ import annotations

from dataclasses import dataclass
import hashlib
import json
import math
from typing import Optional

from common.geodesy import GeoReference

from .keepout import parse_keepouts
from .route_task import RouteTask, RouteWaypoint, _echo_task_id, _load_task
from .single_leg import _required, _require_exact_integer, _require_finite_number

# 0221 的任务类型（算法协议 1110 起）：32 目标跟踪。33 目标查证在 0234 的任务类型表里有，0221 没定义它的字段，本版本拒收。
TRACK_TARGET = 32
# 批号来源：0 集群态势、1 本艇态势。本系统只有本艇的 0141 目标，两种都到 0141 里按批号找。
TARGET_FROM_SWARM, TARGET_FROM_OWN = 0, 1
# 跟踪距离的上限，米：再远就不是“跟踪阵位”，多半是单位弄错了。
MAX_MAINTAIN_DISTANCE = 20000.0
# 跟踪时长的上限，秒（UDP 表里是 2 字节）。
MAX_TRACK_TIME = 65535
# 跟踪方位的参照（directType，1123 版协议之外的约定，2026-11-24 用户定加这个字段）：0 相对跟踪，方位相对目标船头
# （目标正前方为 0、顺时针，目标转向时阵位绕目标转）；1 绝对跟踪，方位为真方位（正北为 0、顺时针，阵位不随目标转向）。
DIRECT_RELATIVE, DIRECT_ABSOLUTE = 0, 1


# 一条目标跟踪命令：batch 为 0141 的目标批号；distance（米）、bearing（度，顺时针）给出阵位，bearing 的 0 度是目标正前方
# （相对跟踪）或正北（绝对跟踪，absolute 为真）；duration 为跟踪时长（秒，0 不限时）；direct_type 为报文带的 directType，
# 没带为 None（按相对跟踪）。forward、left 是换到决策跟踪服务坐标系里的偏移（米）：相对跟踪为目标船体系的前、左，
# 绝对跟踪为以正北为船头的坐标系的北、西，两种的换算公式相同。
@dataclass(frozen=True)
class TrackOrder:
    """Station to keep relative to one 0141 target."""

    batch: int
    target_from: int
    distance: float
    bearing: float
    duration: float
    direct_type: Optional[int] = None

    @property
    def absolute(self) -> bool:
        return self.direct_type == DIRECT_ABSOLUTE

    @property
    def forward(self) -> float:
        return self.distance * math.cos(math.radians(self.bearing))

    @property
    def left(self) -> float:
        return -self.distance * math.sin(math.radians(self.bearing))


# 0221 目标跟踪。必填 taskType（32）、batch、maintainDistance、relativeDirect；trackTime 没带按 0（不限时）；
# directType 没带按 0（相对跟踪），1 为绝对跟踪（relativeDirect 按真方位解释）。
# 保护目标（protectTargetId、protectTargetFrom，只有拦截保护才用）和靠梆方向（berthDirection）本版本不执行，
# 带了非零值时给出告警。areas 里的禁航区（funcId 4）与 0211、0212 一样画进障碍栅格。
# 返回的 RouteTask 里 points 只有一个占位点（跟踪没有固定航点；航路适配器按“一个航点、一直没到”核对决策状态）。
def parse_track(text: str, origin: GeoReference) -> RouteTask:
    """Parse one 0221 target-tracking command."""
    if not isinstance(text, str):
        raise ValueError("0221 task must be JSON text")
    content, head, wrapped = _load_task(text, "0221")
    sender = head.get("sendPlatform") if head is not None else None
    if sender is not None:
        _require_exact_integer("head.sendPlatform", sender)
    platform = head.get("recvPlatform") if head is not None else None
    if platform is not None:
        _require_exact_integer("head.recvPlatform", platform)

    task_type = _required(content, "taskType")
    _require_exact_integer("taskType", task_type)
    if task_type != TRACK_TARGET:
        raise ValueError("0221 taskType must be 32 (target tracking)")
    batch = _required(content, "batch")
    _require_exact_integer("batch", batch)
    if not 0 <= batch <= 65535:
        raise ValueError("batch must be in [0, 65535]")
    warnings = []
    target_from = content.get("targetFrom")
    if target_from is None:
        target_from = TARGET_FROM_OWN
    _require_exact_integer("targetFrom", target_from)
    if target_from not in (TARGET_FROM_SWARM, TARGET_FROM_OWN):
        raise ValueError("targetFrom must be 0 (swarm picture) or 1 (own picture)")
    if target_from == TARGET_FROM_SWARM:
        warnings.append(f"targetFrom 0（集群态势）：本系统只有本艇的 0141 目标，按批号 {batch} 到 0141 里找")
    distance = _require_finite_number("maintainDistance", _required(content, "maintainDistance"))
    if not 0.0 < distance <= MAX_MAINTAIN_DISTANCE:
        raise ValueError(f"maintainDistance must be in (0, {MAX_MAINTAIN_DISTANCE:g}] metres")
    direct_type = content.get("directType")
    if direct_type is not None:
        _require_exact_integer("directType", direct_type)
        if direct_type not in (DIRECT_RELATIVE, DIRECT_ABSOLUTE):
            raise ValueError("directType must be 0 (relative to the target's bow) or 1 (true bearing)")
    bearing = _require_finite_number("relativeDirect", _required(content, "relativeDirect"))
    if not 0.0 <= bearing <= 360.0:
        reference = "true north" if direct_type == DIRECT_ABSOLUTE else "the target's bow"
        raise ValueError(f"relativeDirect must be degrees in [0, 360], clockwise from {reference}")
    duration = content.get("trackTime")
    duration = 0.0 if duration is None else _require_finite_number("trackTime", duration)
    if not 0.0 <= duration <= MAX_TRACK_TIME:
        raise ValueError(f"trackTime must be seconds in [0, {MAX_TRACK_TIME}]; 0 means no limit")
    if content.get("protectTargetId"):
        warnings.append("protectTargetId（保护目标）本版本不执行：只按 batch 跟踪")
    if content.get("berthDirection"):
        warnings.append("berthDirection（靠梆方向）本版本不执行：阵位只由 maintainDistance、relativeDirect 决定")
    task_id = _echo_task_id(content, warnings)
    # 0221 文档没有 travelId；带了就照收，回报里沿用。
    travel_id = content.get("travelId", 0)
    _require_exact_integer("travelId", travel_id)
    keepouts, area_warnings = parse_keepouts(content, "0221", origin)
    warnings.extend(area_warnings)

    order = TrackOrder(batch=batch, target_from=target_from, distance=distance, bearing=bearing % 360.0,
                       duration=duration, direct_type=direct_type)
    summary = {"taskType": task_type, "batch": batch, "targetFrom": target_from, "maintainDistance": distance,
               "relativeDirect": order.bearing, "trackTime": duration, "directType": direct_type or 0}
    canonical = json.dumps(summary, ensure_ascii=False, sort_keys=True, separators=(",", ":"))
    return RouteTask(
        travel_id=travel_id,
        sender=sender,
        points=(RouteWaypoint(x=0.0, y=0.0, speed_knots=0.0, speed_mps=0.0),),
        fingerprint=hashlib.sha256(canonical.encode("utf-8")).hexdigest(),
        wrapped=wrapped,
        task_type=task_type,
        platform=platform,
        keepouts=keepouts,
        warnings=tuple(warnings),
        protocol="0221",
        echo_task_id=task_id,
        track=order,
    )
