# 把本船探测到的目标列表（地图坐标）编成 0141 业务对象，供联调时把仿真目标发给前端；与 ROS 无关。
"""Encode tracked targets (map frame) as a 0141 target list.

The inverse of ``target_tracks.TrackConverter`` with the same conventions:
``absSpeed`` in knots, ``absCourse``/``heading`` in degrees clockwise from
north (heading -1 when unknown), positions through the origin that also
decodes 0411. ``batch`` is the number in the target id: ``b7`` and ``7`` both
give batch 7, so a 0221 that names this batch finds the same target again
(the decision's target list calls it ``b7``). Ids without a number get the
first free batch from 1 upward, stable for the life of the encoder.
"""
import math
import re

from .radar_0141 import east_north_to_azimuth, wrap_degrees_180, yaw_to_heading

KNOT = 1852.0 / 3600.0
# 融合来源 bit3：虚拟目标（仿真真值）。
VIRTUAL_SOURCE = 8
# 目标位置属性 Location 的默认值：3 友。
LOCATION = 3


# 目标编号 → 0141 批号的对应，跨帧不变。
class BatchBook:
    def __init__(self):
        self.batches = {}

    def batch(self, ident):
        if ident in self.batches:
            return self.batches[ident]
        match = re.fullmatch(r"[A-Za-z_-]*(\d{1,5})", ident)
        used = set(self.batches.values())
        number = int(match.group(1)) if match else None
        if number is None or number > 65534 or number in used:
            number = next(n for n in range(1, 65535) if n not in used)
        self.batches[ident] = number
        return number


# targets 为带 id、x、y、vx、vy、radius、length、width、heading、heading_known 的对象（TrackedTarget）；
# own 为本船 (x, y, yaw)，没有时相对距离和方位填 0。
def encode_targets(targets, origin, book, own=None):
    """Return the 0141 business object for one target snapshot."""
    items = []
    for target in targets:
        x, y, vx, vy = float(target.x), float(target.y), float(target.vx), float(target.vy)
        if not all(map(math.isfinite, (x, y, vx, vy))):
            continue
        latitude, longitude, _ = origin.to_geographic(x, y)
        speed = math.hypot(vx, vy)
        course = east_north_to_azimuth(vx, vy) if speed > 1e-6 else 0.0
        heading = yaw_to_heading(float(target.heading)) if target.heading_known else -1.0
        distance = azimuth = relative = 0.0
        if own is not None:
            east, north = x - own[0], y - own[1]
            distance = math.hypot(east, north)
            azimuth = east_north_to_azimuth(east, north) if distance > 1e-6 else 0.0
            relative = wrap_degrees_180(azimuth - yaw_to_heading(own[2]))
        length, width = float(target.length), float(target.width)
        items.append({
            "batch": book.batch(target.id),
            "absSpeed": round(speed / KNOT, 3),
            "absCourse": round(course, 2),
            "heading": round(heading, 2),
            "longitude": round(float(longitude), 10),
            "latitude": round(float(latitude), 10),
            "distance": round(distance, 2),
            "absAzimuth": round(azimuth, 2),
            "relAzimuth": round(relative, 2),
            "sign": 0, "type": 1020, "color": 0, "state": 0,
            "threatingRadius": round(max(float(target.radius), 0.0), 2),
            "code": "", "model": 0, "name": str(target.id),
            "shipLength": round(length, 2) if length > 0 else -1.0,
            "shipWidth": round(width, 2) if width > 0 else -1.0,
            "shipHeight": -1.0, "MMSI": 0, "source": VIRTUAL_SOURCE, "areaType": 1,
            # 目标位置属性，字段名小写 location（协议文档写成大写 L，前端按小写读，2026-11-13 联调定）：
            # 0 不明、1 D、2 我、3 友、4 中立…；默认 3（用户定）。
            "location": LOCATION,
        })
    return {"count": len(items), "targets": items}
