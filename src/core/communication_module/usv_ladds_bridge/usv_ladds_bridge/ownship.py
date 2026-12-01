"""将现有 ROS 2 里程计与外部 LaDDS 0411 JSON 互相转换。"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from typing import Any, Mapping, Optional

from common.geodesy import GeoReference, heading_to_yaw
from common.math_helper import quaternion_yaw


KNOTS_PER_METRE_PER_SECOND = 3600.0 / 1852.0
METRES_PER_SECOND_PER_KNOT = 1852.0 / 3600.0
# 对地速度低于此值（米/秒，约 0.1 节）时航迹向没有意义，course 改报艏向。
COURSE_MIN_SPEED = 0.05
# 相邻两条里程计间隔超过此值（秒）、时间不前进或没有时间戳时不做差分，加速度和艏向角加速度报 0。
DIFFERENCE_MAX_GAP = 1.0
# 导航设备状态 1 = 正常；仿真真值始终有效。
DEVICE_STATE_NORMAL = 1


@dataclass(frozen=True)
class OwnshipOdometry:
    """0411 JSON 解出的平面位姿与体轴速度；不含 ROS 时间戳与坐标系。"""

    x: float
    y: float
    yaw: float
    speed_mps: float
    angular_z: float
    qx: float
    qy: float
    qz: float
    qw: float


# 差分用的上一条运动状态：时间戳（秒）、对地速度（ENU，米/秒）、艏向角速度（度/秒，顺时针为正）。
@dataclass(frozen=True)
class MotionSample:
    """Previous odometry state kept for finite-difference accelerations."""

    stamp: Optional[float]
    velocity: tuple[float, float, float]
    heading_rate: float


def ownship_payload_from_odometry(
    message, origin: GeoReference, previous: Optional[MotionSample] = None
) -> dict[str, float]:
    """把 ``nav_msgs/Odometry`` 转成 0411 的全部 19 个物理量 JSON 字段（按协议顺序）。

    航向、艏向是真北顺时针角度，速度单位是节，角度单位是度，角速度单位是度每秒，加速度单位是米每二次方秒。
    ``speed`` 保留纵向速度的正负号，倒车时为负值；``course`` 是对地航迹向，低速时取艏向。
    ``pitch`` 艏向上为正，``rolling`` 右舷下为正（协议定义）。``angularX/Y/Z`` 与 ``accX/Y/Z``
    按 ROS 船体轴（X 向前、Y 向左、Z 向上）给出，与原有 ``angularZ``（逆时针为正）一致；协议
    没写这几项的正方向。``accX/Y/Z`` 是运动加速度、不含重力；``headingAcc`` 是艏向角速度
    （顺时针为正）的变化率，单位度每二次方秒。这两组要用 ``previous`` 做差分，没有时报 0。
    """
    payload, _ = _encode_ownship(message, origin, previous)
    return payload


# 逐条编 0411：记住上一条里程计，按差分给出加速度和艏向角加速度。
class OwnshipEncoder:
    """Stateful 0411 encoder; feed odometry messages in arrival order."""

    def __init__(self, origin: GeoReference) -> None:
        self._origin = origin
        self._previous: Optional[MotionSample] = None

    def encode(self, message) -> dict[str, float]:
        """Encode one odometry message; invalid input raises and keeps the previous sample."""
        payload, sample = _encode_ownship(message, self._origin, self._previous)
        self._previous = sample
        return payload


def _encode_ownship(
    message, origin: GeoReference, previous: Optional[MotionSample]
) -> tuple[dict[str, float], MotionSample]:
    position = message.pose.pose.position
    orientation = message.pose.pose.orientation
    linear = message.twist.twist.linear
    angular = message.twist.twist.angular

    x, y = float(position.x), float(position.y)
    body_velocity = (float(linear.x), float(linear.y), float(getattr(linear, "z", 0.0)))
    body_rate = (float(getattr(angular, "x", 0.0)), float(getattr(angular, "y", 0.0)), float(angular.z))
    quaternion = (float(orientation.x), float(orientation.y), float(orientation.z), float(orientation.w))
    if not all(math.isfinite(value) for value in (x, y, *body_velocity, *body_rate)):
        raise ValueError("odometry position, velocity and angular velocity must be finite")
    if not all(math.isfinite(value) for value in quaternion):
        raise ValueError("odometry orientation must be finite")

    latitude, longitude, _ = origin.to_geographic(x, y)
    speed_mps = math.hypot(body_velocity[0], body_velocity[1])
    if body_velocity[0] < 0.0:
        speed_mps = -speed_mps
    ros_yaw = quaternion_yaw(*quaternion)
    heading = (90.0 - math.degrees(ros_yaw)) % 360.0
    speed_knots = speed_mps * KNOTS_PER_METRE_PER_SECOND
    if not -20.0 <= speed_knots <= 200.0:
        raise ValueError("0411 speed is outside the documented -20..200 knot range")
    if not -180.0 <= longitude <= 180.0 or not -90.0 <= latitude <= 90.0:
        raise ValueError("0411 coordinates are outside WGS84 ranges")

    rotation = _rotation_matrix(quaternion)
    east, north, up = _rotate(rotation, body_velocity)
    # 艏向角速度取世界系竖直分量，船体有横倾时也是艏向的变化率；ROS 逆时针为正，换成顺时针为正。
    heading_rate = -math.degrees(_rotate(rotation, body_rate)[2])
    if math.hypot(east, north) >= COURSE_MIN_SPEED:
        course = math.degrees(math.atan2(east, north)) % 360.0
    else:
        course = heading
    roll, pitch = _roll_pitch(quaternion)

    stamp = _stamp_seconds(message)
    acceleration = (0.0, 0.0, 0.0)
    heading_acceleration = 0.0
    if previous is not None and stamp is not None and previous.stamp is not None:
        dt = stamp - previous.stamp
        if 0.0 < dt <= DIFFERENCE_MAX_GAP:
            world_acceleration = tuple(
                (current - last) / dt for current, last in zip((east, north, up), previous.velocity)
            )
            acceleration = _rotate_back(rotation, world_acceleration)
            heading_acceleration = (heading_rate - previous.heading_rate) / dt

    payload = {
        "longitude": round(float(longitude), 10),
        "latitude": round(float(latitude), 10),
        # 协议：水面舰艇高度（深度）填 0。
        "height": 0.0,
        "speed": speed_knots,
        "course": course,
        "heading": heading,
        "headingAcc": heading_acceleration,
        "eastSpeed": east * KNOTS_PER_METRE_PER_SECOND,
        "northSpeed": north * KNOTS_PER_METRE_PER_SECOND,
        # 向上为正。
        "verticalSpeed": up * KNOTS_PER_METRE_PER_SECOND,
        # ROS 俯仰角正值是艏向下，协议艏向上为正，取反（加 0.0 免得发出 -0.0）；ROS 横滚正值就是右舷向下。
        "pitch": -math.degrees(pitch) + 0.0,
        "rolling": math.degrees(roll),
        "angularX": math.degrees(body_rate[0]),
        "angularY": math.degrees(body_rate[1]),
        "angularZ": math.degrees(body_rate[2]),
        "accX": acceleration[0],
        "accY": acceleration[1],
        "accZ": acceleration[2],
        "deviceState": DEVICE_STATE_NORMAL,
    }
    return payload, MotionSample(stamp, (east, north, up), heading_rate)


# 单位四元数（x, y, z, w）转船体 → 世界的旋转矩阵；零四元数按单位阵处理，与只取偏航时的旧行为一致。
def _rotation_matrix(quaternion: tuple[float, float, float, float]) -> tuple[tuple[float, ...], ...]:
    qx, qy, qz, qw = quaternion
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm < 1e-12:
        return ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
    return (
        (1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw), 2.0 * (qx * qz + qy * qw)),
        (2.0 * (qx * qy + qz * qw), 1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qx * qw)),
        (2.0 * (qx * qz - qy * qw), 2.0 * (qy * qz + qx * qw), 1.0 - 2.0 * (qx * qx + qy * qy)),
    )


def _rotate(matrix, vector) -> tuple[float, float, float]:
    return tuple(sum(row[i] * vector[i] for i in range(3)) for row in matrix)


def _rotate_back(matrix, vector) -> tuple[float, float, float]:
    return tuple(sum(matrix[i][column] * vector[i] for i in range(3)) for column in range(3))


# ROS 的横滚、俯仰（Z-Y-X 欧拉角，弧度）。
def _roll_pitch(quaternion: tuple[float, float, float, float]) -> tuple[float, float]:
    qx, qy, qz, qw = quaternion
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm < 1e-12:
        return 0.0, 0.0
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
    roll = math.atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx))))
    return roll, pitch


# 里程计头的时间戳（秒）；没有头或时间为 0（未赋值）时返回 None，不做差分。
def _stamp_seconds(message) -> Optional[float]:
    stamp = getattr(getattr(message, "header", None), "stamp", None)
    if stamp is None:
        return None
    seconds = float(getattr(stamp, "sec", 0)) + float(getattr(stamp, "nanosec", 0)) * 1e-9
    return seconds if seconds > 0.0 else None


def parse_ownship_payload(text: str) -> dict[str, Any]:
    """解析 0411 JSON；若外层带 ``content`` 则使用内层业务对象。"""
    if not isinstance(text, str):
        raise ValueError("0411 payload must be JSON text")
    try:
        root = json.loads(text)
    except (json.JSONDecodeError, TypeError, ValueError) as exc:
        raise ValueError(f"invalid 0411 JSON: {exc}") from exc
    if type(root) is not dict:
        raise ValueError("0411 JSON root must be an object")
    content = root.get("content")
    if type(content) is dict:
        root = content
    return root


def odometry_from_ownship_payload(
    payload: Mapping[str, Any], origin: GeoReference
) -> OwnshipOdometry:
    """把 0411 物理量转回局部 ENU 位姿；只用经纬度、航速、艏向和 angularZ，横漂速度固定为 0。"""
    longitude = _finite_number("longitude", payload.get("longitude"))
    latitude = _finite_number("latitude", payload.get("latitude"))
    speed_knots = _finite_number("speed", payload.get("speed"))
    heading = _finite_number("heading", payload.get("heading"))
    angular_z_deg = _finite_number("angularZ", payload.get("angularZ"))
    if not -20.0 <= speed_knots <= 200.0:
        raise ValueError("0411 speed is outside the documented -20..200 knot range")
    if not -180.0 <= longitude <= 180.0 or not -90.0 <= latitude <= 90.0:
        raise ValueError("0411 coordinates are outside WGS84 ranges")
    x, y, _ = origin.to_local(latitude, longitude)
    yaw = heading_to_yaw(heading)
    half = yaw / 2.0
    return OwnshipOdometry(
        x=float(x),
        y=float(y),
        yaw=float(yaw),
        speed_mps=speed_knots * METRES_PER_SECOND_PER_KNOT,
        angular_z=math.radians(angular_z_deg),
        qx=0.0,
        qy=0.0,
        qz=math.sin(half),
        qw=math.cos(half),
    )


def _finite_number(name: str, value: Any) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a finite number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be a finite number")
    return number


__all__ = [
    "MotionSample",
    "OwnshipEncoder",
    "OwnshipOdometry",
    "odometry_from_ownship_payload",
    "ownship_payload_from_odometry",
    "parse_ownship_payload",
]
