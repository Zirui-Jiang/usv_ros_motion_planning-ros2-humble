"""本船 0411 JSON 编码的纯函数回归。"""

from types import SimpleNamespace
import json
import math

import pytest

from common.geodesy import GeoReference
from usv_ladds_bridge.ownship import (
    OwnshipEncoder,
    odometry_from_ownship_payload,
    ownship_payload_from_odometry,
    parse_ownship_payload,
)


def test_ownship_payload_uses_wgs84_knots_true_heading_and_deg_per_second():
    odom = SimpleNamespace(
        pose=SimpleNamespace(
            pose=SimpleNamespace(
                position=SimpleNamespace(x=0.0, y=0.0),
                orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
            )
        ),
        twist=SimpleNamespace(
            twist=SimpleNamespace(
                linear=SimpleNamespace(x=2.0, y=0.0),
                angular=SimpleNamespace(z=0.1),
            )
        ),
    )

    payload = ownship_payload_from_odometry(odom, GeoReference(30.0, 120.0))

    assert payload["longitude"] == pytest.approx(120.0)
    assert payload["latitude"] == pytest.approx(30.0)
    assert payload["speed"] == pytest.approx(2.0 * 3600.0 / 1852.0)
    assert payload["heading"] == pytest.approx(90.0)
    assert payload["angularZ"] == pytest.approx(0.1 * 180.0 / 3.141592653589793)


def test_ownship_payload_preserves_reverse_longitudinal_speed_sign():
    odom = SimpleNamespace(
        pose=SimpleNamespace(
            pose=SimpleNamespace(
                position=SimpleNamespace(x=0.0, y=0.0),
                orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
            )
        ),
        twist=SimpleNamespace(
            twist=SimpleNamespace(
                linear=SimpleNamespace(x=-1.0, y=0.0),
                angular=SimpleNamespace(z=0.0),
            )
        ),
    )

    payload = ownship_payload_from_odometry(odom, GeoReference(30.0, 120.0))

    assert payload["speed"] == pytest.approx(-3600.0 / 1852.0)


def _odom(x=0.0, y=0.0, yaw=0.0, u=2.0, v=0.0, r=0.1):
    return SimpleNamespace(
        pose=SimpleNamespace(
            pose=SimpleNamespace(
                position=SimpleNamespace(x=x, y=y),
                orientation=SimpleNamespace(
                    x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0)
                ),
            )
        ),
        twist=SimpleNamespace(
            twist=SimpleNamespace(
                linear=SimpleNamespace(x=u, y=v),
                angular=SimpleNamespace(z=r),
            )
        ),
    )


def test_ownship_payload_round_trip_restores_enu_pose_and_longitudinal_speed():
    origin = GeoReference(30.0, 120.0)
    payload = ownship_payload_from_odometry(_odom(x=10.0, y=-4.0, yaw=0.3, u=-1.5, r=-0.2), origin)
    restored = odometry_from_ownship_payload(payload, origin)

    assert restored.x == pytest.approx(10.0, abs=1e-3)
    assert restored.y == pytest.approx(-4.0, abs=1e-3)
    assert restored.yaw == pytest.approx(0.3, abs=1e-6)
    assert restored.speed_mps == pytest.approx(-1.5, abs=1e-9)
    assert restored.angular_z == pytest.approx(-0.2, abs=1e-9)


def test_ownship_decode_drops_lateral_velocity_that_0411_cannot_carry():
    origin = GeoReference(30.0, 120.0)
    payload = ownship_payload_from_odometry(_odom(u=3.0, v=4.0, r=0.0), origin)
    restored = odometry_from_ownship_payload(payload, origin)

    assert restored.speed_mps == pytest.approx(5.0)
    assert payload["speed"] == pytest.approx(5.0 * 3600.0 / 1852.0)


def test_parse_ownship_payload_accepts_wrapped_content_object():
    origin = GeoReference(30.0, 120.0)
    payload = ownship_payload_from_odometry(_odom(), origin)
    wrapped = parse_ownship_payload(
        json.dumps({"head": {"topic": "0411"}, "content": payload})
    )
    restored = odometry_from_ownship_payload(wrapped, origin)
    assert restored.x == pytest.approx(0.0, abs=1e-6)
    assert restored.speed_mps == pytest.approx(2.0)


KNOT = 3600.0 / 1852.0
PROTOCOL_FIELDS = [
    "longitude", "latitude", "height", "speed", "course", "heading", "headingAcc",
    "eastSpeed", "northSpeed", "verticalSpeed", "pitch", "rolling",
    "angularX", "angularY", "angularZ", "accX", "accY", "accZ", "deviceState",
]


# 带时间戳和完整三轴量的里程计替身；quaternion 为 (x, y, z, w)。
def _full_odom(stamp=None, quaternion=(0.0, 0.0, 0.0, 1.0), linear=(0.0, 0.0, 0.0), angular=(0.0, 0.0, 0.0)):
    header = None
    if stamp is not None:
        sec = int(stamp)
        header = SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=int(round((stamp - sec) * 1e9))))
    qx, qy, qz, qw = quaternion
    return SimpleNamespace(
        header=header,
        pose=SimpleNamespace(pose=SimpleNamespace(
            position=SimpleNamespace(x=0.0, y=0.0, z=0.0),
            orientation=SimpleNamespace(x=qx, y=qy, z=qz, w=qw),
        )),
        twist=SimpleNamespace(twist=SimpleNamespace(
            linear=SimpleNamespace(x=linear[0], y=linear[1], z=linear[2]),
            angular=SimpleNamespace(x=angular[0], y=angular[1], z=angular[2]),
        )),
    )


def _yaw_quaternion(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


# 前端要求 0411 字段齐全：按协议 1109 的 19 个字段和顺序发。
def test_ownship_payload_carries_all_protocol_fields_in_order():
    payload = ownship_payload_from_odometry(_odom(), GeoReference(30.0, 120.0))

    assert list(payload) == PROTOCOL_FIELDS
    assert payload["height"] == 0.0 and payload["deviceState"] == 1
    assert all(isinstance(payload[key], (int, float)) for key in PROTOCOL_FIELDS)
    json.dumps(payload, allow_nan=False)


def test_ownship_payload_reports_ground_velocity_and_course_over_ground():
    # 艏向正东（ROS yaw 0），前进 2 m/s、向左横漂 1 m/s：对地向东 2、向北 1。
    payload = ownship_payload_from_odometry(
        _full_odom(linear=(2.0, 1.0, 0.0)), GeoReference(30.0, 120.0)
    )
    assert payload["heading"] == pytest.approx(90.0)
    assert payload["eastSpeed"] == pytest.approx(2.0 * KNOT)
    assert payload["northSpeed"] == pytest.approx(1.0 * KNOT)
    assert payload["verticalSpeed"] == pytest.approx(0.0, abs=1e-12)
    assert payload["course"] == pytest.approx(math.degrees(math.atan2(2.0, 1.0)))

    # 艏向正北倒车：航迹向朝南，与艏向差 180°。
    reverse = ownship_payload_from_odometry(
        _full_odom(quaternion=_yaw_quaternion(math.pi / 2.0), linear=(-1.0, 0.0, 0.0)),
        GeoReference(30.0, 120.0),
    )
    assert min(reverse["heading"], 360.0 - reverse["heading"]) == pytest.approx(0.0, abs=1e-9)
    assert reverse["course"] == pytest.approx(180.0)
    assert reverse["northSpeed"] == pytest.approx(-KNOT)


def test_ownship_course_falls_back_to_heading_when_nearly_stopped():
    payload = ownship_payload_from_odometry(
        _full_odom(quaternion=_yaw_quaternion(math.pi / 4.0), linear=(0.01, 0.0, 0.0)),
        GeoReference(30.0, 120.0),
    )
    assert payload["course"] == pytest.approx(payload["heading"]) == pytest.approx(45.0)


def test_ownship_attitude_signs_follow_protocol_bow_up_and_starboard_down():
    origin = GeoReference(30.0, 120.0)
    # ROS 绕 X 轴（向前）正转：左舷抬起、右舷向下。
    rolled = ownship_payload_from_odometry(
        _full_odom(quaternion=(math.sin(0.05), 0.0, 0.0, math.cos(0.05))), origin
    )
    assert rolled["rolling"] == pytest.approx(math.degrees(0.1))
    assert rolled["pitch"] == pytest.approx(0.0, abs=1e-9)
    # ROS 绕 Y 轴（向左）正转是艏向下，协议艏向上为正。
    pitched = ownship_payload_from_odometry(
        _full_odom(quaternion=(0.0, math.sin(0.05), 0.0, math.cos(0.05))), origin
    )
    assert pitched["pitch"] == pytest.approx(-math.degrees(0.1))
    assert pitched["rolling"] == pytest.approx(0.0, abs=1e-9)


def test_ownship_angular_rates_use_ros_body_axes_in_degrees_per_second():
    payload = ownship_payload_from_odometry(
        _full_odom(angular=(0.01, -0.02, 0.1)), GeoReference(30.0, 120.0)
    )
    assert payload["angularX"] == pytest.approx(math.degrees(0.01))
    assert payload["angularY"] == pytest.approx(math.degrees(-0.02))
    assert payload["angularZ"] == pytest.approx(math.degrees(0.1))


def test_encoder_differences_body_acceleration_and_heading_acceleration():
    encoder = OwnshipEncoder(GeoReference(30.0, 120.0))
    north = _yaw_quaternion(math.pi / 2.0)
    first = encoder.encode(_full_odom(stamp=10.0, quaternion=north, linear=(1.0, 0.0, 0.0)))
    assert (first["accX"], first["accY"], first["accZ"], first["headingAcc"]) == (0.0, 0.0, 0.0, 0.0)

    second = encoder.encode(
        _full_odom(stamp=10.5, quaternion=north, linear=(2.0, 0.0, 0.0), angular=(0.0, 0.0, 0.1))
    )
    assert second["accX"] == pytest.approx(2.0)
    assert second["accY"] == pytest.approx(0.0, abs=1e-9)
    assert second["accZ"] == pytest.approx(0.0, abs=1e-9)
    # 逆时针转艏 0.1 rad/s 是艏向角速度 -5.73°/s，0.5 秒内建立：-11.46°/s²。
    assert second["headingAcc"] == pytest.approx(-math.degrees(0.1) / 0.5)


def test_encoder_reports_zero_derivatives_across_gaps_or_without_stamps():
    encoder = OwnshipEncoder(GeoReference(30.0, 120.0))
    encoder.encode(_full_odom(stamp=10.0, linear=(1.0, 0.0, 0.0)))
    late = encoder.encode(_full_odom(stamp=12.0, linear=(3.0, 0.0, 0.0)))
    assert late["accX"] == 0.0
    backwards = encoder.encode(_full_odom(stamp=11.0, linear=(1.0, 0.0, 0.0)))
    assert backwards["accX"] == 0.0
    unstamped = encoder.encode(_full_odom(linear=(2.0, 0.0, 0.0)))
    assert unstamped["accX"] == 0.0 and unstamped["headingAcc"] == 0.0
