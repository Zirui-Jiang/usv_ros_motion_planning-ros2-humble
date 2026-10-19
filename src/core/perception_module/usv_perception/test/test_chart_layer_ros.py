"""Known map through the real chart node and costmap_support_node (远距离规划第二阶段第 2 步).

Checks what the design left open: a Nav2 StaticLayer in a rolling window whose
resolution differs from the map writes the map's no-go cells at the right
world position, and keeps them there as the window rolls. (2026-10-19: in the
installed Humble StaticLayer a later static layer overwrites an earlier one in
a rolling window even with use_maximum, so the launch refuses to combine the
chart and LaDDS layers.) Only the process groups started here are signalled.
"""
import math
import os
import signal
import subprocess
import tempfile
import time

import numpy as np
import pytest
import yaml

rclpy = pytest.importorskip("rclpy")
from ament_index_python.packages import get_package_prefix  # noqa: E402
from geometry_msgs.msg import TransformStamped  # noqa: E402
from nav2_msgs.msg import Costmap  # noqa: E402
from tf2_ros import StaticTransformBroadcaster  # noqa: E402

NAMESPACE = "chart_layer_test"


def write_chart(directory):
    # 200×200 米、1 米一格，原点 (-100, -100)；不可通行块 x 10..20、y -5..5。
    pixels = np.full((200, 200), 254, dtype=np.uint8)
    pixels[95:105, 110:120] = 0
    image = os.path.join(directory, "chart.pgm")
    with open(image, "wb") as stream:
        stream.write(b"P5\n200 200\n255\n" + pixels[::-1].tobytes())
    path = os.path.join(directory, "chart.yaml")
    with open(path, "w", encoding="utf-8") as stream:
        stream.write("image: chart.pgm\nresolution: 1.0\norigin: [-100.0, -100.0, 0.0]\n"
                     "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\nmode: trinary\n")
    return path


def costmap_parameters(directory):
    layer = {"plugin": "nav2_costmap_2d::StaticLayer", "enabled": True,
             "map_subscribe_transient_local": True, "subscribe_to_updates": False}
    values = {
        "global_frame": f"{NAMESPACE}/map", "robot_base_frame": f"{NAMESPACE}/base_link", "use_sim_time": False,
        "update_frequency": 4.0, "publish_frequency": 4.0, "transform_tolerance": 0.5,
        "resolution": 0.5, "width": 100, "height": 100, "rolling_window": True, "track_unknown_space": False,
        "footprint": "[[-1.1, -0.6], [1.1, -0.6], [1.1, 0.6], [-1.1, 0.6]]", "always_send_full_costmap": True,
        "plugins": ["chart_layer", "inflation_layer"],
        "chart_layer": {**layer, "map_topic": f"/{NAMESPACE}/chart/obstacle_grid"},
        "inflation_layer": {"plugin": "nav2_costmap_2d::InflationLayer", "enabled": True,
                            "cost_scaling_factor": 2.0, "inflation_radius": 3.0},
    }
    path = os.path.join(directory, "costmap.yaml")
    with open(path, "w", encoding="utf-8") as stream:
        yaml.safe_dump({f"/{NAMESPACE}/costmap": {"ros__parameters": values}}, stream)
    return path


def start(command, log):
    return subprocess.Popen(command, stdout=open(log, "w"), stderr=subprocess.STDOUT, start_new_session=True)


# 失败时附上收到的代价地图概况和两个子进程日志末尾，便于区分"没收到地图"和"静态层没画上"。
def diagnose(message, directory):
    lines = []
    if message is None:
        lines.append("no costmap_raw received")
    else:
        meta = message.metadata
        values = np.asarray(message.data)
        lines.append(f"costmap {meta.size_x}x{meta.size_y} at {meta.resolution} origin "
                     f"({meta.origin.position.x:.1f}, {meta.origin.position.y:.1f}) frame {message.header.frame_id}; "
                     f"lethal {int((values == 254).sum())}, nonzero {int((values > 0).sum())}")
    for name in ("chart.log", "costmap.log"):
        path = os.path.join(directory, name)
        if os.path.exists(path):
            with open(path, encoding="utf-8", errors="replace") as stream:
                lines.append(f"--- {name}:\n" + "".join(stream.readlines()[-15:]))
    return "\n".join(lines)


def stop(process):
    for sig, wait in ((signal.SIGINT, 10.0), (signal.SIGTERM, 5.0), (signal.SIGKILL, 5.0)):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            return
        try:
            process.wait(wait)
            return
        except subprocess.TimeoutExpired:
            continue


def cost_at(message, x, y):
    meta = message.metadata
    j = int(math.floor((x - meta.origin.position.x) / meta.resolution))
    i = int(math.floor((y - meta.origin.position.y) / meta.resolution))
    if not (0 <= i < meta.size_y and 0 <= j < meta.size_x):
        return None
    return int(message.data[i * meta.size_x + j])


# 验证：滚动窗口里 0.5 米格的代价地图把 1 米格地图上的禁航块画在正确位置，膨胀层照常生效；
# 船移动后窗口跟着滚动，禁航块仍在原世界坐标上。
def test_chart_layer_marks_no_go_cells_in_the_rolling_costmap():
    prefix = get_package_prefix("usv_perception")
    costmap_exe = os.path.join(prefix, "lib/usv_perception/costmap_support_node")
    chart_exe = os.path.join(prefix, "lib/usv_perception/perception_chart_node")
    assert os.access(costmap_exe, os.X_OK) and os.path.isfile(chart_exe), "build and source usv_perception first"
    rclpy.init()
    node = rclpy.create_node("chart_layer_probe", namespace=NAMESPACE)
    broadcaster = StaticTransformBroadcaster(node)
    latest = {}
    node.create_subscription(Costmap, f"/{NAMESPACE}/costmap_raw", lambda m: latest.update(costmap=m), 10)
    processes = []

    def move(x, y):
        transform = TransformStamped()
        transform.header.stamp = node.get_clock().now().to_msg()
        transform.header.frame_id, transform.child_frame_id = f"{NAMESPACE}/map", f"{NAMESPACE}/base_link"
        transform.transform.translation.x, transform.transform.translation.y = x, y
        transform.transform.rotation.w = 1.0
        broadcaster.sendTransform(transform)

    def wait_for(condition, timeout=30.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            message = latest.get("costmap")
            if message is not None and condition(message):
                return message
        return None

    with tempfile.TemporaryDirectory() as directory:
        try:
            move(0.0, 0.0)
            processes.append(start([chart_exe, "--ros-args", "-r", f"__ns:=/{NAMESPACE}",
                                    "-p", f"map_file:={write_chart(directory)}"], os.path.join(directory, "chart.log")))
            processes.append(start([costmap_exe, "--ros-args", "-r", f"__ns:=/{NAMESPACE}", "-r", "__node:=costmap",
                                    "--params-file", costmap_parameters(directory)],
                                   os.path.join(directory, "costmap.log")))
            first = wait_for(lambda m: cost_at(m, 15.0, 0.0) == 254)
            assert first is not None, "chart no-go block never appeared as lethal\n" + diagnose(
                latest.get("costmap"), directory)
            assert first.metadata.resolution == pytest.approx(0.5)
            assert cost_at(first, 10.25, 0.0) == 254 and cost_at(first, 19.75, -4.75) == 254
            assert cost_at(first, -15.0, 0.0) == 0 and cost_at(first, 15.0, 20.0) == 0
            assert 0 < cost_at(first, 21.0, 0.0) < 254
            move(30.0, 5.0)
            moved = wait_for(lambda m: m.metadata.origin.position.x > -40.0 and cost_at(m, 15.0, 0.0) == 254)
            assert moved is not None, "rolling window did not keep the block at its world position\n" + diagnose(
                latest.get("costmap"), directory)
            assert cost_at(moved, 25.0, 0.0) == 0
        finally:
            for process in processes:
                stop(process)
            node.destroy_node()
            rclpy.shutdown()
