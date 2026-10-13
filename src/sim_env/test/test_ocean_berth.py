# 检查 ocean 世界里的 U 型侧靠泊位：岸壁和两侧凸堤够高能被两种船的单线激光扫到，泊位槽容得下 WAM-V，常用测试点的代价地图里看不到它们；
# 另检查靠泊用细代价地图给矢量平移靠泊留的几何余量。
"""Static geometry checks for the U-shaped side-to berth in ocean.world; parses the SDF without starting Gazebo."""
from pathlib import Path
import math
import re
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from common.collision import footprint_path_is_clear
from common.dynamics import clear_control, step_dynamics
from common.models import AlgorithmStatus, ControlCommand, GridSnapshot, USVModel, VesselState
from controller.translation_controller import TranslationController, TranslationTarget
from usv_navigation.configuration import C, load_project_parameters, section

PACKAGE = Path(__file__).resolve().parents[1]
SOURCE = PACKAGE.parent
WORLD = PACKAGE / "worlds" / "ocean.world"
DYNAMICS = SOURCE / "core/shared/usv_navigation/config/robots/wamv/dynamics_wamv.yaml"
COSTMAPS = SOURCE / "core/perception_module/usv_perception/config/robots"
# 靠船面 y = 10，船在它南侧；泊位中心 x = 65。与世界文件的注释一致。
FACE_Y, BERTH_X = 10.0, 65.0
# WAM-V 靠好后艇中心的 y：靠船面往南半船宽 1.25 米再留 0.5 米间隙。
BERTHED_Y = 8.25
# launch 参数 robot_x / robot_y 的默认值，也是验收起点和值守圆圆心。
SPAWN = (23.0, -10.0)


# 取泊位各碰撞箱体的世界坐标范围：名字 -> (x_min, x_max, y_min, y_max, z_min, z_max)。
def _boxes():
    """The quay model has no pose and only unrotated collision boxes, so each box pose is already in world coordinates."""
    quay = next(model for model in ET.parse(WORLD).getroot().iter("model") if model.get("name") == "quay")
    assert quay.findtext("static") == "true" and quay.find("pose") is None
    boxes = {}
    for collision in quay.iter("collision"):
        x, y, z, *angles = (float(value) for value in collision.findtext("pose").split())
        assert angles == [0.0, 0.0, 0.0]
        sx, sy, sz = (float(value) for value in collision.findtext("geometry/box/size").split())
        boxes[collision.get("name")] = (x - sx / 2, x + sx / 2, y - sy / 2, y + sy / 2, z - sz / 2, z + sz / 2)
    assert set(boxes) == {"quay_collision", "wing_west_collision", "wing_east_collision"}
    return boxes


# 点到箱体水平投影的最近距离。
def _distance(x, y, box):
    return math.hypot(max(box[0] - x, x - box[1], 0.0), max(box[2] - y, y - box[3], 0.0))


# WAM-V 船体占用矩形的长和宽，单位米。
def _footprint():
    navigation = yaml.safe_load(DYNAMICS.read_text(encoding="utf-8"))["navigation"]
    return navigation["footprint_length"], navigation["footprint_width"]


# 单线激光装在 base_link 上方 1.35 米（WAM-V）和 0.40 米（Otter），岸壁和凸堤都须从水下一直伸到扫描平面以上。
def test_berth_walls_cross_the_lidar_scan_plane():
    for name, box in _boxes().items():
        assert box[4] < 0.0 and box[5] >= 2.0, name


# 靠船面在 y = 10；WAM-V 停在泊位中心时，船体占用矩形前后各还有至少 5 米岸壁。
def test_quay_face_extends_past_the_berthed_wamv():
    length, _ = _footprint()
    box = _boxes()["quay_collision"]
    assert box[2] == FACE_Y
    assert box[0] <= BERTH_X - length / 2 - 5.0 and box[1] >= BERTH_X + length / 2 + 5.0


# 两侧凸堤紧贴靠船面、与岸壁同高，从岸壁两端一直到泊位槽边；槽以泊位中心对称，开口朝南。
def test_wings_form_a_slot_open_to_the_south_and_centred_on_the_berth():
    boxes = _boxes()
    quay, west, east = boxes["quay_collision"], boxes["wing_west_collision"], boxes["wing_east_collision"]
    for wing in (west, east):
        assert wing[3] == FACE_Y and wing[4:] == quay[4:]
    assert (west[0], east[1]) == (quay[0], quay[1])
    assert west[2] == east[2] < FACE_Y
    assert west[1] < BERTH_X < east[0] and BERTH_X - west[1] == east[0] - BERTH_X


# 泊位槽容得下横移进来的 WAM-V：靠好后船体占用矩形前后离凸堤各至少 1 米，整个船体都在槽内，槽口处还剩至少 2 米进深。
def test_slot_fits_the_berthed_wamv_with_clearance():
    length, width = _footprint()
    boxes = _boxes()
    west, east = boxes["wing_west_collision"], boxes["wing_east_collision"]
    assert BERTH_X - length / 2 - west[1] >= 1.0 and east[0] - (BERTH_X + length / 2) >= 1.0
    assert FACE_Y - (BERTHED_Y + width / 2) == 0.5
    assert BERTHED_Y - width / 2 - west[2] >= 2.0


# 默认出生点、两个验收目标和半径 10 米的值守圆到岸壁和凸堤都超过代价地图的激光标记距离，这些场景的代价地图不受泊位影响。
def test_berth_is_beyond_costmap_marking_range_of_the_usual_test_points():
    for name, box in _boxes().items():
        for robot in ("otter", "wamv"):
            costmap = yaml.safe_load(
                (COSTMAPS / robot / f"global_costmap_params_{robot}.yaml").read_text(encoding="utf-8"))["costmap"]
            marking = costmap["obstacle_layer"]["scan"]["obstacle_max_range"]
            for x, y in (SPAWN, (35.0, -10.0), (23.0, -22.0)):
                assert _distance(x, y, box) > marking, (name, robot, x, y)
            assert _distance(*SPAWN, box) - 10.0 > marking, (name, robot)


# ---- 靠泊用细代价地图（global_costmap_params_wamv_berth.yaml）与矢量平移靠泊的几何余量 ----

BERTH_COSTMAP = COSTMAPS / "wamv" / "global_costmap_params_wamv_berth.yaml"
NAVIGATION_CONFIG = SOURCE / "core/shared/usv_navigation/config"
# 泊前点（离泊点）：泊位正南 13.25 米，船在这里原地转到泊位艏向后横移进槽。
# 取到 y = -5 是为了离泊后切回 5 米一格的航路代价地图时船体不压在障碍格上（见本文件最后一项检查）。
PRE_BERTH_Y = -5.0
# 航控逐拍筛查（clear_control）和决策平移扫掠在船体每侧另加的余量，米。
SCREEN_MARGIN = 0.1


def _costmap(path):
    return yaml.safe_load(path.read_text(encoding="utf-8"))["costmap"]


def _project_values():
    return load_project_parameters(
        NAVIGATION_CONFIG / "robots/wamv/dynamics_wamv.yaml",
        NAVIGATION_CONFIG / "robots/wamv/controller_params_wamv.yaml",
        NAVIGATION_CONFIG / "trajectory_planner/trajectory_planner_params.yaml",
        NAVIGATION_CONFIG / "path_planner/common_planner_params.yaml")


# 把岸壁和凸堤按给定分辨率画成致命格。箱体各边外扩 1 微米：靠船面恰在格线上时把它内侧那一格也算作障碍，
# 对应激光回波落在格线内侧的最坏情况。offset 平移格线，检查另一种对齐。
def _wall_grid(resolution, offset=0.0):
    origin_x, origin_y = 35.0 + offset, -15.0 + offset
    data = np.zeros((round(40.0 / resolution), round(60.0 / resolution)), dtype=np.uint8)
    for x0, x1, y0, y1, _, _ in _boxes().values():
        columns = (math.floor((x0 - 1e-6 - origin_x) / resolution), math.floor((x1 + 1e-6 - origin_x) / resolution))
        rows = (math.floor((y0 - 1e-6 - origin_y) / resolution), math.floor((y1 + 1e-6 - origin_y) / resolution))
        data[max(rows[0], 0):rows[1] + 1, max(columns[0], 0):columns[1] + 1] = 254
    return GridSnapshot(data, resolution, origin_x, origin_y, frame_id="wamv/map")


# 靠泊配置只改分辨率和窗口边长，其余与 WAM-V 默认代价地图逐项相同；窗口要容得下默认出生点到泊前点的航渡。
def test_berth_costmap_only_refines_resolution_and_window():
    default = _costmap(COSTMAPS / "wamv" / "global_costmap_params_wamv.yaml")
    berth = _costmap(BERTH_COSTMAP)
    changed = {key for key in default.keys() | berth.keys() if default.get(key) != berth.get(key)}
    assert changed == {"resolution", "width", "height"}
    assert berth["resolution"] == 0.1 and berth["width"] == berth["height"]
    length, width = _footprint()
    # 滚动窗口以艇为中心：下发靠泊时泊前点连同船体都要落在地图内。
    transit = math.hypot(BERTH_X - SPAWN[0], PRE_BERTH_Y - SPAWN[1])
    assert berth["width"] / 2 - transit >= math.hypot(length, width) / 2


# 泊前点原地转艏和横移进槽的整段扫掠（每侧加筛查余量）在细代价地图上无碰撞，两种格线对齐都成立。
def test_fine_costmap_keeps_the_alignment_turn_and_translation_sweep_clear():
    length, width = _footprint()
    resolution = _costmap(BERTH_COSTMAP)["resolution"]
    for offset in (0.0, resolution / 2):
        grid = _wall_grid(resolution, offset)
        for heading in np.linspace(-math.pi, math.pi, 16, endpoint=False):
            assert footprint_path_is_clear(
                grid, [(BERTH_X, PRE_BERTH_Y, heading), (BERTH_X, PRE_BERTH_Y, 0.0), (BERTH_X, BERTHED_Y, 0.0)],
                length + 2 * SCREEN_MARGIN, width + 2 * SCREEN_MARGIN), (offset, heading)


# 到位判定允许的最坏船位：朝岸偏 position_tolerance、艏向偏 heading_tolerance_deg、还带着 settle_speed 的朝岸速度。
# 细代价地图上它既通过当前船体检查，也通过推力归零后的滑行尾迹筛查；换成 0.25 米一格就通不过，所以分辨率不能再粗。
def test_worst_settled_pose_passes_the_stopping_tail_screen_only_on_the_fine_costmap():
    values = _project_values()
    model = USVModel.from_mapping(section(values, "dynamics."))
    translation = section(values, C + "translation_controller.")
    length, width = _footprint()
    resolution = _costmap(BERTH_COSTMAP)["resolution"]

    def clear(grid, yaw):
        state = VesselState(BERTH_X, BERTHED_Y + translation["position_tolerance"], yaw,
                            v=translation["settle_speed"], frame_id="wamv/map")
        return (footprint_path_is_clear(grid, [state.pose], length, width)
                and clear_control(state, ControlCommand(), grid, model, 0.1, length=length, width=width))

    tolerance = math.radians(translation["heading_tolerance_deg"])
    for offset in (0.0, resolution / 2):
        for yaw in (-tolerance, 0.0, tolerance):
            assert clear(_wall_grid(resolution, offset), yaw), (offset, yaw)
    assert not clear(_wall_grid(0.25), tolerance)


# 泊前点在规划软障碍带之外：到最近墙体的距离大于代价衰减到 254 × obstacle_factor 的距离再加一格，全局搜索不会拒绝这个目标。
def test_pre_berth_point_is_outside_the_planner_soft_obstacle_band():
    values = _project_values()
    costmap = _costmap(BERTH_COSTMAP)
    inflation = costmap["inflation_layer"]
    _, width = _footprint()
    inscribed = width / 2 + costmap["footprint_padding"]
    blocked = inscribed + math.log(252.0 / (254.0 * values["obstacle_factor"])) / inflation["cost_scaling_factor"]
    nearest = min(_distance(BERTH_X, PRE_BERTH_Y, box) for box in _boxes().values())
    assert nearest > min(blocked, inflation["inflation_radius"]) + costmap["resolution"]


# 靠好时激光离靠船面的距离大于激光最小量程，岸壁始终在代价地图里；小于最小量程的回波会被丢掉。
def test_quay_face_stays_inside_the_lidar_range_when_berthed():
    xacro = (PACKAGE / "urdf" / "wamv" / "wamv.urdf.xacro").read_text(encoding="utf-8")
    lidar = re.search(r'<xacro:wamv_multibeam_laser name="lidar"[^>]*\bmin_range="([0-9.]+)"', xacro)
    assert lidar is not None and float(lidar.group(1)) < FACE_Y - BERTHED_Y


# 在细代价地图上闭环跑一次靠泊：从泊前点带艏向偏差出发，每一拍的输出都通过航控的滑行尾迹筛查，最后到位停稳。
# 直接回答“贴岸最后一段会不会被安全筛查误拦”：横向没有主动制动，尾迹靠船体阻尼衰减。
def test_closed_loop_berthing_is_never_blocked_by_the_stopping_tail_screen():
    values = _project_values()
    model = USVModel.from_mapping(section(values, "dynamics."))
    length, width = _footprint()
    grid = _wall_grid(_costmap(BERTH_COSTMAP)["resolution"])
    controller = TranslationController(model, section(values, C + "translation_controller."))
    target = TranslationTarget(((BERTH_X, PRE_BERTH_Y), (BERTH_X, BERTHED_Y)), 0.0)
    state = VesselState(BERTH_X, PRE_BERTH_Y, 0.2, stamp=0.0, frame_id="wamv/map")
    finished = False
    for tick in range(2000):
        command = controller.compute(state, target, 0.1)
        finished = command.status == AlgorithmStatus.GOAL_REACHED
        probe = ControlCommand() if finished else command
        # 进槽之后逐拍检查；之前离墙还远，每 10 拍抽查一次。
        if finished or state.y > 6.0 or tick % 10 == 0:
            assert clear_control(state, probe, grid, model, 0.1, length=length, width=width), (tick, state)
        if finished:
            break
        assert command.status == AlgorithmStatus.SUCCESS
        controller.observe_command(command)
        state = step_dynamics(state, command, model, 0.1)
    assert finished
    assert math.hypot(state.x - BERTH_X, state.y - BERTHED_Y) <= 0.1 and abs(state.psi) <= math.radians(2.0)


# 离泊完成后代价地图切回航路用的粗格（5 米一格，格线在 5 米的整数倍上）。凸堤南端在 y = 3.5，
# 粗格会把 y 0~5 整行、连同槽口正下方都标成障碍。泊前点（离泊点）取在 y = -5：船体以任意艏向都不压到障碍格，
# 之后的普通导航才能起步；原先用过的 y = -0.75 在粗格上是压着障碍的。
def test_departure_point_is_clear_on_the_coarse_route_costmap():
    length, width = _footprint()
    route = _costmap(COSTMAPS / "wamv" / "global_costmap_params_wamv.yaml")
    assert route["resolution"] == 5.0
    grid = _wall_grid(route["resolution"])
    for heading in np.linspace(-math.pi, math.pi, 16, endpoint=False):
        assert footprint_path_is_clear(grid, [(BERTH_X, PRE_BERTH_Y, heading)], length, width), heading
    assert not footprint_path_is_clear(grid, [(BERTH_X, -0.75, 0.0)], length, width)
    # 泊位里面在粗格上整个是障碍，所以靠离泊的平移段必须用细格。
    assert not footprint_path_is_clear(grid, [(BERTH_X, BERTHED_Y, 0.0)], length, width)
