# Sydney Regatta 岸线场景回归：世界、轻量模型、由岸线网格生成的已知地图三者一致，常用出生点在水里且离岸足够远。
import importlib.util
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from perception.chart import NO_GO, load_map_yaml

PACKAGE = Path(__file__).resolve().parents[1]
REPO = PACKAGE.parents[1]
WORLD = PACKAGE / "worlds/sydney_regatta.world"
MODEL = PACKAGE / "models/sydney_regatta_shore"
CHART = PACKAGE / "config/charts/sydney_regatta.yaml"


def _tool():
    spec = importlib.util.spec_from_file_location("mesh_to_chart", REPO / "scripts/charts/mesh_to_chart.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _world():
    return ET.parse(WORLD).getroot().find("world")


def _clearance(chart, x, y):
    """Distance (m) from (x, y) to the nearest no-go cell centre within 50 m."""
    i = int(math.floor((y - chart.origin_y) / chart.resolution))
    j = int(math.floor((x - chart.origin_x) / chart.resolution))
    r = int(50 / chart.resolution)
    window = chart.data[max(0, i - r):i + r + 1, max(0, j - r):j + r + 1]
    rows, cols = np.nonzero(window == NO_GO)
    if not len(rows):
        return math.inf
    dy = (rows + max(0, i - r) - i) * chart.resolution
    dx = (cols + max(0, j - r) - j) * chart.resolution
    return float(np.hypot(dx, dy).min())


# 验证：世界沿用 ocean.world 的坐标原点，岸线模型放在原 VRX 世界的 z = 0.2，且没有泊位。
def test_world_reuses_ocean_origin_and_places_the_shore():
    world, ocean = _world(), ET.parse(PACKAGE / "worlds/ocean.world").getroot().find("world")
    for tag in ("latitude_deg", "longitude_deg", "heading_deg"):
        assert world.find(f"spherical_coordinates/{tag}").text == ocean.find(f"spherical_coordinates/{tag}").text
    includes = {node.findtext("name"): node for node in world.findall("include")}
    assert includes["sydney_regatta_shore"].findtext("uri") == "model://sim_env/models/sydney_regatta_shore"
    assert [float(v) for v in includes["sydney_regatta_shore"].findtext("pose").split()] == [0, 0, 0.2, 0, 0, 0]
    assert {model.get("name") for model in world.findall("model")} == {"ocean_waves"}


# 验证：模型的显示与碰撞都指向仓库里的岸线网格，并保留 CC BY 4.0 署名。
def test_model_uses_the_shore_mesh_with_attribution():
    link = ET.parse(MODEL / "model.sdf").getroot().find("model/link")
    for kind in ("visual", "collision"):
        uri = link.find(f"{kind}/geometry/mesh/uri").text
        assert uri == "model://sim_env/models/sydney_regatta_shore/meshes/sydney_regatta_shore.dae"
    assert (MODEL / "meshes/sydney_regatta_shore.dae").is_file()
    config = (MODEL / "model.config").read_text(encoding="utf-8")
    assert "CC BY 4.0" in config and "fuel.gazebosim.org/1.0/openrobotics/models/sydney_regatta" in config


# 验证：仓库里的地图就是用生成工具从同一份网格、同一组参数得到的结果，网格或参数一改就会失败。
def test_chart_matches_the_shore_mesh():
    tool = _tool()
    chart = load_map_yaml(CHART)
    triangles = tool.place(tool.collada_triangles(MODEL / "meshes/sydney_regatta_shore.dae"), 0, 0, 0.2, 0)
    expected = tool.rasterize_polygons(tool.land_polygons(triangles, 0.1), 1.0)
    assert (chart.resolution, chart.origin_x, chart.origin_y) == (1.0, expected.origin_x, expected.origin_y)
    assert np.array_equal(chart.data == NO_GO, expected.data == NO_GO)
    assert 0.2 < np.mean(chart.data == NO_GO) < 0.35


# 远距离规划用的测试点：默认出生点在南赛道；北湖起点取在 VRX 原出生点 (-532, 162) 东北约 30 米（原点离岸只有约 6 米）。
# 北湖两组场景：起点 → 半岛西侧（直线横穿约 400 米宽的码头半岛），东支湖 → 西北湖湾（直线穿过北岸陆地）。
TEST_POINTS = {"south_spawn": (23.0, -10.0), "north_start": (-520.0, 190.0), "peninsula_west": (-985.0, 140.0),
               "east_arm": (520.0, 230.0), "northwest_bay": (-760.0, 600.0)}


# 验证：测试用的出生点和目标点都在水里，离岸都超过 10 米。
def test_test_points_are_in_open_water():
    chart = load_map_yaml(CHART)
    for name, (x, y) in TEST_POINTS.items():
        assert _clearance(chart, x, y) > 10.0, name
