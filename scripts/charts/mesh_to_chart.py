#!/usr/bin/env python3
# 由仿真世界里的 COLLADA 岸线网格生成已知地图：网格高出水面的部分投影成不可通行区，输出 map_server 格式。
"""Generate a known map (chart) from a COLLADA terrain/shore mesh.

Every triangle is placed with the model pose, clipped to the part above the
water level (world z >= ``--level``) and projected to x/y; the union of these
pieces is rasterized with ``perception.chart`` (cell centre inside or edge
through the cell is no-go). The result is written as a Nav2 ``map_server``
map (PGM + YAML) in the world/map frame, readable by ``perception.chart``.

Example (the committed Sydney Regatta chart):
  python3 scripts/charts/mesh_to_chart.py \
      src/sim_env/models/sydney_regatta_shore/meshes/sydney_regatta_shore.dae \
      src/sim_env/config/charts/sydney_regatta.yaml --pose 0 0 0.2 0 --level 0.1 --resolution 1.0
"""
import argparse
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src/core/perception_module/perception"))
from perception.chart import NO_GO, rasterize_polygons  # noqa: E402

COLLADA = "{http://www.collada.org/2005/11/COLLADASchema}"


# 读取 COLLADA 场景里每个 instance_geometry 的三角形，套上节点的累积变换和文件单位，返回 N×3×3（米）。
def collada_triangles(path):
    root = ET.parse(path).getroot()
    unit = root.find(f"{COLLADA}asset/{COLLADA}unit")
    scale = float(unit.get("meter", 1.0)) if unit is not None else 1.0
    up = root.findtext(f"{COLLADA}asset/{COLLADA}up_axis", "Z_UP").strip()
    if up != "Z_UP":
        raise ValueError(f"only Z_UP meshes are supported, got {up}")
    geometries = {g.get("id"): g for g in root.iter(f"{COLLADA}geometry")}

    def triangles(geometry):
        mesh = geometry.find(f"{COLLADA}mesh")
        sources = {s.get("id"): s for s in mesh.findall(f"{COLLADA}source")}
        vertices = mesh.find(f"{COLLADA}vertices")
        position = vertices.find(f"{COLLADA}input[@semantic='POSITION']").get("source").lstrip("#")
        values = np.array(sources[position].find(f"{COLLADA}float_array").text.split(), float).reshape(-1, 3)
        result = []
        for primitive in list(mesh.findall(f"{COLLADA}triangles")) + list(mesh.findall(f"{COLLADA}polylist")):
            inputs = primitive.findall(f"{COLLADA}input")
            stride = max(int(i.get("offset", 0)) for i in inputs) + 1
            offset = next(int(i.get("offset", 0)) for i in inputs if i.get("semantic") == "VERTEX")
            indices = np.array(primitive.find(f"{COLLADA}p").text.split(), int).reshape(-1, stride)[:, offset]
            if primitive.tag.endswith("polylist"):
                counts = np.array(primitive.find(f"{COLLADA}vcount").text.split(), int)
                if not (counts == 3).all():
                    raise ValueError("only triangulated polylists are supported")
            result.append(values[indices.reshape(-1, 3)])
        if not result:
            raise ValueError(f"geometry {geometry.get('id')} has no triangles")
        return np.concatenate(result)

    collected = []

    def visit(node, transform):
        matrix = node.find(f"{COLLADA}matrix")
        if matrix is not None:
            transform = transform @ np.array(matrix.text.split(), float).reshape(4, 4)
        for instance in node.findall(f"{COLLADA}instance_geometry"):
            tris = triangles(geometries[instance.get("url").lstrip("#")])
            homogeneous = np.concatenate((tris, np.ones(tris.shape[:2] + (1,))), axis=2)
            collected.append((homogeneous @ transform.T)[..., :3])
        for child in node.findall(f"{COLLADA}node"):
            visit(child, transform)

    for scene in root.iter(f"{COLLADA}visual_scene"):
        for node in scene.findall(f"{COLLADA}node"):
            visit(node, np.eye(4))
    if not collected:
        raise ValueError(f"no geometry instances in {path}")
    return np.concatenate(collected) * scale


# 按模型位姿（x, y, z, 偏航）放到世界坐标。
def place(triangles, x, y, z, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    rotation = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    return triangles @ rotation.T + np.array([x, y, z])


# 每个三角形裁到 z >= level 的部分（Sutherland–Hodgman，单个平面），投影成 x/y 多边形；退化的碎片丢掉。
def land_polygons(triangles, level):
    polygons = []
    for tri in triangles:
        above = tri[:, 2] >= level
        if not above.any():
            continue
        ring = []
        for k in range(3):
            a, b = tri[k], tri[(k + 1) % 3]
            if a[2] >= level:
                ring.append(a[:2])
            if (a[2] >= level) != (b[2] >= level):
                t = (level - a[2]) / (b[2] - a[2])
                ring.append(a[:2] + t * (b[:2] - a[:2]))
        ring = np.array(ring)
        if len(ring) >= 3 and np.ptp(ring[:, 0]) > 1e-6 and np.ptp(ring[:, 1]) > 1e-6:
            polygons.append([ring])
    return polygons


# 写 map_server 格式：不可通行为黑（0），其余为白（254）；YAML 原点是栅格左下角。
def write_map(chart, yaml_path):
    yaml_path = Path(yaml_path)
    image = yaml_path.with_suffix(".pgm")
    pixels = np.where(chart.data == NO_GO, 0, 254).astype(np.uint8)[::-1]
    yaml_path.parent.mkdir(parents=True, exist_ok=True)
    image.write_bytes(b"P5\n%d %d\n255\n" % (chart.width, chart.height) + pixels.tobytes())
    yaml_path.write_text(
        f"# 由 scripts/charts/mesh_to_chart.py 生成；黑色（0）为不可通行，白色（254）为可通行。\n"
        f"image: {image.name}\nmode: trinary\nresolution: {chart.resolution:g}\n"
        f"origin: [{chart.origin_x:g}, {chart.origin_y:g}, 0.0]\n"
        f"negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n", encoding="utf-8")
    return image


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("mesh", help="COLLADA (.dae) shore or terrain mesh")
    parser.add_argument("output", help="output map YAML path; the PGM is written next to it")
    parser.add_argument("--pose", nargs=4, type=float, default=(0.0, 0.0, 0.0, 0.0),
                        metavar=("X", "Y", "Z", "YAW"), help="model pose in the world (m, rad)")
    parser.add_argument("--level", type=float, default=0.1,
                        help="world height above which the mesh counts as land (m, default 0.1)")
    parser.add_argument("--resolution", type=float, default=1.0, help="cell size (m, default 1.0)")
    args = parser.parse_args(argv)
    triangles = place(collada_triangles(args.mesh), *args.pose)
    polygons = land_polygons(triangles, args.level)
    chart = rasterize_polygons(polygons, args.resolution)
    image = write_map(chart, args.output)
    print(f"{len(triangles)} triangles, {len(polygons)} land pieces -> {chart.width}x{chart.height} cells "
          f"at {chart.resolution:g} m, origin ({chart.origin_x:g}, {chart.origin_y:g}), "
          f"no-go {np.mean(chart.data == NO_GO) * 100:.1f}%: {args.output}, {image}")


if __name__ == "__main__":
    main()
