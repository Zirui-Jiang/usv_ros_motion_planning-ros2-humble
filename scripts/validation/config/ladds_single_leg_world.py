#!/usr/bin/env python3
"""Create a runtime-only copy of an SDF world with the 0211 ENU origin, optionally with wind and waves."""

import argparse
import math
from pathlib import Path
import re
import xml.etree.ElementTree as ET


LATITUDE = "30.5453"
LONGITUDE = "114.392931"
# 风作用的船：模型名和受力的 link（世界文件里原来写的 wamv/base_link 找不到，风一直没作用到船上）。
# 系数是风力 = 系数 × 风速²（船体系纵向、横向，牛），第三项是转艏力矩系数；WAM-V 取 VRX 的值，Otter 沿用 -eso 试验的值。
WIND_OBJECTS = (("wamv", ".5 .5 .33"), ("otter", ".5 .5 .12"))
# 阵风：风速的随机部分按一阶滤波变化，时间常数（秒）。
GUST_TIME_CONSTANT = 2.0


def replace_single(text, tag, value):
    pattern = rf"(<{tag}>\s*)[^<]+?(\s*</{tag}>)"
    updated, count = re.subn(pattern, rf"\g<1>{value}\g<2>", text)
    if count != 1:
        raise ValueError(f"world must contain exactly one <{tag}> element; found {count}")
    return updated


# 风：平均风速（米/秒）、风从哪个方向吹来（真北顺时针度，0 为北风）、阵风的随机幅度（米/秒）。
# 风插件的 wind_direction 是风吹去的方向（正东起逆时针度），换算为 270 - 来向。风作用对象整组换成 WIND_OBJECTS。
def set_wind(text, speed, from_deg, gust):
    plugins = re.findall(r"<plugin[^>]*libusv_gazebo_wind_plugin\.so[^>]*>.*?</plugin>", text, flags=re.S)
    if len(plugins) != 1:
        raise ValueError(f"world must contain exactly one usv_gazebo_wind_plugin to set the wind; found {len(plugins)}")
    plugin = plugins[0]
    objects = "".join(
        f"\n      <wind_obj>\n        <name>{name}</name>\n        <link_name>base_link</link_name>\n"
        f"        <coeff_vector>{coeff}</coeff_vector>\n      </wind_obj>" for name, coeff in WIND_OBJECTS)
    updated = re.sub(r"\s*<wind_obj>.*?</wind_obj>", "", plugin, flags=re.S)
    updated = re.sub(r"(<plugin[^>]*>)", lambda match: match.group(1) + objects, updated, count=1)
    for tag, value in (("wind_direction", f"{(270.0 - from_deg) % 360.0:g}"),
                       ("wind_mean_velocity", f"{speed:g}"),
                       ("var_wind_gain_constants", f"{gust:g}"),
                       ("var_wind_time_constants", f"{GUST_TIME_CONSTANT:g}")):
        updated = replace_single(updated, tag, value)
    return text.replace(plugin, updated)


# 波浪：PMS 谱的幅值增益和峰值周期（秒），水面物理和画面两处 <wave> 一起改。
# 波浪插件只改浮力（升沉、横摇、纵摇），不给船水平力：船随漂靠的是风。
def set_waves(text, gain, period):
    blocks = re.findall(r"<wave>.*?</wave>", text, flags=re.S)
    if not blocks:
        raise ValueError("world has no <wave> block to set the waves")
    for block in blocks:
        updated = replace_single(block, "gain", f"{gain:g}")
        if period is not None:
            updated = replace_single(updated, "period", f"{period:g}")
        text = text.replace(block, updated)
    return text


def finite(name, value, minimum, inclusive=True):
    if value is None:
        return None
    if not math.isfinite(value) or (value < minimum if inclusive else value <= minimum):
        raise ValueError(f"{name} must be a finite number {'>=' if inclusive else '>'} {minimum:g}")
    return value


def main():
    parser = argparse.ArgumentParser(
        description="Copy an existing Gazebo world, replace its WGS84 ENU origin and optionally set wind and waves")
    parser.add_argument("--source", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--wind-speed", type=float, help="mean wind speed, m/s (omit to keep the world's wind)")
    parser.add_argument("--wind-from", type=float, default=0.0,
                        help="direction the wind blows from, degrees clockwise from true north (default 0)")
    parser.add_argument("--wind-gust", type=float, help="random gust amplitude, m/s (default 20%% of the mean)")
    parser.add_argument("--wave-gain", type=float, help="PMS wave gain (omit to keep the world's waves)")
    parser.add_argument("--wave-period", type=float, help="PMS peak wave period, s (default: keep)")
    args = parser.parse_args()
    speed = finite("--wind-speed", args.wind_speed, 0.0)
    gust = finite("--wind-gust", args.wind_gust, 0.0)
    if not math.isfinite(args.wind_from):
        raise ValueError("--wind-from must be finite")
    gain = finite("--wave-gain", args.wave_gain, 0.0)
    period = finite("--wave-period", args.wave_period, 0.0, inclusive=False)
    if period is not None and gain is None:
        raise ValueError("--wave-period needs --wave-gain")

    source = args.source.resolve(strict=True)
    if source == args.output.resolve():
        raise ValueError("output must be an independent world copy")
    raw = source.read_bytes()
    text = raw.decode("utf-8")
    root = ET.fromstring(text)
    worlds = [root] if root.tag == "world" else root.findall("world")
    if len(worlds) != 1:
        raise ValueError("source must contain exactly one SDF world")
    coordinates = worlds[0].find("spherical_coordinates")
    if coordinates is None:
        raise ValueError("source world has no spherical_coordinates")
    if coordinates.findtext("surface_model", "").strip() != "EARTH_WGS84":
        raise ValueError("source world must use EARTH_WGS84")
    if coordinates.findtext("world_frame_orientation", "").strip() != "ENU":
        raise ValueError("source world must use ENU")

    for tag, value in (("latitude_deg", LATITUDE), ("longitude_deg", LONGITUDE),
                       ("elevation", "0"), ("heading_deg", "0")):
        text = replace_single(text, tag, value)
    if speed is not None:
        text = set_wind(text, speed, args.wind_from, 0.2 * speed if gust is None else gust)
    if gain is not None:
        text = set_waves(text, gain, period)
    # Parse the result before writing so a malformed copy can never reach Gazebo.
    ET.fromstring(text)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_bytes(text.encode("utf-8"))


if __name__ == "__main__":
    main()
