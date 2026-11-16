# 仿真目标船场景：读取场景 YAML，按航向航速或航点折线匀速运动，给出任意时刻的位置、艏向和速度（与 ROS 无关）。
"""Target-vessel scenarios for collision-avoidance simulation.

Coordinates are the own vessel's map frame (= Gazebo world in this project),
metres; ``heading_deg`` uses the map convention: 0 = +x (east), counter-
clockwise positive. Each target starts ``start_delay`` seconds after the
scenario is triggered and then moves at constant ``speed`` either along its
heading or along ``waypoints``; after the last waypoint it keeps its last
heading (``end: continue``) or stops (``end: stop``).
"""
from dataclasses import dataclass
import math
from pathlib import Path

import yaml

_FIELDS = {"id", "x", "y", "heading_deg", "speed", "length", "width", "height", "start_delay", "waypoints", "end",
           "category", "model"}
# 目标船可选的外形：名字 → (网格在 sim_env 包里的相对路径, 网格相对船体的 z 偏移米, 绕 z 的转角弧度)，取自各船模 xacro 的 visual。
# 不写 model 时是盒子。外形只影响显示，碰撞体和上报的尺寸仍按 length/width/height。
TARGET_MODELS = {"otter": ("meshes/otter/otter.dae", 0.6, -math.pi / 2)}


# 一条目标船的运动计划：起点、初始艏向（弧度）、航速米/秒、尺寸米、延迟秒、航点 [(x, y), ...]。
@dataclass(frozen=True)
class TargetPlan:
    id: str
    x: float
    y: float
    heading: float
    speed: float
    length: float = 8.0
    width: float = 3.0
    height: float = 2.0
    start_delay: float = 0.0
    waypoints: tuple = ()
    end: str = "continue"
    category: str = ""
    model: str = ""

    @property
    def radius(self):
        return 0.5 * math.hypot(self.length, self.width)

    # 场景触发后 elapsed 秒时的 (x, y, 艏向, vx, vy)；触发前（elapsed 为 None）或延迟期间停在起点。
    def state(self, elapsed):
        if elapsed is None or elapsed < self.start_delay or self.speed <= 0:
            return self.x, self.y, self.heading, 0.0, 0.0
        travel = self.speed * (elapsed - self.start_delay)
        x, y, heading = self.x, self.y, self.heading
        for wx, wy in self.waypoints:
            leg = math.hypot(wx - x, wy - y)
            if leg < 1e-9:
                continue
            heading = math.atan2(wy - y, wx - x)
            if travel <= leg:
                return (x + travel * math.cos(heading), y + travel * math.sin(heading), heading,
                        self.speed * math.cos(heading), self.speed * math.sin(heading))
            travel -= leg
            x, y = wx, wy
        if self.waypoints and self.end == "stop":
            return x, y, heading, 0.0, 0.0
        return (x + travel * math.cos(heading), y + travel * math.sin(heading), heading,
                self.speed * math.cos(heading), self.speed * math.sin(heading))


# 校验并解析一条目标；缺省尺寸 8×3 米、高 2 米。
def parse_target(values, index=0):
    if not isinstance(values, dict):
        raise ValueError(f"target #{index} must be a mapping")
    unknown = set(values) - _FIELDS
    if unknown:
        raise ValueError(f"target #{index}: unknown fields {sorted(unknown)}")
    try:
        plan = TargetPlan(
            id=str(values.get("id", f"target{index}")), x=float(values["x"]), y=float(values["y"]),
            heading=math.radians(float(values.get("heading_deg", 0.0))), speed=float(values.get("speed", 0.0)),
            length=float(values.get("length", 8.0)), width=float(values.get("width", 3.0)),
            height=float(values.get("height", 2.0)), start_delay=float(values.get("start_delay", 0.0)),
            waypoints=tuple((float(p[0]), float(p[1])) for p in values.get("waypoints") or ()),
            end=str(values.get("end", "continue")), category=str(values.get("category", "")).strip().lower(),
            model=str(values.get("model", "")).strip().lower())
    except (KeyError, TypeError, ValueError, IndexError) as error:
        raise ValueError(f"target #{index}: {error}") from None
    numbers = (plan.x, plan.y, plan.heading, plan.speed, plan.length, plan.width, plan.height, plan.start_delay,
               *(v for p in plan.waypoints for v in p))
    if not all(math.isfinite(v) for v in numbers):
        raise ValueError(f"target #{index}: values must be finite")
    if plan.speed < 0 or min(plan.length, plan.width, plan.height) <= 0 or plan.start_delay < 0:
        raise ValueError(f"target #{index}: speed and delay must be nonnegative, dimensions positive")
    if plan.end not in ("continue", "stop"):
        raise ValueError(f"target #{index}: end must be continue or stop")
    if plan.model and plan.model not in TARGET_MODELS:
        raise ValueError(f"target #{index}: model must be one of {sorted(TARGET_MODELS)} or empty")
    if not plan.id or not all(c.isalnum() or c in "_-" for c in plan.id):
        raise ValueError(f"target #{index}: id must contain only letters, digits, '_' or '-'")
    return plan


# 读取场景映射 {targets: [...]}；编号不能重复。
def parse_scenario(values):
    if not isinstance(values, dict) or not isinstance(values.get("targets"), list):
        raise ValueError("scenario must be a mapping with a 'targets' list")
    plans = tuple(parse_target(item, index) for index, item in enumerate(values["targets"]))
    ids = [plan.id for plan in plans]
    if len(set(ids)) != len(ids):
        raise ValueError("target ids must be unique")
    return plans


def load_scenario(path):
    with Path(path).open(encoding="utf-8") as stream:
        return parse_scenario(yaml.safe_load(stream))


# 场景可选的本船目标点 own_goal: [x, y]（验收脚本用）；没写时返回 default。
def scenario_goal(path, default):
    with Path(path).open(encoding="utf-8") as stream:
        values = yaml.safe_load(stream) or {}
    goal = values.get("own_goal")
    if goal is None:
        return tuple(default)
    if not isinstance(goal, (list, tuple)) or len(goal) != 2 or not all(math.isfinite(float(v)) for v in goal):
        raise ValueError("own_goal must be [x, y]")
    return float(goal[0]), float(goal[1])


# Gazebo 里的目标船模型：静态盒子（能被激光扫到，位置由节点逐拍设置），船艏加一块白色标记显示艏向。
def model_sdf(name, plan):
    if plan.model:
        # 指定了外形：显示用船模网格（模型原点在 0.5*height-0.5 高处，网格按水面对齐），碰撞体仍是盒子。
        mesh, lift, turn = TARGET_MODELS[plan.model]
        return f"""<sdf version="1.6"><model name="{name}"><static>true</static><link name="hull">
<collision name="collision"><geometry><box><size>{plan.length} {plan.width} {plan.height}</size></box></geometry></collision>
<visual name="visual"><pose>0 0 {lift - (0.5 * plan.height - 0.5)} 0 0 {turn}</pose>
<geometry><mesh><uri>model://sim_env/{mesh}</uri></mesh></geometry></visual>
</link></model></sdf>"""
    bow = min(1.0, 0.2 * plan.length)
    return f"""<sdf version="1.6"><model name="{name}"><static>true</static><link name="hull">
<collision name="collision"><geometry><box><size>{plan.length} {plan.width} {plan.height}</size></box></geometry></collision>
<visual name="visual"><geometry><box><size>{plan.length} {plan.width} {plan.height}</size></box></geometry>
<material><ambient>0.85 0.35 0.1 1</ambient><diffuse>0.85 0.35 0.1 1</diffuse></material></visual>
<visual name="bow"><pose>{0.5 * plan.length - 0.5 * bow} 0 {0.5 * plan.height + 0.05} 0 0 0</pose>
<geometry><box><size>{bow} {plan.width} 0.1</size></box></geometry>
<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse></material></visual>
</link></model></sdf>"""
