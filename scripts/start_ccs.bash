#!/usr/bin/env bash
# CCS 测试平台联调入口：起感知、决策和 CCS 适配节点，适配节点按协议 109 版连平台的 13145 端口。
# 默认本船、目标、航线走后端转来的 LaDDS 0411/0141/0211，同时起 LaDDS 桥和 0211 航路适配器（经 Windows 中继）。
set -euo pipefail
export PATH="/usr/bin:/bin:$PATH"
unset PYTHONHOME

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
default_base="$HOME/.local/share/usv_ros_motion_planning/base/install"
base_install="${CCS_BASE_INSTALL:-}"
profile_install="${CCS_INSTALL:-$(cd -- "$script_dir/.." && pwd -P)/install}"
host="${CCS_HOST:-127.0.0.1}"
port="${CCS_PORT:-13145}"
state_source="${CCS_STATE_SOURCE:-dds}"
relay_host="${LADDS_RELAY_HOST:-}"
relay_port="${LADDS_RELAY_PORT:-17880}"
origin=""
sda_nm=""
bridge_params=""
ccs_controller=""
launch_arguments=()
# 导航参数以 WAM-V 配置为底，叠加 usv_ccs_bridge/config/navigation_overrides.yaml 里的救助艇参数。
robot=wamv

usage() {
    cat <<EOF
Usage: bash ${0##*/} [options] [-- ROS_LAUNCH_ARGUMENTS...]

Starts perception, decision and the CCS adapter.
The adapter connects to the platform over TCP and sends \$COLTYP (encounter
types), \$OSBHV and \$OSCA (avoidance) and \$OSJET (waterjet power and nozzle
azimuth along the decision reference); every @ reply, success or failure, goes
to ccs_replies_<time>.log in the ROS log directory. The protocol handshake
(\$READY, @SCINFO, @SCOS, ...) belongs to another system; set handshake: true
in --bridge-params to have the adapter run it as before.

With --state-source dds (default) the own ship, targets and route come from the
back end as LaDDS 0411, 0141 and 0211; the LaDDS bridge and 0211 route adapter
start too and connect to the Windows relay (start_ladds_route_relay.ps1). With
--state-source platform they come from the platform's own messages instead
(stand-in tests without LaDDS; the adapter then runs the handshake itself and
the stand-in needs --handshake).

Options:
  --host ADDRESS          CCS platform address (default: $host)
  --port PORT             CCS platform port (default: $port; the protocol fixes 13145)
  --state-source SOURCE   dds or platform (default: $state_source)
  --relay-host IPv4       Windows LaDDS relay address, dds only (default: WSL default gateway)
  --relay-port PORT       LaDDS relay port, dds only (default: $relay_port)
  --origin LAT,LON        Map origin for 0411/0141/0211, dds only; put it near the scenario area
                          (default: the origin in usv_ladds_bridge route.yaml)
  --sda-nm NM             Safe distance of approach the collision avoidance plans with, nautical miles;
                          use the platform's pass line times a margin (e.g. 0.5 nm x 1.5 = 0.75).
                          Default: the 0.5 nm in navigation_overrides.yaml (with handshake: true, each
                          scenario's @SCINFO preset times safe_distance_factor instead)
  --bridge-params FILE    Adapter parameter YAML (default: the installed ccs_bridge.yaml)
  --ccs-controller VER    Delivered controller version for controller ccs/ladrc, overriding
                          ccs_controller_version in the adapter YAML: 1024 (ccs_controller,
                          azimuth 0, power difference) or 1104 (ccs_controller_1104, both
                          nozzles deflected together plus power difference, heading gains
                          times adrc_gain_scale_1104 while under way)
  --base-install DIR      Underlay loaded before the workspace install
                          (default: ${base_install:-$default_base when present,
                          else the workspace install})
  --install DIR           Workspace install (default: $profile_install)
  -h, --help              Show this help

For a local test without the platform, run the stand-in first:
  ros2 run usv_ccs_bridge fake_ccs_server --relay-port 17880     # dds: it also stands in for back end and relay
  bash ${0##*/} --relay-host 127.0.0.1
Do not run a LaDDS joint test at the same time: the relay serves one bridge.
Environment defaults: ROS_DOMAIN_ID=45, ROS_LOCALHOST_ONLY=1.
EOF
}

fail() { printf 'ERROR: %s\n' "$*" >&2; exit 2; }

while [[ $# -gt 0 ]]; do
    case "$1" in
        --host) [[ $# -ge 2 ]] || fail '--host requires ADDRESS'; host="$2"; shift 2 ;;
        --port) [[ $# -ge 2 ]] || fail '--port requires PORT'; port="$2"; shift 2 ;;
        --state-source) [[ $# -ge 2 ]] || fail '--state-source requires dds or platform'; state_source="$2"; shift 2 ;;
        --relay-host) [[ $# -ge 2 ]] || fail '--relay-host requires IPv4'; relay_host="$2"; shift 2 ;;
        --relay-port) [[ $# -ge 2 ]] || fail '--relay-port requires PORT'; relay_port="$2"; shift 2 ;;
        --origin) [[ $# -ge 2 ]] || fail '--origin requires LAT,LON'; origin="$2"; shift 2 ;;
        --sda-nm) [[ $# -ge 2 ]] || fail '--sda-nm requires NM'; sda_nm="$2"; shift 2 ;;
        --bridge-params) [[ $# -ge 2 ]] || fail '--bridge-params requires FILE'; bridge_params="$2"; shift 2 ;;
        --ccs-controller) [[ $# -ge 2 ]] || fail '--ccs-controller requires 1024 or 1104'; ccs_controller="$2"; shift 2 ;;
        --base-install) [[ $# -ge 2 ]] || fail '--base-install requires DIR'; base_install="$2"; shift 2 ;;
        --install) [[ $# -ge 2 ]] || fail '--install requires DIR'; profile_install="$2"; shift 2 ;;
        -h|--help) usage; exit 0 ;;
        --) shift; launch_arguments=("$@"); break ;;
        *) fail "unknown option: $1 (put ros2 launch arguments after --)" ;;
    esac
done

[[ "$port" =~ ^[0-9]+$ ]] && (( port >= 1 && port <= 65535 )) || fail '--port must be an integer in [1, 65535]'
[[ "$relay_port" =~ ^[0-9]+$ ]] && (( relay_port >= 1 && relay_port <= 65535 )) \
    || fail '--relay-port must be an integer in [1, 65535]'
[[ "$state_source" == dds || "$state_source" == platform ]] || fail '--state-source must be dds or platform'
[[ -z "$origin" || "$state_source" == dds ]] || fail '--origin only applies to --state-source dds'
[[ -z "$sda_nm" || "$sda_nm" =~ ^[0-9]*[.]?[0-9]+$ ]] || fail '--sda-nm must be a positive number of nautical miles'
[[ -z "$ccs_controller" || "$ccs_controller" == 1024 || "$ccs_controller" == 1104 ]] \
    || fail '--ccs-controller must be 1024 or 1104'
[[ -r /opt/ros/humble/setup.bash ]] || fail 'ROS Humble setup is unavailable'
[[ -r "$profile_install/setup.bash" ]] \
    || fail "workspace install has no setup.bash: $profile_install (build it first: bash scripts/build_ccs.bash)"
if [[ -z "$base_install" ]]; then
    if [[ -r "$default_base/setup.bash" ]]; then
        base_install="$default_base"
    else
        base_install="$profile_install"
    fi
fi
[[ -r "$base_install/setup.bash" ]] || fail "base install has no setup.bash: $base_install"
for argument in "${launch_arguments[@]}"; do
    case "$argument" in
        robot_type:=*|dynamics_config:=*|controller_config:=*|trajectory_config:=*|planner_config:=*|costmap_config:=*|use_sim_time:=*|ladds_obstacles:=*|host:=*|port:=*|bridge_params:=*|state_source:=*|ladds_params:=*|backend:=*|relay_host:=*|relay_port:=*|targets_origin_latitude:=*|targets_origin_longitude:=*|targets_default_radius:=*|safe_distance_nm:=*)
            fail "launch argument is owned by this script: $argument" ;;
    esac
done

set +u
source /opt/ros/humble/setup.bash
source "$base_install/setup.bash"
source "$profile_install/setup.bash"
set -u
command -v ros2 >/dev/null || fail 'ros2 is unavailable after loading the selected installs'
navigation_share="$(ros2 pkg prefix --share usv_navigation)" || fail 'usv_navigation is not installed'
perception_share="$(ros2 pkg prefix --share usv_perception)" || fail 'usv_perception is not installed'
ladds_share="$(ros2 pkg prefix --share usv_ladds_bridge)" || fail 'usv_ladds_bridge is not installed'
ccs_share="$(ros2 pkg prefix --share usv_ccs_bridge)" \
    || fail 'usv_ccs_bridge is not installed: bash scripts/build_ccs.bash'
[[ -n "$bridge_params" ]] || bridge_params="$ccs_share/config/ccs_bridge.yaml"
[[ -r "$bridge_params" ]] || fail "adapter parameters are unreadable: $bridge_params"
if [[ "$state_source" == dds && -z "$relay_host" ]]; then
    relay_host="$(ip -4 route show default | awk 'NR==1 {print $3}')"
    [[ -n "$relay_host" ]] || fail 'no default gateway for the Windows relay; pass --relay-host'
fi

# 中文启动摘要：先列连接关系，下面处理 YAML 时补地图原点、避碰和适配节点设置，最后列运行环境和接下来会看到什么。
printf '==== CCS 联调启动 ====\n'
printf '  平台：%s:%s（本系统作为平台的用户程序，经 TCP 连过去）\n' "$host" "$port"
if [[ "$state_source" == dds ]]; then
    printf '  状态来源：dds（本船、目标、航线来自后端转来的 LaDDS 0411、0141、0211）\n'
    printf '  LaDDS 中继：%s:%s（Windows 上的 start_ladds_route_relay.ps1）\n' "$relay_host" "$relay_port"
    printf '    0411 → /%s/odom；0141 → 障碍栅格和避碰目标列表；0211 → 决策航路服务\n' "$robot"
else
    printf '  状态来源：platform（本船、目标、航线直接取平台报文，只配仿冒平台自测；没有动态避碰的目标列表）\n'
fi

runtime_dir="$(mktemp -d "${TMPDIR:-/tmp}/ccs-navigation.XXXXXX")"
cleanup() { rm -rf -- "$runtime_dir"; }
trap cleanup EXIT INT TERM

# LaDDS 桥参数：安装区 route.yaml 的话题命名空间和坐标系由 otter 换成本船（同 start_ladds_route.bash），再叠覆盖表。
sed -e "s#/otter/#/$robot/#g" -e "s#\"otter/#\"$robot/#g" \
    -e "s#: otter/#: $robot/#g" -e "s#: /otter\\b#: /$robot#g" "$ladds_share/config/route.yaml" \
    > "$runtime_dir/route_renamed.yaml"

# 导航、代价地图和 LaDDS 桥的 YAML 按覆盖表逐键改写；覆盖表里出现底稿没有的键就报错，避免拼错的键悄悄不起作用
# （collision_avoidance 段例外：底稿只写了常用键，其余键由决策启动时按避碰参数表校验）。
# 代价地图另外去掉激光障碍层（平台不给激光），目标船经 0141 障碍层进地图（运动目标规划时抹掉，交给动态避碰）。
python3 - "$ccs_share/config" "$runtime_dir" "$origin" "$sda_nm" "$bridge_params" "$state_source" "$ccs_controller" \
    "$navigation_share/config/robots/$robot/dynamics_$robot.yaml" \
    "$navigation_share/config/robots/$robot/controller_params_$robot.yaml" \
    "$navigation_share/config/trajectory_planner/trajectory_planner_params.yaml" \
    "$navigation_share/config/path_planner/common_planner_params.yaml" \
    "$perception_share/config/robots/$robot/global_costmap_params_$robot.yaml" <<'PY' \
    || fail 'cannot prepare the CCS YAML files'
import math
import os
import sys

import yaml

config, runtime, origin, sda_nm, bridge_params, state_source, ccs_controller, *sources = sys.argv[1:]


def load(path):
    with open(path, encoding="utf-8") as stream:
        return yaml.safe_load(stream)


def dump(document, name):
    with open(os.path.join(runtime, name), "w", encoding="utf-8") as stream:
        yaml.safe_dump(document, stream, allow_unicode=True, sort_keys=False)


def merge(base, patch, path):
    for key, value in patch.items():
        if key not in base:
            if not path.endswith("collision_avoidance."):
                raise SystemExit(f"{path}{key} is not in the base YAML")
            base[key] = value
            continue
        if isinstance(value, dict):
            merge(base[key], value, f"{path}{key}.")
        else:
            base[key] = value


navigation = load(os.path.join(config, "navigation_overrides.yaml"))
# 安全会遇距离不在这里写进 YAML：适配节点运行中下发给决策（--sda-nm 的值；适配节点自己握手时也可按每个场景
# @SCINFO 预设值 × 系数），决策按它相对覆盖表的 0.5 海里同比放大时间、长度尺度
# （usv_decision/avoidance.py 的 safety_distance_overrides）。
for section, source in zip(("dynamics", "controller", "trajectory", "planner"), sources[:4]):
    document = load(source)
    merge(document, navigation.get(section) or {}, f"navigation_overrides {section}: ")
    dump(document, section + ".yaml")
    if section == "planner":
        avoidance = document.get("collision_avoidance") or {}
        distance = float(avoidance.get("safety_distance", 0.0))
        enabled = "" if avoidance.get("enabled", True) else "，已关闭"
        print(f"  避碰：{avoidance.get('local_planner', 'dwa')}{enabled}；尺度按安全会遇距离 {distance / 1852.0:.2f} 海里调")
costmap = load(sources[4])
merge(costmap, navigation.get("costmap") or {}, "navigation_overrides costmap: ")
costmap["costmap"]["plugins"] = [name for name in costmap["costmap"]["plugins"] if name != "obstacle_layer"]
dump(costmap, "costmap.yaml")

ladds = load(os.path.join(runtime, "route_renamed.yaml"))
merge(ladds, load(os.path.join(config, "ladds_overrides.yaml")) or {}, "ladds_overrides: ")
if origin:
    parts = [float(value) for value in origin.split(",")]
    if len(parts) != 2 or not all(math.isfinite(v) for v in parts) or not -90 <= parts[0] <= 90 \
            or not -180 <= parts[1] <= 180:
        raise SystemExit("--origin needs LAT,LON in degrees")
    # 0411、0141、0211 三类报文必须用同一个原点换成地图坐标。
    for node in ("usv_ladds_rx", "usv_ladds_radar", "usv_ladds_route"):
        merge(ladds, {node: {"ros__parameters": {"origin_latitude": parts[0], "origin_longitude": parts[1]}}},
              "--origin ")
dump(ladds, "ladds.yaml")
rx = ladds["usv_ladds_rx"]["ros__parameters"]
if state_source == "dds":
    print(f"  地图原点：{rx['origin_latitude']}, {rx['origin_longitude']}（0411、0141、0211 都按它换成平面坐标）")
# 适配节点参数里与现场流程有关的几项，写进摘要；bash 再读回控制台摘要周期、是否等任务和是否自己握手。
document = load(bridge_params) or {}
bridge = next((value["ros__parameters"] for value in document.values()
               if isinstance(value, dict) and isinstance(value.get("ros__parameters"), dict)), {})
# state_source 为 platform 时适配节点总是自己握手（要用平台的 @SCOS、@DATA100、@ROUTE）。
handshake = bool(bridge.get("handshake", False)) or state_source == "platform"
# --ccs-controller 改写交付控制器版本：适配节点参数另存一份到运行目录（字符串，ROS 参数按字符串声明），launch 用这份。
if ccs_controller:
    if not bridge:
        raise SystemExit(f"--ccs-controller: {bridge_params} has no ros__parameters section")
    bridge["ccs_controller_version"] = ccs_controller
    dump(document, "bridge.yaml")
controller = bridge.get("controller", "ccs")
if controller != "simple":
    controller += f"（交付控制器 {bridge.get('ccs_controller_version', '1024')} 版，推力分配 " \
                  f"{bridge.get('jet_allocation', 'differential')}）"
wait = bool(bridge.get("wait_for_task", True))
if handshake:
    start = "等平台 @BGNSC 开始场景" if bridge.get("require_scenario_start", True) else "收到 @SCOS 即开始场景（不等 @BGNSC）"
    print(f"  适配节点：控制器 {controller}；自己与平台握手，{start}；"
          + ("收到航线任务前不发舵令车钟" if wait else "场景一开始就按初始航速开船"))
else:
    print(f"  适配节点：控制器 {controller}；握手由其他系统负责，只发 $COLTYP、$OSBHV、$OSCA、$OSJET；"
          + ("收到航线任务前不发 $OSJET" if wait else "没有任务时按缺省航速保持艏向"))
log_dir = bridge.get("reply_log_dir") or "ROS 日志目录（ROS_LOG_DIR，缺省 ~/.ros/log）"
print(f"  回执日志：{log_dir} 下的 ccs_replies_<启动时刻>.log，每条 @ 回执一行（成功、失败都记）")
factor = float(bridge.get("safe_distance_factor", 1.5))
if sda_nm:
    print(f"  避碰安全会遇距离：{float(sda_nm):g} 海里（--sda-nm），由适配节点下发给决策")
elif handshake and factor > 0.0:
    print(f"  避碰安全会遇距离：每个场景按平台 @SCINFO 预设值（验收线）× {factor:g}，由适配节点下发给决策")
else:
    print(f"  避碰安全会遇距离：沿用覆盖表的 {distance / 1852.0:.2f} 海里（要按平台验收线留余量请给 --sda-nm）")
with open(os.path.join(runtime, "bridge.settings"), "w", encoding="utf-8") as stream:
    stream.write(f"{float(bridge.get('console_status_period', 5.0)):g} {int(wait)} {int(handshake)}\n")
# 0141 → 避碰目标列表的节点用同一个原点和同一个缺省半径（作为 launch 参数传给 ccs.launch.py）。
with open(os.path.join(runtime, "targets.args"), "w", encoding="utf-8") as stream:
    stream.write(f"targets_origin_latitude:={rx['origin_latitude']}\n"
                 f"targets_origin_longitude:={rx['origin_longitude']}\n"
                 f"targets_default_radius:={float(rx.get('obstacle_default_radius', 30.0))}\n"
                 # --sda-nm 的安全会遇距离；0 为不下发（适配节点自己握手时按每个场景的 @SCINFO 预设值 × 系数下发）。
                 f"safe_distance_nm:={float(sda_nm or 0.0):.3f}\n")
PY

: "${ROS_DOMAIN_ID:=45}"
: "${ROS_LOCALHOST_ONLY:=1}"
export ROS_DOMAIN_ID ROS_LOCALHOST_ONLY

read -r console_period wait_for_task handshake < "$runtime_dir/bridge.settings"
[[ -r "$runtime_dir/bridge.yaml" ]] && bridge_params="$runtime_dir/bridge.yaml"
printf '  适配节点参数：%s\n' "$bridge_params"
printf '  导航参数：%s 底稿 + %s\n' "$robot" "$ccs_share/config/navigation_overrides.yaml"
printf '  ROS 域：%s；ROS_LOCALHOST_ONLY=%s\n' "$ROS_DOMAIN_ID" "$ROS_LOCALHOST_ONLY"
printf '  安装区：基线 %s；工作区 %s\n' "$base_install" "$profile_install"
printf '接下来：\n'
if [[ "$state_source" == dds ]]; then
    printf '  1. 各节点启动；收到第一包 0411 之前，代价地图反复打印 "Timed out waiting for transform" 是正常的\n'
    if [[ "$handshake" == 1 ]]; then
        printf '  2. 导航栈就绪、收到 0411 后适配节点发 $READY，与平台握手（@SCINFO、@SCOS、$COLTYP）\n'
    else
        printf '  2. 适配节点连上平台即可（握手由其他系统负责）；平台发来的 @SCINFO 等报文只提示一次、不处理\n'
    fi
    task_source='前端下发的 0211 航线任务'
else
    printf '  1. 各节点启动；收到平台 @SCOS 之前，代价地图反复打印 "Timed out waiting for transform" 是正常的\n'
    printf '  2. 导航栈就绪后适配节点发 $READY，与平台握手（@SCINFO、@SCOS、$COLTYP）\n'
    task_source='平台航线 @ROUTE 提交给决策'
    relay_host=127.0.0.1
fi
# 自己握手时 $COLTYP 在握手里回，不握手时跟着决策的会遇局面发。
coltyp='有新的会遇局面时报 $COLTYP，'
[[ "$handshake" == 1 ]] && coltyp=''
if [[ "$wait_for_task" == 1 ]]; then
    printf '  3. 收到%s后才开始发 $OSJET；%s避让时报 $OSCA、$OSBHV\n' "$task_source" "$coltyp"
else
    printf '  3. 没有任务时也发 $OSJET（wait_for_task 为 false）；%s避让时报 $OSCA、$OSBHV\n' "$coltyp"
fi
printf '  4. 平台对每条 $ 报文的 @ 回执（成功、失败）都记进回执日志，适配节点启动时打印文件路径\n'
if [[ "$console_period" != 0 ]]; then
    printf '观察：适配节点每 %s 秒打印一行"状态 | ..."中文摘要；完整状态另开终端看：\n' "$console_period"
else
    printf '观察：另开终端看完整状态：\n'
fi
printf '  source /opt/ros/humble/setup.bash && source %s/setup.bash\n' "$profile_install"
printf '  export ROS_DOMAIN_ID=%s ROS_LOCALHOST_ONLY=%s\n' "$ROS_DOMAIN_ID" "$ROS_LOCALHOST_ONLY"
printf '  ros2 topic echo /%s/ccs/status\n' "$robot"
printf '停止：Ctrl+C\n'
printf '======================\n'

ros2 launch usv_ccs_bridge ccs.launch.py \
    "robot_type:=$robot" "use_sim_time:=false" "ladds_obstacles:=true" \
    "dynamics_config:=$runtime_dir/dynamics.yaml" \
    "controller_config:=$runtime_dir/controller.yaml" \
    "trajectory_config:=$runtime_dir/trajectory.yaml" \
    "planner_config:=$runtime_dir/planner.yaml" \
    "costmap_config:=$runtime_dir/costmap.yaml" \
    "host:=$host" "port:=$port" "bridge_params:=$bridge_params" \
    "state_source:=$state_source" "ladds_params:=$runtime_dir/ladds.yaml" \
    "backend:=tcp" "relay_host:=$relay_host" "relay_port:=$relay_port" \
    $(cat "$runtime_dir/targets.args") \
    "${launch_arguments[@]}"
