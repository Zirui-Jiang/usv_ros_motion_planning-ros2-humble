#!/usr/bin/env bash
# 在隔离 ROS/Gazebo 域中启动普通导航主入口，供 LaDDS 0211 单航段 4 节任务验证。
set -euo pipefail
# Select Humble's system Python for this process tree, including under Conda.
export PATH="/usr/bin:/bin:$PATH"
unset PYTHONHOME

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
profile_dir="$script_dir/validation/config"
default_base="$HOME/.local/share/usv_ros_motion_planning/base/install"
# 显式给出的基线必须存在；未给出时在参数解析后回退，见下方。
base_install="${LADDS_BASE_INSTALL:-}"
profile_install="${LADDS_SINGLE_LEG_INSTALL:-$(cd -- "$script_dir/.." && pwd -P)/install}"
world_argument="${LADDS_SINGLE_LEG_WORLD:-ocean}"
headless="${LADDS_SINGLE_LEG_HEADLESS:-true}"
# 船型：otter 用本 profile 的联调动力学；wamv 用安装区 robots/wamv 下的船模与控制器配置（可做矢量平移靠离泊）。
robot="${LADDS_ROBOT:-otter}"
# 出生船位：空则用世界默认的 (23, -10)；给出 "纬度,经度[,艏向]" 时按 LaDDS 桥的坐标原点换成地图坐标，
# 艏向为真北顺时针度、缺省 90。联调第一步是离泊时，填离泊报文的 berthCenter 和 berthHeading。
start_pose="${LADDS_START_POSE:-}"
# 默认主入口同时启动三个业务模块；分容器联调时由包装脚本改为只启动仿真支撑。
sim_launch="${LADDS_SIM_LAUNCH:-main.launch.py}"
launch_arguments=()
# Gazebo's setup.sh assigns its default master URI. Capture the caller's value
# before sourcing it, or select this profile's isolated port when none exists.
requested_gazebo_master_uri="${GAZEBO_MASTER_URI:-http://127.0.0.1:11347}"

usage() {
    cat <<EOF
Usage: bash ${0##*/} [options] [-- ROS_LAUNCH_ARGUMENTS...]

Options:
  --base-install DIR  Underlay loaded before the workspace install
                      (default: ${base_install:-$default_base when present,
                      else the workspace install})
  --install DIR       Workspace install loaded after the base
                      (default: $profile_install)
  --world NAME|FILE   Installed sim_env world name or readable .world file
                      (default: $world_argument)
  --headless BOOL     true or false (default: $headless)
  --robot NAME        otter or wamv (default: $robot); start the LaDDS bridge
                      with the same --robot
  --start-pose LAT,LON[,HEADING]
                      Spawn the vessel at this WGS84 position, converted with
                      the LaDDS bridge origin; HEADING is degrees clockwise
                      from true north (default 90). Default: map (23, -10)
  -h, --help          Show this help

Build the workspace install with: bash scripts/build_ladds_route.bash
Environment defaults, used only when the caller has not set them:
  LADDS_ROBOT=otter
  ROS_DOMAIN_ID=42
  ROS_LOCALHOST_ONLY=1
  GAZEBO_MASTER_URI=http://127.0.0.1:11347
  LADDS_SIM_LAUNCH=main.launch.py (simulation_support.launch.py: Gazebo only)
EOF
}

fail() { printf 'ERROR: %s\n' "$*" >&2; exit 2; }

while [[ $# -gt 0 ]]; do
    case "$1" in
        --base-install) [[ $# -ge 2 ]] || fail '--base-install requires DIR'; base_install="$2"; shift 2 ;;
        --install) [[ $# -ge 2 ]] || fail '--install requires DIR'; profile_install="$2"; shift 2 ;;
        --world) [[ $# -ge 2 ]] || fail '--world requires NAME or FILE'; world_argument="$2"; shift 2 ;;
        --headless) [[ $# -ge 2 ]] || fail '--headless requires true or false'; headless="$2"; shift 2 ;;
        --robot) [[ $# -ge 2 ]] || fail '--robot requires otter or wamv'; robot="$2"; shift 2 ;;
        --start-pose) [[ $# -ge 2 ]] || fail '--start-pose requires LAT,LON[,HEADING]'; start_pose="$2"; shift 2 ;;
        -h|--help) usage; exit 0 ;;
        --) shift; launch_arguments=("$@"); break ;;
        *) fail "unknown option: $1 (put ros2 launch arguments after --)" ;;
    esac
done

[[ "$headless" == true || "$headless" == false ]] || fail '--headless must be true or false'
[[ "$robot" == otter || "$robot" == wamv ]] || fail '--robot must be otter or wamv'
[[ "$sim_launch" == main.launch.py || "$sim_launch" == simulation_support.launch.py ]] \
    || fail 'LADDS_SIM_LAUNCH must be main.launch.py or simulation_support.launch.py'
[[ -r /opt/ros/humble/setup.bash ]] || fail 'ROS Humble setup is unavailable'
[[ -r "$profile_install/setup.bash" ]] || fail "workspace install has no setup.bash: $profile_install"
# 未指定基线时优先用本机旧基线；其他电脑没有它，全量构建后的工作区安装区本身已完整。
# Loading the same install twice is harmless, so the workspace doubles as the base.
if [[ -z "$base_install" ]]; then
    if [[ -r "$default_base/setup.bash" ]]; then
        base_install="$default_base"
    else
        base_install="$profile_install"
    fi
fi
[[ -r "$base_install/setup.bash" ]] || fail "base install has no setup.bash: $base_install"
[[ "$robot" != otter || -r "$profile_dir/ladds_single_leg_dynamics.yaml" ]] \
    || fail 'single-leg dynamics profile is missing'
[[ -r "$profile_dir/ladds_single_leg_world.py" ]] || fail 'single-leg world copier is missing'
for executable in python3 realpath mktemp; do
    command -v "$executable" >/dev/null || fail "$executable is unavailable"
done

# Profile-owned arguments stay fixed so all three business modules receive the
# same validated configuration and the original vessel pose is preserved.
for argument in "${launch_arguments[@]}"; do
    case "$argument" in
        world:=*|headless:=*|robot_type:=*|dynamics_config:=*|controller_config:=*|trajectory_config:=*|planner_config:=*|robot_x:=*|robot_y:=*|robot_z:=*|robot_yaw:=*)
            fail "launch argument is owned by this profile: $argument (use --robot to select the vessel)" ;;
    esac
done

# ROS setup scripts may read unset variables; restore strict nounset afterwards.
set +u
source /opt/ros/humble/setup.bash
source "$base_install/setup.bash"
source "$profile_install/setup.bash"
if [[ -r /usr/share/gazebo/setup.sh ]]; then
    source /usr/share/gazebo/setup.sh
fi
set -u

command -v ros2 >/dev/null || fail 'ros2 is unavailable after loading the selected installs'

sim_share="$(ros2 pkg prefix --share sim_env)" || fail 'sim_env is absent from the selected installs'
navigation_share="$(ros2 pkg prefix --share usv_navigation)" \
    || fail 'usv_navigation is absent from the selected installs'

if [[ -r "$world_argument" ]]; then
    source_world="$(realpath -e -- "$world_argument")"
elif [[ "$world_argument" != */* ]]; then
    world_name="${world_argument%.world}"
    source_world="$sim_share/worlds/$world_name.world"
    [[ -r "$source_world" ]] || fail "installed world is unreadable: $source_world"
else
    fail "world path is unreadable: $world_argument"
fi

runtime_dir="$(mktemp -d "${TMPDIR:-/tmp}/ladds-single-leg-world.XXXXXX")"
cleanup() { rm -rf -- "$runtime_dir"; }
trap cleanup EXIT INT TERM
runtime_world="$runtime_dir/ladds_single_leg.world"
python3 "$profile_dir/ladds_single_leg_world.py" \
    --source "$source_world" --output "$runtime_world"

# sim_env appends '.world' to this argument. Strip the suffix so an arbitrary
# absolute world path resolves to the generated independent copy exactly once.
world_for_launch="${runtime_world%.world}"
: "${ROS_DOMAIN_ID:=42}"
: "${ROS_LOCALHOST_ONLY:=1}"
GAZEBO_MASTER_URI="$requested_gazebo_master_uri"
export ROS_DOMAIN_ID ROS_LOCALHOST_ONLY GAZEBO_MASTER_URI

controller_config="$navigation_share/config/robots/$robot/controller_params_$robot.yaml"
if [[ "$robot" == otter ]]; then
    dynamics_config="$profile_dir/ladds_single_leg_dynamics.yaml"
else
    dynamics_config="$navigation_share/config/robots/$robot/dynamics_$robot.yaml"
fi
trajectory_config="$navigation_share/config/trajectory_planner/trajectory_planner_params.yaml"
planner_config="$navigation_share/config/path_planner/common_planner_params.yaml"
for config in "$dynamics_config" "$controller_config" "$trajectory_config" "$planner_config"; do
    [[ -r "$config" ]] || fail "navigation config is unreadable: $config"
done

pose_arguments=()
if [[ -n "$start_pose" ]]; then
    # 与桥解 0411、0211、0212 用同一个原点（安装区 route.yaml），上位机看到的船位就是给出的经纬度。
    bridge_params="$(ros2 pkg prefix --share usv_ladds_bridge)/config/route.yaml" \
        || fail 'usv_ladds_bridge is absent from the selected installs'
    pose="$(python3 - "$bridge_params" "$start_pose" <<'PY'
import math
import sys

import yaml
from common.geodesy import GeoReference

params = yaml.safe_load(open(sys.argv[1], encoding="utf-8"))["usv_ladds_route"]["ros__parameters"]
parts = [float(value) for value in sys.argv[2].split(",")]
if len(parts) not in (2, 3) or not all(math.isfinite(value) for value in parts):
    raise SystemExit("--start-pose needs LAT,LON[,HEADING] as finite numbers")
heading = parts[2] if len(parts) == 3 else 90.0
x, y, _ = GeoReference(params["origin_latitude"], params["origin_longitude"], 0.0).to_local(parts[0], parts[1])
print(f"{x:.3f} {y:.3f} {math.radians(90.0 - heading):.6f} {heading:g}")
PY
)" || fail "cannot convert --start-pose $start_pose"
    read -r start_x start_y start_yaw start_heading <<< "$pose"
    pose_arguments=("robot_x:=$start_x" "robot_y:=$start_y" "robot_yaw:=$start_yaw")
fi

printf 'Single-leg simulation profile:\n'
printf '  base install: %s\n  overlay: %s\n  source world: %s\n' \
    "$base_install" "$profile_install" "$source_world"
printf '  runtime world: %s\n  ROS domain: %s\n  Gazebo master: %s\n' \
    "$runtime_world" "$ROS_DOMAIN_ID" "$GAZEBO_MASTER_URI"
printf '  launch: sim_env %s\n  vessel: %s\n' "$sim_launch" "$robot"
if [[ -n "$start_pose" ]]; then
    printf '  start pose: %s -> map (%s, %s), heading %s deg\n' "$start_pose" "$start_x" "$start_y" "$start_heading"
fi
if [[ "$robot" == otter ]]; then
    printf '  speed profile: waypoint speed comes from the 0211 message; dynamics.velocity_max=10.29 m/s (20 kn)\n'
else
    printf '  dynamics: %s\n' "$dynamics_config"
fi
printf '  localization: /%s/odom_gt -> usv_ladds_tx 0411 -> usv_ladds_rx /%s/odom (navigation needs the adapter running)\n' \
    "$robot" "$robot"
printf '  0141 obstacles: usv_ladds_rx /%s/ladds/obstacle_grid -> costmap ladds_obstacle_layer\n' "$robot"

# Ground truth goes to odom_gt so usv_ladds_tx/radar can encode 0411/0141 and
# usv_ladds_rx is the only /<robot>/odom publisher; a later launch argument wins.
# ladds_obstacles only matters where main.launch.py includes perception.
ros2 launch sim_env "$sim_launch" \
    "world:=$world_for_launch" "headless:=$headless" "robot_type:=$robot" \
    "dynamics_config:=$dynamics_config" \
    "controller_config:=$controller_config" \
    "trajectory_config:=$trajectory_config" \
    "planner_config:=$planner_config" \
    "localization_odom_topic:=odom_gt" \
    "ladds_obstacles:=true" \
    "${pose_arguments[@]}" \
    "${launch_arguments[@]}"
