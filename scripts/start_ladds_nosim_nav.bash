#!/usr/bin/env bash
# 不跑仿真的 LaDDS 联调算法端：只起感知、决策、航控和 0411→TF 补充节点；本船来自对端 0411，障碍来自 0141。
set -euo pipefail
export PATH="/usr/bin:/bin:$PATH"
unset PYTHONHOME

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
profile_dir="$script_dir/validation/config"
stack_launch="$script_dir/ladds_split_nav.launch.py"
default_base="$HOME/.local/share/usv_ros_motion_planning/base/install"
base_install="${LADDS_BASE_INSTALL:-}"
profile_install="${LADDS_ROUTE_INSTALL:-$(cd -- "$script_dir/.." && pwd -P)/install}"
# 船型须与桥 start_ladds_route.bash --robot 一致，决定话题命名空间和坐标系。
robot="${LADDS_ROBOT:-otter}"
launch_arguments=()

usage() {
    cat <<EOF
Usage: bash ${0##*/} [options] [-- ROS_LAUNCH_ARGUMENTS...]

Starts perception, decision and control without Gazebo, on the wall clock.
The vessel state is the 0411 that the peer (front end or real boat) sends:
usv_ladds_rx decodes it to /<robot>/odom and ladds_odom_tf.py turns that into
the TF the costmap needs. 0141 obstacles reach the costmap through
/<robot>/ladds/obstacle_grid. Nothing moves the vessel here: control sends
0054 and the peer must feed the resulting motion back through 0411.

Start the bridge in another terminal with the same robot:
  bash scripts/start_ladds_route.bash --robot $robot --use-sim-time false
or use start_ladds_wamv.bash --no-sim for both halves in one terminal.

Options:
  --robot NAME        otter or wamv (default: $robot)
  --base-install DIR  Underlay loaded before the workspace install
                      (default: ${base_install:-$default_base when present,
                      else the workspace install})
  --install DIR       Workspace install loaded after the base
                      (default: $profile_install)
  -h, --help          Show this help

Environment defaults: ROS_DOMAIN_ID=42, ROS_LOCALHOST_ONLY=1, LADDS_ROBOT=otter.
EOF
}

fail() { printf 'ERROR: %s\n' "$*" >&2; exit 2; }

while [[ $# -gt 0 ]]; do
    case "$1" in
        --robot) [[ $# -ge 2 ]] || fail '--robot requires otter or wamv'; robot="$2"; shift 2 ;;
        --base-install) [[ $# -ge 2 ]] || fail '--base-install requires DIR'; base_install="$2"; shift 2 ;;
        --install) [[ $# -ge 2 ]] || fail '--install requires DIR'; profile_install="$2"; shift 2 ;;
        -h|--help) usage; exit 0 ;;
        --) shift; launch_arguments=("$@"); break ;;
        *) fail "unknown option: $1 (put ros2 launch arguments after --)" ;;
    esac
done

[[ "$robot" == otter || "$robot" == wamv ]] || fail '--robot must be otter or wamv'
[[ -r /opt/ros/humble/setup.bash ]] || fail 'ROS Humble setup is unavailable'
[[ -r "$profile_install/setup.bash" ]] || fail "workspace install has no setup.bash: $profile_install"
[[ -r "$stack_launch" && -r "$script_dir/ladds_odom_tf.py" ]] || fail "missing $stack_launch or ladds_odom_tf.py"
# 与仿真端脚本相同：未指定基线时优先用本机旧基线，其他电脑用工作区安装区本身。
if [[ -z "$base_install" ]]; then
    if [[ -r "$default_base/setup.bash" ]]; then
        base_install="$default_base"
    else
        base_install="$profile_install"
    fi
fi
[[ -r "$base_install/setup.bash" ]] || fail "base install has no setup.bash: $base_install"

# 这些参数由本脚本决定，保证三个业务模块拿到同一份配置、时钟和 0141 障碍层。
for argument in "${launch_arguments[@]}"; do
    case "$argument" in
        robot_type:=*|dynamics_config:=*|controller_config:=*|trajectory_config:=*|planner_config:=*|costmap_config:=*|use_sim_time:=*|ladds_adapter:=*|ladds_obstacles:=*|odom_tf:=*)
            fail "launch argument is owned by this profile: $argument" ;;
    esac
done

set +u
source /opt/ros/humble/setup.bash
source "$base_install/setup.bash"
source "$profile_install/setup.bash"
set -u
command -v ros2 >/dev/null || fail 'ros2 is unavailable after loading the selected installs'
navigation_share="$(ros2 pkg prefix --share usv_navigation)" \
    || fail 'usv_navigation is absent from the selected installs'

# 船模与控制器配置和仿真端 start_ladds_single_leg_sim.bash 一致，联调结果可直接对照。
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

# 没有仿真就没有激光：复制安装区的代价地图 YAML，只从 plugins 里去掉激光障碍层，
# 否则 costmap 每 0.5 秒报一次扫描超时。其余参数（尺寸、膨胀、0141 障碍层）不变。
perception_share="$(ros2 pkg prefix --share usv_perception)" \
    || fail 'usv_perception is absent from the selected installs'
source_costmap="$perception_share/config/robots/$robot/global_costmap_params_$robot.yaml"
[[ -r "$source_costmap" ]] || fail "costmap config is unreadable: $source_costmap"
runtime_dir="$(mktemp -d "${TMPDIR:-/tmp}/ladds-nosim-$robot.XXXXXX")"
cleanup() { rm -rf -- "$runtime_dir"; }
trap cleanup EXIT INT TERM
costmap_config="$runtime_dir/global_costmap_params_$robot.yaml"
python3 - "$source_costmap" "$costmap_config" <<'PY' || fail "cannot derive the costmap config from $source_costmap"
import sys

import yaml

document = yaml.safe_load(open(sys.argv[1], encoding="utf-8"))
plugins = document["costmap"]["plugins"]
if "obstacle_layer" not in plugins:
    raise SystemExit("costmap plugins have no obstacle_layer to drop")
document["costmap"]["plugins"] = [name for name in plugins if name != "obstacle_layer"]
with open(sys.argv[2], "w", encoding="utf-8") as stream:
    yaml.safe_dump(document, stream, allow_unicode=True, sort_keys=False)
PY

: "${ROS_DOMAIN_ID:=42}"
: "${ROS_LOCALHOST_ONLY:=1}"
export ROS_DOMAIN_ID ROS_LOCALHOST_ONLY

printf 'LaDDS navigation without simulation:\n'
printf '  base install: %s\n  overlay: %s\n  ROS domain: %s\n  vessel: %s\n' \
    "$base_install" "$profile_install" "$ROS_DOMAIN_ID" "$robot"
printf '  vessel state: peer 0411 -> usv_ladds_rx /%s/odom -> ladds_odom_tf.py TF %s/map -> %s/odom -> %s/base_link\n' \
    "$robot" "$robot" "$robot" "$robot"
printf '  0141 obstacles: usv_ladds_rx /%s/ladds/obstacle_grid -> costmap ladds_obstacle_layer\n' "$robot"
printf '  costmap: %s without the LiDAR obstacle_layer\n' "$source_costmap"
printf '  0411 must arrive faster than navigation.state_timeout (0.5 s); angularZ is deg/s, counter-clockwise positive\n'
printf '  until the first 0411 the costmap logs "Timed out waiting for transform"; that is expected\n'

ros2 launch "$stack_launch" \
    "ladds_adapter:=false" "ladds_obstacles:=true" "odom_tf:=true" "use_sim_time:=false" \
    "robot_type:=$robot" \
    "dynamics_config:=$dynamics_config" \
    "controller_config:=$controller_config" \
    "trajectory_config:=$trajectory_config" \
    "planner_config:=$planner_config" \
    "costmap_config:=$costmap_config" \
    "${launch_arguments[@]}"
