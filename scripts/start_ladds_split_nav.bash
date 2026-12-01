#!/usr/bin/env bash
# 分容器联调的算法端：一个终端启动感知、决策、航控和 LaDDS 航路适配器，Gazebo 由 start_ladds_split_sim.bash 在仿真容器启动。
set -euo pipefail
# Select Humble's system Python for this process tree, including under Conda.
export PATH="/usr/bin:/bin:$PATH"
unset PYTHONHOME

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
workspace="$(cd -- "$script_dir/.." && pwd -P)"
source "$script_dir/ladds_sdk.bash"
profile_dir="$script_dir/validation/config"
stack_launch="$script_dir/ladds_split_nav.launch.py"
default_base="$HOME/.local/share/usv_ros_motion_planning/base/install"
base_install="${LADDS_BASE_INSTALL:-}"
route_install="${LADDS_ROUTE_INSTALL:-$workspace/install}"
library=""
adapter=true
launch_arguments=()

usage() {
    cat <<EOF
Usage: bash ${0##*/} [options] [-- ROS_LAUNCH_ARGUMENTS...]

Starts perception, decision, control and the LaDDS route adapter without
Gazebo. Start the simulation in the other container first with:
  bash scripts/start_ladds_split_sim.bash

Options:
  --library FILE        LaDDS SDK libLaDDS.so, loaded by the bridge in this
                        machine/container (default: \$LADDS_LIBRARY_PATH,
                        else $workspace/local/ladds/lib/libLaDDS.so)
  --base-install DIR    Underlay loaded before the workspace install
                        (default: $default_base when present)
  --install DIR         Workspace install (default: $route_install)
  --no-adapter          Start only the three navigation modules
  -h, --help            Show this help

Launch arguments after -- are forwarded, e.g. controller_name:=lqr. Both split scripts always set ROS_DOMAIN_ID=42 and
ROS_LOCALHOST_ONLY=1, ignoring the caller's values; both containers need
host networking and host IPC.
EOF
}

fail() { printf 'ERROR: %s\n' "$*" >&2; exit 2; }

while [[ $# -gt 0 ]]; do
    case "$1" in
        --library) [[ $# -ge 2 ]] || fail '--library requires FILE'; library="$2"; shift 2 ;;
        --base-install) [[ $# -ge 2 ]] || fail '--base-install requires DIR'; base_install="$2"; shift 2 ;;
        --install) [[ $# -ge 2 ]] || fail '--install requires DIR'; route_install="$2"; shift 2 ;;
        --no-adapter) adapter=false; shift ;;
        -h|--help) usage; exit 0 ;;
        --) shift; launch_arguments=("$@"); break ;;
        *) fail "unknown option: $1 (put ros2 launch arguments after --)" ;;
    esac
done

# The simulation container loads the same profile, so these stay fixed here.
for argument in "${launch_arguments[@]}"; do
    case "$argument" in
        dynamics_config:=*|controller_config:=*|trajectory_config:=*|planner_config:=*|robot_x:=*|robot_y:=*|use_sim_time:=*|ladds_adapter:=*|library_path:=*)
            fail "launch argument is owned by this profile: $argument" ;;
    esac
done
if [[ "$adapter" == true ]]; then
    library="$(ladds_resolve_library "$workspace" "$library")" || exit 2
fi

# An explicit base must exist; otherwise the old underlay is optional because a
# full workspace build already contains every package.
if [[ -z "$base_install" && -r "$default_base/setup.bash" ]]; then
    base_install="$default_base"
fi
[[ -r /opt/ros/humble/setup.bash ]] || fail 'ROS Humble setup is unavailable'
[[ -z "$base_install" || -r "$base_install/setup.bash" ]] \
    || fail "base install has no setup.bash: $base_install (from --base-install or LADDS_BASE_INSTALL; fix or unset it)"
[[ -r "$route_install/setup.bash" ]] \
    || fail "workspace install has no setup.bash: $route_install (build the workspace in this container, or pass --install DIR)"
[[ -r "$profile_dir/ladds_single_leg_dynamics.yaml" ]] || fail 'LaDDS dynamics profile is missing'
[[ -r "$stack_launch" ]] || fail "launch file is missing: $stack_launch"

# ROS setup scripts may read unset variables; restore strict nounset afterwards.
set +u
source /opt/ros/humble/setup.bash
if [[ -n "$base_install" ]]; then
    source "$base_install/setup.bash"
fi
source "$route_install/setup.bash"
set -u

command -v ros2 >/dev/null || fail 'ros2 is unavailable after loading the selected installs'
navigation_share="$(ros2 pkg prefix --share usv_navigation)" \
    || fail 'usv_navigation is absent from the selected installs'
# Same four YAML files as start_ladds_single_leg_sim.bash passes to the simulation.
dynamics_config="$profile_dir/ladds_single_leg_dynamics.yaml"
controller_config="$navigation_share/config/robots/otter/controller_params_otter.yaml"
trajectory_config="$navigation_share/config/trajectory_planner/trajectory_planner_params.yaml"
planner_config="$navigation_share/config/path_planner/common_planner_params.yaml"
for config in "$controller_config" "$trajectory_config" "$planner_config"; do
    [[ -r "$config" ]] || fail "navigation config is unreadable: $config"
done

adapter_arguments=("ladds_adapter:=$adapter")
if [[ "$adapter" == true ]]; then
    adapter_arguments+=("library_path:=$library")
fi

# 必须与 start_ladds_split_sim.bash 相同；固定写死，不沿用容器环境里残留的其他值。
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1

printf 'LaDDS split navigation (no Gazebo):\n'
printf '  base install: %s\n  workspace: %s\n' "${base_install:-none}" "$route_install"
printf '  dynamics: %s\n  ROS domain: %s, localhost only: %s\n' \
    "$dynamics_config" "$ROS_DOMAIN_ID" "$ROS_LOCALHOST_ONLY"
if [[ "$adapter" != true ]]; then
    printf '  LaDDS adapter: off (/otter/odom comes from the adapter)\n'
else
    printf '  LaDDS SDK: %s (do not also run start_ladds_route.bash)\n' "$library"
fi

exec ros2 launch "$stack_launch" \
    "dynamics_config:=$dynamics_config" \
    "controller_config:=$controller_config" \
    "trajectory_config:=$trajectory_config" \
    "planner_config:=$planner_config" \
    "use_sim_time:=true" \
    "${adapter_arguments[@]}" \
    "${launch_arguments[@]}"
