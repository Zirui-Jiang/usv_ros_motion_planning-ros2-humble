#!/usr/bin/env bash
# 启动 0211 航路适配器和 LaDDS 桥（rx+tx 同进程，桥在本进程里直接加载 Linux 版 LaDDS SDK）。
set -euo pipefail
export PATH="/usr/bin:/bin:$PATH"
unset PYTHONHOME

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
workspace="$(cd -- "$script_dir/.." && pwd -P)"
source "$script_dir/ladds_sdk.bash"
route_install="${LADDS_ROUTE_INSTALL:-${LADDS_INSTALL_BASE:-$workspace/install}}"
library=""
use_sim_time="${LADDS_USE_SIM_TIME:-true}"
# 船型须与仿真端 start_ladds_route_sim.bash --robot 一致；决定桥的话题命名空间和坐标系。
robot="${LADDS_ROBOT:-otter}"

usage() {
    cat <<EOF
Usage: bash ${0##*/} [options]

Options:
  --install DIR       Workspace install (default: $route_install)
  --library FILE      LaDDS SDK libLaDDS.so (default: \$LADDS_LIBRARY_PATH,
                      else $workspace/local/ladds/lib/libLaDDS.so)
  --use-sim-time BOOL ROS simulation clock setting (default: $use_sim_time)
  --robot NAME        otter or wamv (default: $robot); must match the
                      simulation. wamv runs route.yaml with /otter topics and
                      otter/ frames renamed to /wamv and wamv/.
  -h, --help          Show this help

Environment defaults are ROS_DOMAIN_ID=42, ROS_LOCALHOST_ONLY=1 and LADDS_ROBOT=otter.
EOF
}

fail() { printf 'ERROR: %s\n' "$*" >&2; exit 2; }

while [[ $# -gt 0 ]]; do
    case "$1" in
        --install) [[ $# -ge 2 ]] || fail '--install requires DIR'; route_install="$2"; shift 2 ;;
        --library) [[ $# -ge 2 ]] || fail '--library requires FILE'; library="$2"; shift 2 ;;
        --use-sim-time) [[ $# -ge 2 ]] || fail '--use-sim-time requires BOOL'; use_sim_time="$2"; shift 2 ;;
        --robot) [[ $# -ge 2 ]] || fail '--robot requires otter or wamv'; robot="$2"; shift 2 ;;
        -h|--help) usage; exit 0 ;;
        *) fail "unknown option: $1" ;;
    esac
done

library="$(ladds_resolve_library "$workspace" "$library")" || exit 2
[[ "$use_sim_time" == true || "$use_sim_time" == false ]] \
    || fail '--use-sim-time must be true or false'
[[ "$robot" == otter || "$robot" == wamv ]] || fail '--robot must be otter or wamv'

[[ -r "$route_install/setup.bash" ]] \
    || fail "install has no setup.bash: $route_install (run scripts/build_ladds_route.bash first)"

: "${ROS_DOMAIN_ID:=42}"
: "${ROS_LOCALHOST_ONLY:=1}"
export ROS_DOMAIN_ID ROS_LOCALHOST_ONLY

set +u
source /opt/ros/humble/setup.bash
source "$route_install/setup.bash"
set -u

printf 'LaDDS SDK: %s\n' "$library"
if [[ "$robot" == otter ]]; then
    exec ros2 launch usv_ladds_bridge route.launch.py "library_path:=$library" \
        "use_sim_time:=$use_sim_time"
fi

# 其他船型：复制安装区的 route.yaml，只把话题命名空间和坐标系里的 otter 换成所选船型，其余参数不变。
source_params="$(ros2 pkg prefix --share usv_ladds_bridge)/config/route.yaml"
[[ -r "$source_params" ]] || fail "bridge parameters are unreadable: $source_params"
params_dir="$(mktemp -d "${TMPDIR:-/tmp}/ladds-route-$robot.XXXXXX")"
cleanup() { rm -rf -- "$params_dir"; }
trap cleanup EXIT INT TERM
params="$params_dir/route_$robot.yaml"
sed -e "s#/otter/#/$robot/#g" -e "s#\"otter/#\"$robot/#g" \
    -e "s#: otter/#: $robot/#g" -e "s#: /otter\\b#: /$robot#g" "$source_params" > "$params"
leftover="$(grep -v '^[[:space:]]*#' "$params" | grep otter || true)"
[[ -z "$leftover" ]] || fail "otter is left in the generated bridge parameters: $leftover"
printf 'LaDDS bridge for %s: %s (from %s)\n' "$robot" "$params" "$source_params"

ros2 launch usv_ladds_bridge route.launch.py "library_path:=$library" \
    "params_file:=$params" \
    "use_sim_time:=$use_sim_time"
