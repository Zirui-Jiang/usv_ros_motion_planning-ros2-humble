#!/usr/bin/env bash
# 启动 0211 航路适配器和 LaDDS 桥（rx+tx 同进程）。
set -euo pipefail
export PATH="/usr/bin:/bin:$PATH"
unset PYTHONHOME

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
workspace="$(cd -- "$script_dir/.." && pwd -P)"
route_install="${LADDS_ROUTE_INSTALL:-${LADDS_INSTALL_BASE:-$workspace/install}}"
relay_host="${LADDS_RELAY_HOST:-}"
relay_port="${LADDS_RELAY_PORT:-17880}"
use_sim_time="${LADDS_USE_SIM_TIME:-true}"
# 船型须与仿真端 start_ladds_route_sim.bash --robot 一致；决定桥的话题命名空间和坐标系。
robot="${LADDS_ROBOT:-otter}"

usage() {
    cat <<EOF
Usage: bash ${0##*/} [options]

Options:
  --install DIR       Workspace install (default: $route_install)
  --relay-host IPv4   Windows relay address (default: WSL default gateway)
  --relay-port PORT   TCP relay port (default: $relay_port)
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
        --relay-host) [[ $# -ge 2 ]] || fail '--relay-host requires IPv4'; relay_host="$2"; shift 2 ;;
        --relay-port) [[ $# -ge 2 ]] || fail '--relay-port requires PORT'; relay_port="$2"; shift 2 ;;
        --use-sim-time) [[ $# -ge 2 ]] || fail '--use-sim-time requires BOOL'; use_sim_time="$2"; shift 2 ;;
        --robot) [[ $# -ge 2 ]] || fail '--robot requires otter or wamv'; robot="$2"; shift 2 ;;
        -h|--help) usage; exit 0 ;;
        *) fail "unknown option: $1" ;;
    esac
done

[[ "$relay_port" =~ ^[0-9]+$ ]] && (( relay_port >= 1 && relay_port <= 65535 )) \
    || fail '--relay-port must be an integer in [1, 65535]'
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

if [[ -z "$relay_host" ]]; then
    relay_host="$(ip -4 route show default | awk 'NR==1 {print $3}')"
fi
if [[ -z "$relay_host" ]]; then
    printf '未找到中继地址，请通过 --relay-host 指定。\n' >&2
    exit 1
fi

if [[ "$robot" == otter ]]; then
    exec ros2 launch usv_ladds_bridge route.launch.py backend:=tcp \
        "relay_host:=$relay_host" "relay_port:=$relay_port" \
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

ros2 launch usv_ladds_bridge route.launch.py backend:=tcp \
    "params_file:=$params" \
    "relay_host:=$relay_host" "relay_port:=$relay_port" \
    "use_sim_time:=$use_sim_time"
