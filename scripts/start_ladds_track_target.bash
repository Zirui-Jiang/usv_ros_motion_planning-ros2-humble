#!/usr/bin/env bash
# 目标跟踪联调用：在已经跑着的联调仿真里放一条目标船（默认 Otter 外形的 b7），桥会把它以 0141 批号 7 发给前端。
# 与 start_ladds_wamv.bash 用同一个 ROS 域（默认 42）；在另一个终端里运行，Ctrl+C 结束。
set -eo pipefail
export PATH="/usr/bin:/bin:$PATH"
unset PYTHONHOME

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
workspace="$(cd -- "$script_dir/.." && pwd -P)"
robot="${LADDS_ROBOT:-wamv}"
scenario="track_loop_berth.yaml"

while [[ $# -gt 0 ]]; do
    case "$1" in
        --robot) robot="$2"; shift 2 ;;
        --scenario) scenario="$2"; shift 2 ;;
        -h|--help)
            printf 'Usage: bash %s [--robot wamv|otter] [--scenario FILE]\n' "${0##*/}"
            printf '  FILE is a name under sim_env config/targets or a path (default %s).\n' "$scenario"
            exit 0 ;;
        *) printf 'ERROR: unknown option: %s\n' "$1" >&2; exit 2 ;;
    esac
done

: "${ROS_DOMAIN_ID:=42}"
: "${ROS_LOCALHOST_ONLY:=1}"
export ROS_DOMAIN_ID ROS_LOCALHOST_ONLY
source /opt/ros/humble/setup.bash
source "$workspace/install/setup.bash"
if [[ "$scenario" != */* ]]; then
    # 先找安装区，没有（场景是新加的、sim_env 还没重建）就用源码里的。
    installed="$(ros2 pkg prefix --share sim_env)/config/targets/$scenario"
    if [[ -r "$installed" ]]; then scenario="$installed"; else scenario="$workspace/src/sim_env/config/targets/$scenario"; fi
fi
[[ -r "$scenario" ]] || { printf 'ERROR: scenario is unreadable: %s\n' "$scenario" >&2; exit 2; }
# autostart_speed 0：本船不动目标也开始发布和运动；detection_range 0：不按距离过滤。
exec ros2 launch sim_env target_vessels.launch.py "scenario:=$scenario" "robot_namespace:=$robot" \
    autostart_speed:=0.0 detection_range:=0.0
