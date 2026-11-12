#!/usr/bin/env bash
# 在仓库自己的 build/、install/、log/ 中增量构建多航点接口、导航链和 LaDDS 适配器。
set -euo pipefail
export PATH="/usr/bin:/bin:$PATH"
unset PYTHONHOME

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
workspace="$(cd -- "$script_dir/.." && pwd -P)"
default_base="$HOME/.local/share/usv_ros_motion_planning/base/install"
# 显式给出的基线必须存在；未给出且本机旧基线也不存在时不加载底层。
base_install="${LADDS_BASE_INSTALL:-}"
packages=(common controller path_planner path_processor collision_avoidance trajectory_planner
          usv_navigation_interfaces usv_navigation usv_decision usv_control usv_ladds_bridge)

usage() {
    cat <<EOF
Usage: bash ${0##*/} [options]

Options:
  --base-install DIR  Underlay sourced before building
                      (default: ${base_install:-$default_base when present, else none})
  --packages NAME...  Rebuild only these packages
                      (default: the ten route packages)
  -h, --help          Show this help

Outputs: $workspace/build, $workspace/install, $workspace/log.
Existing outputs are reused for a standard incremental colcon build; the script
never deletes them.
EOF
}

fail() { printf 'ERROR: %s\n' "$*" >&2; exit 2; }

while [[ $# -gt 0 ]]; do
    case "$1" in
        --base-install) [[ $# -ge 2 ]] || fail '--base-install requires DIR'; base_install="$2"; shift 2 ;;
        --packages)
            shift
            packages=()
            while [[ $# -gt 0 && "$1" != --* ]]; do
                packages+=("$1")
                shift
            done
            [[ ${#packages[@]} -gt 0 ]] || fail '--packages requires at least one package name'
            ;;
        --source|--output-root)
            fail "$1 was removed; this script now builds into $workspace/install" ;;
        -h|--help) usage; exit 0 ;;
        *) fail "unknown option: $1" ;;
    esac
done

command -v realpath >/dev/null || fail 'realpath is unavailable'
[[ -r /opt/ros/humble/setup.bash ]] || fail 'ROS Humble setup is unavailable'
[[ -d "$workspace/src/core" ]] || fail "workspace has no src/core: $workspace"
# 其他电脑没有本机旧基线：此时只在 /opt/ros 上增量构建，工作区须先全量构建一次。
# Without an underlay nothing is overridden, so --allow-overriding is dropped too.
if [[ -z "$base_install" && -r "$default_base/setup.bash" ]]; then
    base_install="$default_base"
fi
overriding=()
if [[ -n "$base_install" ]]; then
    [[ -r "$base_install/setup.bash" ]] || fail "base install has no setup.bash: $base_install"
    base_install="$(realpath -e -- "$base_install")"
    overriding=(--allow-overriding "${packages[@]}")
fi

set +u
source /opt/ros/humble/setup.bash
if [[ -n "$base_install" ]]; then
    source "$base_install/setup.bash"
fi
set -u
command -v colcon >/dev/null || fail 'colcon is unavailable after loading ROS and the base install'

# --base-paths src keeps deliverables/ copies out of discovery. The workspace
# install is a copy install, so do not switch it to --symlink-install here.
cd -- "$workspace"
printf 'Building route packages in workspace %s\n' "$workspace"
printf 'Base: %s\nInstall: %s\nPackages: %s\n' \
    "${base_install:-none (run a full colcon build --base-paths src first)}" \
    "$workspace/install" "${packages[*]}"
exec colcon build --base-paths src \
    --packages-select "${packages[@]}" \
    "${overriding[@]}" \
    --executor sequential
