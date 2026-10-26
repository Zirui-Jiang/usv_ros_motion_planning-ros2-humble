#!/usr/bin/env bash
# CCS 联调构建入口：只在 /opt/ros/humble 上构建 usv_ccs_bridge 及其依赖的 13 个包，装到工作区 install/，不依赖本机基线安装区。
set -euo pipefail
export PATH="/usr/bin:/bin:$PATH"
unset PYTHONHOME

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
workspace="$(cd -- "$script_dir/.." && pwd -P)"
packages=()

usage() {
    cat <<EOF
Usage: bash ${0##*/} [options]

Builds usv_ccs_bridge and every package it depends on (13 packages) on top of
/opt/ros/humble only; no other install is loaded, so a shell that already
sourced another workspace does not leak into the build.

Options:
  --packages NAME...  Rebuild only these packages (after a first full build)
  -h, --help          Show this help

Outputs: $workspace/build, $workspace/install, $workspace/log.
Existing outputs are reused for an incremental build; the script never deletes
them. Rebuild after changing any YAML under src/: the launch files read the
installed copies.
EOF
}

fail() { printf 'ERROR: %s\n' "$*" >&2; exit 2; }

while [[ $# -gt 0 ]]; do
    case "$1" in
        --packages)
            shift
            while [[ $# -gt 0 && "$1" != --* ]]; do
                packages+=("$1")
                shift
            done
            [[ ${#packages[@]} -gt 0 ]] || fail '--packages requires at least one package name'
            ;;
        -h|--help) usage; exit 0 ;;
        *) fail "unknown option: $1" ;;
    esac
done

[[ -r /opt/ros/humble/setup.bash ]] || fail 'ROS 2 Humble is not installed (/opt/ros/humble/setup.bash is missing)'
[[ -d "$workspace/src/core" ]] || fail "workspace has no src/core: $workspace"
# rosidl 在含中文等非 ASCII 字符的路径下生成接口会失败（CMake 报 list index out of range）。
if LC_ALL=C grep -q '[^ -~]' <<< "$workspace"; then
    fail "the workspace path has non-ASCII characters, which the ROS interface generator cannot handle: $workspace
       copy the package to an ASCII path first, e.g.: cp -r \"$workspace\" ~/ && cd ~/${workspace##*/}"
fi

# 先清掉终端里可能已加载的其他工作区，再只加载 ROS 本身。
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH
set +u
source /opt/ros/humble/setup.bash
set -u
command -v colcon >/dev/null || fail 'colcon is unavailable: sudo apt install python3-colcon-common-extensions'

# 构建和运行要用的系统依赖，缺了就一次列出安装命令。
missing=()
IFS=: read -r -a prefixes <<< "$AMENT_PREFIX_PATH"
for package in nav2_costmap_2d nav2_util nav2_msgs lifecycle_msgs tf2_ros std_srvs rosidl_default_generators; do
    found=false
    for prefix in "${prefixes[@]}"; do
        if [[ -r "$prefix/share/$package/package.xml" ]]; then
            found=true
            break
        fi
    done
    $found || missing+=("ros-humble-${package//_/-}")
done
python3 -c 'import numpy' 2>/dev/null || missing+=(python3-numpy)
python3 -c 'import yaml' 2>/dev/null || missing+=(python3-yaml)
[[ ${#missing[@]} -eq 0 ]] || fail "missing dependencies; install them with: sudo apt install ${missing[*]}"
python3 -c 'import scipy.ndimage' 2>/dev/null \
    || printf 'WARNING: python3-scipy is not installed; planning falls back to a slower pure Python labelling\n' >&2

selection=(--packages-up-to usv_ccs_bridge)
[[ ${#packages[@]} -eq 0 ]] || selection=(--packages-select "${packages[@]}")

# --base-paths src 只在 src/ 下找包。
cd -- "$workspace"
printf 'Building the CCS packages in %s\nInstall: %s\n' "$workspace" "$workspace/install"
exec colcon build --base-paths src "${selection[@]}" --executor sequential \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
