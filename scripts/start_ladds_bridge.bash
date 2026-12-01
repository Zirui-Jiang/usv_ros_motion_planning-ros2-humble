#!/usr/bin/env bash
# 只启动测试消息桥（直接加载 Linux 版 LaDDS SDK）；不启动 Gazebo 或导航节点。
# 用法：bash scripts/start_ladds_bridge.bash [libLaDDS.so]
# SDK 默认取 LADDS_LIBRARY_PATH，再退到仓库 local/ladds/lib/libLaDDS.so。
set -euo pipefail
# Keep /usr/bin/env python3 node scripts on Humble's system Python under Conda.
export PATH="/usr/bin:/bin:$PATH"
unset PYTHONHOME
ladds_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$ladds_root/scripts/ladds_sdk.bash"
ladds_library="$(ladds_resolve_library "$ladds_root" "${1:-}")" || exit 2
ladds_install="${LADDS_INSTALL_BASE:-$ladds_root/install}"
# ROS 的 setup 脚本可能读取未设置变量，加载环境时暂时关闭 nounset。
set +u
source /opt/ros/humble/setup.bash
if [[ -f "$ladds_install/setup.bash" ]]; then
    source "$ladds_install/setup.bash"
else
    printf '未找到安装区 %s；请先按通信桥 README 构建。\n' "$ladds_install" >&2
    exit 1
fi
set -u
printf 'LaDDS SDK: %s\n' "$ladds_library"
exec ros2 launch usv_ladds_bridge bridge.launch.py "library_path:=$ladds_library"
