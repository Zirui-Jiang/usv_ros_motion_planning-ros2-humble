#!/usr/bin/env bash
# 旧入口：转发到 start_ladds_route.bash，参数原样透传。
set -euo pipefail
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
exec bash "$script_dir/start_ladds_route.bash" "$@"
