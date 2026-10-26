#!/usr/bin/env bash
# 导出 CCS 交付包：从指定提交（默认 HEAD）取出 CCS 联调用到的 13 个包、构建与启动脚本、LaDDS 中继和两份文档，
# 再把 packaging/ccs 里的说明和测试入口放到包根目录。只读 git 对象，工作树里未提交的改动不会进包。
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
paths=(
    src/core/shared/common src/core/shared/usv_navigation src/core/shared/usv_navigation_interfaces
    src/core/decision_module/path_planner src/core/decision_module/path_processor
    src/core/decision_module/trajectory_planner src/core/decision_module/collision_avoidance
    src/core/decision_module/usv_decision src/core/control_module/controller
    src/core/perception_module/perception src/core/perception_module/usv_perception
    src/core/communication_module/usv_ladds_bridge src/core/communication_module/usv_ccs_bridge
    scripts/build_ccs.bash scripts/start_ccs.bash scripts/start_ladds_relay.ps1 scripts/start_ladds_route_relay.ps1
    docs/ccs-platform.md docs/dynamic-collision-avoidance.md
)

usage() {
    cat <<EOF
Usage: bash ${0##*/} DEST [COMMIT]

Exports the CCS package from COMMIT (default: HEAD) into DEST, which must not
exist or must be empty. Run it where git can read the repository (on Windows:
Git Bash, not WSL, for worktrees created by Windows git). Files are written
with LF line endings.
EOF
}

fail() { printf 'ERROR: %s\n' "$*" >&2; exit 2; }

[[ "${1:-}" == -h || "${1:-}" == --help ]] && { usage; exit 0; }
[[ $# -ge 1 && $# -le 2 ]] || { usage >&2; exit 2; }
dest="$1"
repo="$(git -C "$script_dir" rev-parse --show-toplevel)" || fail 'not inside a git repository'
commit="$(git -C "$repo" rev-parse --verify "${2:-HEAD}^{commit}")" || fail "unknown commit: ${2:-HEAD}"
if [[ -e "$dest" ]]; then
    [[ -d "$dest" && -z "$(ls -A -- "$dest")" ]] || fail "destination exists and is not an empty directory: $dest"
fi
mkdir -p -- "$dest"

# 关掉换行转换：包在 WSL 里构建运行，脚本、YAML、消息定义都要 LF。
archive() { git -C "$repo" -c core.autocrlf=false archive --format=tar "$commit" -- "$@"; }
archive "${paths[@]}" | tar -x -C "$dest"
archive packaging/ccs | tar -x -C "$dest" --strip-components=2
mkdir -p -- "$dest/local/ladds"
printf '%s\n' 'Windows 上起 LaDDS 中继时，把厂商 LaDDS SDK 的整个目录（含 LaDDS.dll 和授权文件）放在这里。' \
    > "$dest/local/ladds/README.txt"
{
    printf 'usv_ccs_sim\n'
    git -C "$repo" log -1 --format='commit %H%ndate   %ci%nsubject %s' "$commit"
    printf 'exported %s\n' "$(date '+%Y-%m-%d %H:%M:%S %z')"
} > "$dest/VERSION"
printf 'Exported %s into %s (%s files)\n' "${commit:0:7}" "$dest" "$(find "$dest" -type f | wc -l)"
