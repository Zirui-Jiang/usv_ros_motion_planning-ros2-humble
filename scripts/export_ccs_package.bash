#!/usr/bin/env bash
# 导出 CCS 交付包：从指定提交（默认 HEAD）取出 CCS 联调用到的 12 个包、构建与启动脚本、LaDDS 中继和两份文档，
# 再把 packaging/ccs 里的说明和测试入口放到包根目录。只读 git 对象，工作树里未提交的改动不会进包。
# 中继用的 LaDDS SDK 1.0.5 的 LaDDS.dll 不进 git，从工作树的 local/ladds/（或环境变量 LADDS_DLL）复制进包。
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
paths=(
    src/core/shared/common src/core/shared/usv_navigation src/core/shared/usv_navigation_interfaces
    src/core/decision_module/path_planner src/core/decision_module/path_processor
    src/core/decision_module/trajectory_planner src/core/decision_module/collision_avoidance
    src/core/decision_module/usv_decision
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

The LaDDS SDK 1.0.5 LaDDS.dll is copied into DEST/local/ladds from
\$LADDS_DLL, or from local/ladds/LaDDS.dll in this worktree when unset.

When DEST is named usv_ccs_sim_*, COMMIT must already contain that package's
entry at the top of packaging/ccs/CHANGELOG.md and the package name in
packaging/ccs/README.md; other names (scratch exports) skip this check.
EOF
}

fail() { printf 'ERROR: %s\n' "$*" >&2; exit 2; }

[[ "${1:-}" == -h || "${1:-}" == --help ]] && { usage; exit 0; }
[[ $# -ge 1 && $# -le 2 ]] || { usage >&2; exit 2; }
dest="$1"
repo="$(git -C "$script_dir" rev-parse --show-toplevel)" || fail 'not inside a git repository'
commit="$(git -C "$repo" rev-parse --verify "${2:-HEAD}^{commit}")" || fail "unknown commit: ${2:-HEAD}"
ladds_dll="${LADDS_DLL:-$repo/local/ladds/LaDDS.dll}"
[[ -f "$ladds_dll" ]] || fail "LaDDS.dll not found: $ladds_dll (copy the SDK's lib/LaDDS.dll there or set LADDS_DLL)"
# 旧版 SDK 没有 LaDDS_Init，交付代码加载不了，不能打进包。
grep -qa 'LaDDS_Init' -- "$ladds_dll" || fail "not a LaDDS SDK 1.0.5+ DLL (no LaDDS_Init): $ladds_dll"
if [[ -e "$dest" ]]; then
    [[ -d "$dest" && -z "$(ls -A -- "$dest")" ]] || fail "destination exists and is not an empty directory: $dest"
fi
# 正式包（目录名 usv_ccs_sim_ 开头）必须带本包的更新记录，README 里的包名也要先改成本包名。
package="$(basename -- "$dest")"
if [[ "$package" == usv_ccs_sim_* ]]; then
    changelog="$(git -C "$repo" show "$commit:packaging/ccs/CHANGELOG.md" 2>/dev/null)" \
        || fail "packaging/ccs/CHANGELOG.md is missing at ${commit:0:7}"
    latest="$(grep -m1 '^## ' <<<"$changelog" || true)"
    [[ "$latest" == "## $package" || "$latest" == "## $package（"* ]] \
        || fail "newest CHANGELOG entry is '${latest:3}', not $package: add this package's entry and commit it first"
    git -C "$repo" show "$commit:packaging/ccs/README.md" | grep -qF -- "$package" \
        || fail "packaging/ccs/README.md does not name $package: update the package name in README first"
fi
mkdir -p -- "$dest"

# 关掉换行转换：包在 WSL 里构建运行，脚本、YAML、消息定义都要 LF。
archive() { git -C "$repo" -c core.autocrlf=false archive --format=tar "$commit" -- "$@"; }
archive "${paths[@]}" | tar -x -C "$dest"
archive packaging/ccs | tar -x -C "$dest" --strip-components=2
mkdir -p -- "$dest/local/ladds"
cp -- "$ladds_dll" "$dest/local/ladds/LaDDS.dll"
printf '%s\n' 'LaDDS SDK 1.0.5（x86-win64）的 LaDDS.dll，Windows 上的 LaDDS 中继加载它，不需要授权文件。' \
    '换 SDK 时用新版 SDK 里的 lib\LaDDS.dll 替换它（须 1.0.5 及以后）。' \
    > "$dest/local/ladds/README.txt"
{
    printf 'usv_ccs_sim\n'
    git -C "$repo" log -1 --format='commit %H%ndate   %ci%nsubject %s' "$commit"
    printf 'exported %s\n' "$(date '+%Y-%m-%d %H:%M:%S %z')"
    printf 'LaDDS.dll sha256 %s\n' "$(sha256sum -- "$ladds_dll" | cut -d' ' -f1)"
} > "$dest/VERSION"
printf 'Exported %s into %s (%s files)\n' "${commit:0:7}" "$dest" "$(find "$dest" -type f | wc -l)"
