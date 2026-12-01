# LaDDS SDK 路径解析：由 start_ladds_*.bash 加载（source），不单独运行。
# 查找顺序：--library 参数 → 环境变量 LADDS_LIBRARY_PATH → 仓库 local/ladds/lib/libLaDDS.so。

# 输出 SDK 动态库的绝对路径；找不到、不可读或不是 ELF 时打印原因并返回 2。
# 用法：library="$(ladds_resolve_library "$workspace" "$library")" || exit 2
ladds_resolve_library() {
    local workspace="$1" library="${2:-}" magic size
    if [[ -z "$library" ]]; then
        library="${LADDS_LIBRARY_PATH:-$workspace/local/ladds/lib/libLaDDS.so}"
    fi
    if [[ ! -r "$library" ]]; then
        printf 'ERROR: LaDDS SDK 不可读: %s\n' "$library" >&2
        printf '  把 LaDDS 2.0.2 SDK（ubuntu22-x64）的 include、lib 两个目录放到 %s，\n' "$workspace/local/ladds" >&2
        printf '  或用 --library FILE、环境变量 LADDS_LIBRARY_PATH 指定 libLaDDS.so。\n' >&2
        return 2
    fi
    # 经微信、U 盘（FAT/NTFS）或 Windows 解压拷过来的 SDK，符号链接会变成十几字节的文本文件。
    magic="$(head -c 4 -- "$library" | tr -d '\0')"
    if [[ "$magic" != $'\177ELF' ]]; then
        size="$(wc -c < "$library")"
        printf 'ERROR: %s 不是 Linux 动态库（%s 字节）。\n' "$library" "$size" >&2
        printf '  多半是符号链接在拷贝中变成了文本文件；在 SDK 的 lib 目录里重建链接，例如：\n' >&2
        printf '    cd %q && ln -sf libLaDDS.so.2.0.2 libLaDDS.so\n' "$(dirname -- "$library")" >&2
        return 2
    fi
    realpath -e -- "$library"
}
