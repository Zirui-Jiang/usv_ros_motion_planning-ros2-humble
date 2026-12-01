#!/bin/bash
# 本机（Git Bash）定时把 Jetson 上的实船数据增量拉到本地，供论文分析；只读板子，不改板上任何文件。
# 拉取：logs/ 下的记录器 CSV/摘要/事件日志/录包日志 → <本地>/logs/；各发布目录 bags/ 下的录包 → <本地>/bags/；
# 部署参数（~/usv-deployment 顶层 YAML 与备份、launch、usvctl、tuning/、记录脚本）有变化时整份快照到 <本地>/config/<时间>/。
# 录包里还在写的 db3（30 秒内改过）先跳过，切片关闭或容器停止后再拉。
# 用法：sync_lab_data.sh <askpass 脚本> <本地目录> [间隔秒，默认 300] [截止时间 HH:MM，默认 21:30]
askpass="$1"; dst="$2"; every="${3:-300}"; until_hm="${4:-21:30}"
export SSH_ASKPASS="$askpass" SSH_ASKPASS_REQUIRE=force DISPLAY=:0
host=usv@192.168.166.101
opts=(-o ConnectTimeout=8 -o ServerAliveInterval=10 -o PreferredAuthentications=password,keyboard-interactive -o PubkeyAuthentication=no)
mkdir -p "$dst/logs" "$dst/bags" "$dst/config"
end=$(date -d "today $until_hm" +%s)
say() { echo "$(date '+%F %T') $*" | tee -a "$dst/sync.log"; }

list_remote='cd /home/usv/usv-deployment || exit 1
now=$(date +%s)
find logs -maxdepth 1 -type f \( -name "*.csv" -o -name "*.log" -o -name "*.out" \) -printf "%s %T@ %p\n"
find releases -mindepth 3 -path "releases/*/bags/*" -type f -printf "%s %T@ %p\n" 2>/dev/null
echo "NOW $now"
echo "CFG $(cat *.yaml* navigation.launch.py frontend.launch.py usvctl mode DEPLOYMENT.txt logs/nav_recorder.py logs/nav_watch.sh logs/bag_watch.sh 2>/dev/null | md5sum | cut -c1-12) $(find tuning -type f 2>/dev/null | sort | xargs cat 2>/dev/null | md5sum | cut -c1-8)"'

last_cfg=$(cat "$dst/config/.last_hash" 2>/dev/null)
while [ "$(date +%s)" -lt "$end" ]; do
  listing=$(ssh "${opts[@]}" "$host" "$list_remote" < /dev/null 2>/dev/null)
  if [ -z "$listing" ]; then say "连不上 Jetson，${every} 秒后再试"; sleep "$every"; continue; fi
  rnow=$(awk '$1=="NOW"{print $2}' <<<"$listing")
  cfg=$(awk '$1=="CFG"{print $2"-"$3}' <<<"$listing")
  files=()
  while read -r size mtime path; do
    [ "$size" = NOW ] || [ "$size" = CFG ] || [ -z "$path" ] && continue
    case "$path" in
      logs/*) local_path="$dst/$path" ;;
      releases/*/bags/*) local_path="$dst/bags/${path#releases/*/bags/}" ;;
      *) continue ;;
    esac
    if [[ "$path" == *.db3* ]] && [ $(( rnow - ${mtime%.*} )) -lt 30 ]; then continue; fi
    lsize=$(stat -c %s "$local_path" 2>/dev/null || echo -1)
    [ "$lsize" = "$size" ] && continue
    files+=("$path")
  done <<<"$listing"
  if [ ${#files[@]} -gt 0 ]; then
    if ssh "${opts[@]}" "$host" "cd /home/usv/usv-deployment && tar cf - --transform 's,^releases/[^/]*/bags/,bags/,' -- ${files[*]}" < /dev/null 2>/dev/null | tar xf - -C "$dst"; then
      say "拉取 ${#files[@]} 个文件：$(printf '%s ' "${files[@]##*/}" | cut -c1-300)"
    else
      say "拉取失败（${#files[@]} 个文件），下一轮重试"
    fi
  fi
  if [ -n "$cfg" ] && [ "$cfg" != "$last_cfg" ]; then
    snap="$dst/config/$(date +%Y%m%d_%H%M%S)"
    mkdir -p "$snap"
    if ssh "${opts[@]}" "$host" 'cd /home/usv/usv-deployment && tar cf - $(ls -d *.yaml* navigation.launch.py frontend.launch.py usvctl mode DEPLOYMENT.txt tuning logs/nav_recorder.py logs/nav_watch.sh logs/bag_watch.sh 2>/dev/null)' < /dev/null 2>/dev/null | tar xf - -C "$snap"; then
      last_cfg=$cfg; echo "$cfg" > "$dst/config/.last_hash"; say "部署参数有变化，快照到 config/${snap##*/}"
    else
      say "参数快照失败，下一轮重试"; rm -rf "$snap"
    fi
  fi
  sleep "$every"
done
say "到截止时间 $until_hm，停止同步"
