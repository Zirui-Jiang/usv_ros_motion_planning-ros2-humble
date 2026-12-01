#!/usr/bin/env bash
# 板上录包值守（root 后台跑，与电脑网络无关）：导航容器每启动一次，就在容器里起一次 ros2 bag 录包，供论文分析。
# 录包只订阅、不发布；录到容器 /workspace/bags/bag_<时间>（宿主是当前发布目录下的 bags/），
# 5 分钟切一个文件、不压缩（按消息压缩单线程跟不上、会丢消息）、sqlite resilient 预设（断电只丢最后几秒）。
# 容器被停掉时录包随之被杀，最后一个文件没有 metadata.yaml，事后用 ros2 bag reindex 补。
# 用法：sudo nohup bash logs/bag_watch.sh 18000 >/dev/null 2>&1 &   （参数为最长运行秒数；kill 本脚本会先正常停录包）
set +u
container=usv-navigation
logs=/home/usv/usv-deployment/logs
deadline=$(( $(date +%s) + ${1:-14400} ))
log=$logs/bag_watch_$(date +%Y%m%d_%H%M%S).log
ln -sfn "$(basename "$log")" "$logs/bag_watch_latest.log"
# 控制分析要用的话题：状态、参考轨迹、控制输出、电调、GNSS、任务报文；不录代价地图、激光和 LaDDS 原始字节。
topics='/otter/odom /otter/navigation/reference /otter/navigation/control_report /otter/navigation_status
/otter/navigation/heartbeat /otter/thrusters/left_thrust_cmd /otter/thrusters/right_thrust_cmd
/otter/thrusters/lateral_thrust_cmd /otter/thrusters/vector_cmd /otter/thrusters/pwm_status /otter/gnss/status
/otter/global_path /otter/local_trajectory /otter/avoidance_path /otter/goal /otter/track_station
/otter/perception/targets /otter/perception/track_targets /ladds/rx /ladds/task_status /ladds/progress_tx
/ladds/segment_tx /ladds/stop_rx /ladds/full_route_rx /ladds/position_hold_rx /ladds/terminate_rx /ladds/track_rx
/ladds/berth_rx /ladds/keepout /rosout'
topics=$(echo $topics)
cur=''

say() { echo "$(date +%T) $*" >> "$log"; }

host_dir() { docker inspect -f '{{range .Mounts}}{{if eq .Destination "/workspace"}}{{.Source}}{{end}}{{end}}' "$container"; }

bag_alive() {
  [ -n "$cur" ] && docker exec "$container" bash -c "kill -0 \$(cat /workspace/bags/$cur.pid) 2>/dev/null"
}

start_bag() {
  cur=bag_$(date +%Y%m%d_%H%M%S)
  docker exec -d "$container" bash -c "source /opt/ros/humble/setup.bash; source /workspace/install/setup.bash; mkdir -p /workspace/bags; echo \$\$ > /workspace/bags/$cur.pid; exec ros2 bag record -o /workspace/bags/$cur -d 300 --storage-preset-profile resilient $topics > /workspace/bags/$cur.out 2>&1"
  sleep 5
  if bag_alive; then say "开始录包 $cur（宿主 $(host_dir)/bags/$cur）"; else say "录包没起来，看 $(host_dir)/bags/$cur.out"; fi
}

stop_bag() {
  [ -z "$cur" ] && return
  if docker exec "$container" bash -c "p=\$(cat /workspace/bags/$cur.pid); kill -INT \$p; for i in \$(seq 20); do kill -0 \$p 2>/dev/null || exit 0; sleep 0.5; done; exit 1"; then
    say "已正常停止录包 $cur"
  else
    say "录包 $cur 10 秒内没有停下"
  fi
  cur=''
}

trap 'say "收到结束信号"; stop_bag; say "录包值守结束"; exit 0' TERM INT
say "录包值守开始（到 $(date -d @$deadline +%T)）"
last_start=''
n=0
while [ "$(date +%s)" -lt "$deadline" ]; do
  status=$(docker inspect -f '{{.State.Status}} {{.State.StartedAt}}' "$container" 2>/dev/null)
  state=${status%% *}; started=${status#* }
  if [ "$state" = running ] && [ "$started" != "$last_start" ]; then
    last_start=$started
    sleep 1   # ros2 bag subscribes to topics as they appear; tasks are often sent right after start-up
    say "检测到导航容器启动（$started）"
    start_bag
  elif [ "$state" = running ] && [ -n "$cur" ] && [ $((n % 10)) -eq 0 ] && ! bag_alive; then
    say "录包 $cur 意外退出，重新开一个"
    start_bag
  elif [ "$state" != running ] && [ -n "$last_start" ] && [ "$last_start" != stopped ]; then
    say "导航容器已停止（$state），录包 $cur 随之中断（最后一个文件要 ros2 bag reindex）"
    cur=''
    last_start=stopped
  fi
  n=$((n + 1))
  sleep 3
done
stop_bag
say "录包值守结束（到时）"
