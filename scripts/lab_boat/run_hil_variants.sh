#!/usr/bin/env bash
# 依次把 tuning/<变体> 的两份 YAML 设为当前参数、重启导航容器、跑一遍 1 Hz 虚拟船闭环；最后恢复 v0（原样）并重启。
# 需要 root（docker）。结果写 logs/hil_<变体>.log 与 logs/hil_<变体>.csv。
set -uo pipefail
deploy=/home/usv/usv-deployment
restore() {
  cp "$deploy/tuning/v0/controller_real.yaml" "$deploy/tuning/v0/dynamics_real.yaml" "$deploy/"
  bash "$deploy/usvctl" restart >/dev/null
  echo "已恢复 v0 并重启 $(date -u +%T)"
}
trap restore EXIT
for v in "$@"; do
  cp "$deploy/tuning/$v/controller_real.yaml" "$deploy/tuning/$v/dynamics_real.yaml" "$deploy/"
  bash "$deploy/usvctl" restart >/dev/null
  sleep 40
  echo "=== $v $(date -u +%T)"
  docker exec -e ROS_DOMAIN_ID=77 -e ROS_LOCALHOST_ONLY=1 usv-navigation bash -c \
    "source /opt/ros/humble/setup.bash && source /workspace/install/setup.bash && timeout 450 python3 /deployment/logs/hil_virtual_boat.py 1 /tmp/hil_$v.csv 2>&1 | grep -v -E '^\[(INFO|WARN)\]|gnss_fake'" \
    | tee "$deploy/logs/hil_$v.log"
  docker cp "usv-navigation:/tmp/hil_$v.csv" "$deploy/logs/hil_$v.csv" && chown usv:usv "$deploy/logs/hil_$v.csv" "$deploy/logs/hil_$v.log"
done
