#!/usr/bin/env bash
# WAM-V LaDDS 联调一键入口：同一终端启动 WAM-V 仿真（含感知、决策、航控）和 LaDDS 桥、航路适配器；Ctrl+C 一起停止。
# 加 --no-sim 时不起仿真，只起感知、决策、航控，本船和障碍由对端经 0411、0141 给出。
set -euo pipefail
export PATH="/usr/bin:/bin:$PATH"
unset PYTHONHOME

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
sim_script="$script_dir/start_ladds_route_sim.bash"
bridge_script="$script_dir/start_ladds_route.bash"
sim_options=(--robot wamv)
bridge_options=(--robot wamv)
launch_arguments=()
# --no-sim：不起 Gazebo，本船由对端 0411 给出；记下只对仿真有意义的选项，以便报错。
no_sim=false
# 默认随仿真放一条目标船（start_ladds_track_target.bash），并由桥以 0141 上报，前端可直接选它下发 0221；--no-track-target 不放。
track_target=true
target_script="$script_dir/start_ladds_track_target.bash"
sim_only_option=""
# 联调默认带风浪（2026-11-23 用户要求，测随漂值守）：12 米/秒北风（阵风 ±2.4）、波浪增益 0.3（ocean 原为无风、0.1）。
# 无推力时 WAM-V 横风漂约 0.46 米/秒、顶风或顺风约 0.3 米/秒；--wind 0 --waves 0.1 恢复原来的平静海面。
wind="12,0"
waves="0.3"

usage() {
    cat <<EOF
Usage: bash ${0##*/} [options] [-- ROS_LAUNCH_ARGUMENTS...]

Starts the WAM-V LaDDS joint test in one terminal:
  simulation:  $sim_script --robot wamv
               (Gazebo ocean world with the berth, perception, decision, control)
  bridge:      $bridge_script --robot wamv
               (LaDDS bridge and 0211/0212 route adapter, TCP to the Windows relay)
Start the Windows relay first: .\\scripts\\start_ladds_route_relay.ps1
Ctrl+C stops both; press it again to force the shutdown.

Options:
  --headless BOOL       true or false (default: true)
  --world NAME|FILE     Installed sim_env world or .world file (default: ocean)
  --start-pose LAT,LON[,HEADING]
                        Spawn the vessel there (HEADING: degrees clockwise from
                        true north, default 90). When the first task is an
                        unberth, give its berthCenterLat,berthCenterLon,berthHeading.
  --wind SPEED[,FROM[,GUST]]
                        Mean wind m/s, direction it blows from (degrees
                        clockwise from true north) and gust amplitude m/s
                        (default: $wind, gust 20% of SPEED). 0 turns it off.
  --waves GAIN[,PERIOD] PMS wave gain and peak period s (default: $waves;
                        the plain ocean world is 0.1). Waves only heave and
                        pitch the vessel; the drift comes from the wind.
  --relay-host HOST     Windows relay address (default: IPv4 default gateway)
  --relay-port PORT     Windows relay port (default: 17880)
  --install DIR         Workspace install (default: repository install/)
  --base-install DIR    Underlay loaded before the workspace install (simulation)
  --no-sim              No Gazebo: start $script_dir/start_ladds_nosim_nav.bash
                        (perception, decision, control and 0411->TF) instead of
                        the simulation, and the bridge on the wall clock. The
                        peer must send 0411 for the vessel and 0141 for the
                        obstacles. --headless, --world, --start-pose do not apply.
  --no-track-target     Do not start $target_script
                        (an Otter-shaped target vessel b7, reported as 0141
                        batch 7; started by default with the simulation).
  -h, --help            Show this help

Launch arguments after -- go to the simulation launch.
Environment defaults: ROS_DOMAIN_ID=42, ROS_LOCALHOST_ONLY=1,
GAZEBO_MASTER_URI=http://127.0.0.1:11347. Do not also run another
LaDDS simulation or bridge in the same ROS domain.
EOF
}

fail() { printf 'ERROR: %s\n' "$*" >&2; exit 2; }

while [[ $# -gt 0 ]]; do
    case "$1" in
        --headless|--world|--start-pose)
            [[ $# -ge 2 ]] || fail "$1 requires a value"
            sim_only_option="$1"; sim_options+=("$1" "$2"); shift 2 ;;
        --wind|--waves)
            [[ $# -ge 2 ]] || fail "$1 requires a value"
            sim_only_option="$1"
            if [[ "$1" == --wind ]]; then wind="$2"; else waves="$2"; fi
            shift 2 ;;
        --base-install)
            [[ $# -ge 2 ]] || fail "$1 requires a value"
            sim_options+=("$1" "$2"); shift 2 ;;
        --no-sim) no_sim=true; shift ;;
        --track-target) track_target=true; shift ;;
        --no-track-target) track_target=false; shift ;;
        --relay-host|--relay-port)
            [[ $# -ge 2 ]] || fail "$1 requires a value"
            bridge_options+=("$1" "$2"); shift 2 ;;
        --install)
            [[ $# -ge 2 ]] || fail "$1 requires DIR"
            sim_options+=("$1" "$2"); bridge_options+=("$1" "$2"); shift 2 ;;
        -h|--help) usage; exit 0 ;;
        --) shift; launch_arguments=("$@"); break ;;
        *) fail "unknown option: $1 (put ros2 launch arguments after --)" ;;
    esac
done

half_name=simulation
if [[ "$no_sim" == true ]]; then
    # 不跑仿真时没有 Gazebo 目标船，目标由对端的 0141 给出。
    track_target=false
    [[ -z "$sim_only_option" ]] || fail "$sim_only_option only applies to the simulation; drop it with --no-sim"
    sim_script="$script_dir/start_ladds_nosim_nav.bash"
    # 没有 /clock，桥和三个业务模块都用墙钟。
    bridge_options+=(--use-sim-time false)
    half_name=navigation
else
    sim_options+=(--wind "$wind" --waves "$waves")
fi
if (( ${#launch_arguments[@]} )); then
    sim_options+=(-- "${launch_arguments[@]}")
fi
for script in "$sim_script" "$bridge_script"; do
    [[ -r "$script" ]] || fail "missing start script: $script"
done
command -v setsid >/dev/null || fail 'setsid is unavailable (install util-linux)'
env --default-signal=INT,QUIT true 2>/dev/null \
    || fail 'env --default-signal is unavailable (needs coreutils >= 8.31)'

# 两半共用同一组 ROS/Gazebo 隔离值；未设置时取联调默认值。
: "${ROS_DOMAIN_ID:=42}"
: "${ROS_LOCALHOST_ONLY:=1}"
: "${GAZEBO_MASTER_URI:=http://127.0.0.1:11347}"
export ROS_DOMAIN_ID ROS_LOCALHOST_ONLY GAZEBO_MASTER_URI

pids=()
names=()
stop_signal=INT

# 向两组进程发同一信号；每组在独立会话里，组号就是启动时记下的 pid。
signal_groups() {
    local pid
    for pid in "${pids[@]}"; do
        kill "-$1" -- "-$pid" 2>/dev/null || true
    done
}

# 停止过程中再按 Ctrl+C 逐级加重：INT → TERM → KILL。
escalate() {
    case "$stop_signal" in
        INT) stop_signal=TERM ;;
        *) stop_signal=KILL ;;
    esac
    printf '\nForcing shutdown with SIG%s...\n' "$stop_signal" >&2
    signal_groups "$stop_signal"
}

# The trap only interrupts wait -n; stopping runs outside the handler so a
# second Ctrl+C can still reach escalate().
trap ':' INT TERM HUP

printf 'LaDDS WAM-V joint test: %s + bridge, ROS domain %s. Ctrl+C stops both.\n' "$half_name" "$ROS_DOMAIN_ID"
# 两组各放进独立会话：终端 Ctrl+C 只到本脚本再统一转发，后台组也不会因读写终端被挂起。
# Bash starts background commands with SIGINT/SIGQUIT ignored; restore them so
# ros2 launch and every node react to the forwarded Ctrl+C.
setsid env --default-signal=INT,QUIT bash "$sim_script" "${sim_options[@]}" </dev/null &
pids+=("$!"); names+=("$half_name")
# 先让仿真（或不跑仿真时的三个业务模块）起来再连中继，桥一启动就要收 /wamv/odom_gt 和航控推力。
sleep 5
setsid env --default-signal=INT,QUIT bash "$bridge_script" "${bridge_options[@]}" </dev/null &
pids+=("$!"); names+=(bridge)
if [[ "$track_target" == true ]]; then
    # 目标船节点要等 Gazebo 的生成服务，它自己会等；与另外两组一样放进独立会话，一起停。
    setsid env --default-signal=INT,QUIT bash "$target_script" --robot wamv </dev/null &
    pids+=("$!"); names+=(target)
fi

status=0
wait -n || status=$?
# From here on always finish stopping, even if the terminal is already gone.
set +e
exited=""
for index in "${!pids[@]}"; do
    kill -0 "${pids[$index]}" 2>/dev/null || exited="${names[$index]}"
done
if [[ -n "$exited" ]]; then
    printf '\n%s exited with status %s; stopping the other half...\n' "$exited" "$status" >&2
else
    status=130
    printf '\nStopping %s and bridge...\n' "$half_name" >&2
fi

trap escalate INT TERM HUP
signal_groups INT
for pid in "${pids[@]}"; do
    # Wait for the whole group, not only its leader, so no node outlives the script.
    while kill -0 -- "-$pid" 2>/dev/null; do
        wait "$pid" 2>/dev/null || sleep 0.5
    done
done
exit "$status"
