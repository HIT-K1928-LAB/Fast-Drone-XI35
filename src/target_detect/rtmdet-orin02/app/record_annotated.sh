#!/usr/bin/env bash
set -Eeuo pipefail

here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
container=fd_runtime
gpu_topic=/rtmdet_tiny/gpu_usage
topics=(/camera/color/image_raw /rtmdet_tiny/annotated/compressed /rtmdet_tiny/stats "$gpu_topic")
inside=0
recordings="$HOME/Docker_Data/rtmdet_recordings"
if [[ -e /.dockerenv && -d /root/data ]]; then
    inside=1
    recordings=/root/data/rtmdet_recordings
fi

fail() { printf '错误：%s\n' "$*" >&2; exit 1; }
[[ -t 0 && -t 1 ]] || fail '请在 tmux 录包窗口运行。'
if (( ! inside )); then
    [[ $(docker inspect -f '{{.State.Running}}' "$container" 2>/dev/null) == true ]] ||
        fail '请先在 D455-RTMDet 窗口启动检测。'
fi

run_in_ros() {
    local terminal=$1
    shift
    local -a command=(bash -c '
        set -eo pipefail
        source /opt/ros/noetic/setup.bash
        export ROS_MASTER_URI=http://127.0.0.1:11321 ROS_IP=127.0.0.1
        unset ROS_HOSTNAME
        exec "$@"
    ' rtmdet-ros "$@")
    if (( inside )); then
        "${command[@]}"
    else
        docker exec "$terminal" "$container" "${command[@]}"
    fi
}

mkdir -p -- "$recordings"
exec 9<"$recordings"
flock -n 9 || fail '当前已有一个 RTMDet 录包进程。'
[[ -r "$here/resource_monitor.py" ]] || fail '找不到 resource_monitor.py。'
run_in_ros -i bash -c '
    for topic in "$@"; do
        if ! timeout 15 rostopic echo -n 1 --noarr "$topic" >/dev/null 2>&1; then
            printf "没有收到话题数据：%s。请检查检测节点和 GPU 采样日志。\n" "$topic" >&2
            exit 1
        fi
    done
' check-topics "${topics[@]:0:2}" "$gpu_topic" || exit 1

out=$(mktemp -d "$recordings/$(date +%Y%m%d_%H%M%S)_XXXXXX")
if (( inside && EUID == 0 )); then
    # Keep the private recording directory readable by the owner of the host mount.
    chown --reference=/root/data -- "$out"
fi
bag="$out/rtmdet_rgb_annotated.bag"
container_bag="/root/data/rtmdet_recordings/${out##*/}/${bag##*/}"
usage="$out/resource_usage.csv"
monitor_pid=''
stop_monitor() {
    local pid=$monitor_pid
    [[ -n $pid ]] || return 0
    monitor_pid=''
    kill -TERM "$pid" 2>/dev/null || true
    wait "$pid"
}

umask 022
trap stop_monitor EXIT
/usr/bin/python3 -u "$here/resource_monitor.py" "$out" &
monitor_pid=$!
for (( attempt=0; attempt<50; attempt++ )); do
    [[ -s $usage ]] && break
    kill -0 "$monitor_pid" 2>/dev/null || break
    sleep 0.1
done
[[ -s $usage ]] && kill -0 "$monitor_pid" 2>/dev/null ||
    fail "资源采样未启动，目录：$out"

printf '保存到 %s\n正在录制原始 RGB、带框 JPEG、检测统计和 GPU 利用率，同时保存整机 CPU/内存记录。按 Ctrl+C 结束并封包。\n' "$bag"
status=0
# Run the bag validation even when the foreground recorder exits on Ctrl+C.
trap ':' INT
run_in_ros -it /opt/ros/noetic/lib/rosbag/record -O "$container_bag" "${topics[@]}" || status=$?
trap - INT
resource_ok=1
if stop_monitor && [[ -s "$out/resource_summary.json" ]]; then
    printf '资源采样：%s\n资源汇总：%s\n' "$usage" "$out/resource_summary.json"
else
    resource_ok=0
    printf '错误：资源采样未完整结束，已写入的数据保存在 %s。\n' "$usage" >&2
fi

if [[ -s "$bag" && ! -e "$bag.active" ]]; then
    printf '录包已封包：%s\n' "$bag"
    run_in_ros -i /usr/bin/python3 - "$container_bag" "${topics[@]}" <<'PY'
import sys

import rosbag

with rosbag.Bag(sys.argv[1], "r") as bag:
    topics = bag.get_type_and_topic_info().topics
    counts = {name: topics[name].message_count if name in topics else 0 for name in sys.argv[2:]}
    print(f"Recording span: {bag.get_end_time() - bag.get_start_time():.2f} s")
    for name, count in counts.items():
        print(f"{name}: {count}")
    if not all(counts[name] for name in sys.argv[2:4]):
        sys.exit("An image topic has no recorded messages.")
    if counts[sys.argv[-1]] == 0:
        sys.exit("The GPU usage topic has no recorded messages.")
PY
    if (( ! resource_ok )); then
        status=1
    elif (( status == 130 )); then
        status=0
    fi
elif [[ -e "$bag.active" ]]; then
    fail "录包尚未封包：$bag.active"
else
    fail "未生成录包。资源记录目录：$out"
fi
exit "$status"
