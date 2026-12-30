#!/usr/bin/env bash
set -Eeuo pipefail

here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
container=fd_runtime
stage=''
started_here=0
inside=0
data_dir="$HOME/Docker_Data"
capture_dir=$(dirname -- "$here")
if [[ -e /.dockerenv && -d /root/data ]]; then
    inside=1
    data_dir=/root/data
    capture_dir=$here
fi

fail() { printf '错误：%s\n' "$*" >&2; exit 1; }

(( $# <= 1 )) || fail '用法：start_live.sh [new|old]'
case "${1:-new}" in
    new) model=detr_edge_20261205/deploy_epoch35_orin08 ;;
    old) model=detr_edge_20261202/rtmdet_tiny_640 ;;
    *) fail '用法：start_live.sh [new|old]' ;;
esac
foxglove_address=${RTMDET_FOXGLOVE_ADDRESS:-192.168.31.28}
[[ -s "$data_dir/$model/rtmdet_tiny_640_fp16.engine" ]] ||
    fail "找不到所选引擎：$data_dir/$model/rtmdet_tiny_640_fp16.engine"

cleanup() {
    if [[ $stage =~ ^/tmp/orin08-rtmdet\.[a-zA-Z0-9]{8}$ ]]; then
        if (( inside )); then
            rm -rf -- "$stage"
        else
            docker exec "$container" rm -rf -- "$stage" >/dev/null 2>&1 || true
        fi
    fi
    if (( started_here )); then
        docker stop -t 20 "$container" >/dev/null || true
    fi
}

check_host() {
    for tool in docker ss fuser; do
        command -v "$tool" >/dev/null || fail "缺少 $tool。"
    done
    docker container inspect "$container" >/dev/null || fail '找不到 fd_runtime。'
    for port in 11311 11321 8766; do
        [[ -z $(ss -H -ltn "sport = :$port") ]] ||
            fail "端口 $port 已占用，请先检查正在运行的相机或 ROS。"
    done
    for name in drone08-rgb-capture drone08-preview-only; do
        [[ $(docker inspect -f '{{.State.Running}}' "$name" 2>/dev/null || true) != true ]] ||
            fail "相机由 $name 占用，请先退出对应的采集或预览。"
    done
    for device in /dev/video* /dev/hidraw*; do
        if [[ -c $device ]] && fuser -s "$device" 2>/dev/null; then
            fail "相机相关设备正在使用：$device"
        fi
    done
}

check_container_ports() {
    /usr/bin/python3 - <<'PY'
import socket
import sys

for port in (11311, 11321, 8766):
    with socket.socket() as sock:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sock.bind(("", port))
        except OSError as error:
            sys.exit(f"Cannot open port {port}: {error}")
PY
}

[[ -t 0 && -t 1 ]] || fail '请在 tmux 终端运行。'
command -v flock >/dev/null || fail '缺少 flock。'
exec 9<"$data_dir"
flock -n 9 || fail '已有一个 RTMDet 实机测试在运行。'
[[ -r "$capture_dir/d455_rgb.launch" && -d "$capture_dir/foxglove_overlay" ]] ||
    fail '找不到 D455 配置或 Foxglove 组件。'

trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM HUP
printf 'RTMDet 模型目录：%s\n' "$model"
if (( inside )); then
    check_container_ports
    stage=$(mktemp -d /tmp/orin08-rtmdet.XXXXXXXX)
    cp -a -- "$capture_dir/d455_rgb.launch" "$capture_dir/foxglove_overlay" \
        "$here/live_entrypoint.sh" "$here/rtmdet_live_node.py" "$stage/"
    bash "$stage/live_entrypoint.sh" "$data_dir/$model" "$foxglove_address"
else
    check_host
    if [[ $(docker inspect -f '{{.State.Running}}' "$container") != true ]]; then
        docker start "$container" >/dev/null
        started_here=1
    fi
    stage=$(docker exec "$container" mktemp -d /tmp/orin08-rtmdet.XXXXXXXX)
    [[ $stage =~ ^/tmp/orin08-rtmdet\.[a-zA-Z0-9]{8}$ ]] || fail '无法创建容器临时目录。'
    tar -C "$capture_dir" -cf - d455_rgb.launch foxglove_overlay \
        -C "$here" live_entrypoint.sh rtmdet_live_node.py |
        docker exec -i "$container" tar -xf - -C "$stage"
    docker exec -it "$container" bash "$stage/live_entrypoint.sh" "/root/data/$model" "$foxglove_address"
fi
