#!/usr/bin/env bash
set -Eeo pipefail

stage=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
input=/camera/color/image_raw
output=/rtmdet_tiny/annotated/compressed
model=${1:?需要提供容器内的模型目录}
foxglove_address=${2:?需要提供 Foxglove 监听地址}
engine="$model/rtmdet_tiny_640_fp16.engine"
python=/root/detr/.venv/bin/python
openblas=/root/detr/packages/openblas/extracted/usr/lib/aarch64-linux-gnu/openblas-pthread
overlay="$stage/foxglove_overlay"
camera_pid=''
detector_pid=''
bridge_pid=''
probe_pid=''

cleanup() {
    local status=$?
    trap - EXIT
    trap '' INT TERM HUP
    for pid in "$probe_pid" "$bridge_pid" "$detector_pid" "$camera_pid"; do
        [[ -n $pid ]] && kill -TERM "$pid" 2>/dev/null || true
    done
    for pid in "$probe_pid" "$bridge_pid" "$detector_pid" "$camera_pid"; do
        [[ -n $pid ]] && wait "$pid" 2>/dev/null || true
    done
    if (( status != 0 && status != 130 && status != 143 )); then
        for log in "$stage"/{camera,input,output,bridge}.log; do
            if [[ -s $log ]]; then
                printf '\n--- %s ---\n' "${log##*/}" >&2
                tail -18 "$log" >&2
            fi
        done
    fi
}

fail() { printf '错误：%s\n' "$*" >&2; exit 1; }
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM HUP

[[ -r "$engine" && -r "$model/rtmdet_edge_io.py" && -x "$python" &&
    -r "$openblas/libopenblas.so.0" ]] ||
    fail 'fd_runtime 中缺少 RTMDet 引擎、预处理模块、Python 环境或 OpenBLAS。'
source /opt/ros/noetic/setup.bash
if [[ -f /root/cv_bridge4.5.4_ws/devel/setup.bash ]]; then
    source /root/cv_bridge4.5.4_ws/devel/setup.bash
fi
source /root/Fast-Drone-XI35/devel/setup.bash
: > "$overlay/.catkin"
export CMAKE_PREFIX_PATH="$overlay:${CMAKE_PREFIX_PATH:-}"
export ROS_PACKAGE_PATH="$overlay/share:${ROS_PACKAGE_PATH:-}"
export LD_LIBRARY_PATH="$overlay/lib:$openblas:/usr/local/cuda/lib64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export PYTHONPATH="$model:${PYTHONPATH:-}"
export ROS_MASTER_URI=http://127.0.0.1:11321 ROS_IP=127.0.0.1
unset ROS_HOSTNAME
export ROS_LOG_DIR="$stage/ros_logs"
mkdir -p "$ROS_LOG_DIR"

devices=$(timeout 15 rs-enumerate-devices -s 2>&1) || fail "相机枚举失败：$devices"
mapfile -t d455_serials < <(
    awk '$1=="Intel" && $2=="RealSense" && $3=="D455" && $4~/^[0-9]+$/ {print $4}' <<< "$devices"
)
(( ${#d455_serials[@]} == 1 )) || fail "应枚举到一台 D455：$devices"
serial=${d455_serials[0]}
roslaunch "$stage/d455_rgb.launch" serial_no:="$serial" > "$stage/camera.log" 2>&1 &
camera_pid=$!
printf '等待 D455 %s 的 RGB 首帧（640x480 @ 30 Hz）……\n' "$serial"
master_ready=0
for (( attempt=0; attempt<40; attempt++ )); do
    if timeout 1 rostopic list >/dev/null 2>&1; then
        master_ready=1
        break
    fi
    kill -0 "$camera_pid" 2>/dev/null || break
    sleep 0.25
done
(( master_ready )) || fail 'D455 的 ROS master 未启动。'
timeout 45 rostopic echo -n 1 --noarr "$input" > "$stage/input.log" 2>&1 ||
    fail '在 45 秒内没有收到 D455 RGB 帧。'

"$python" -u "$stage/rtmdet_live_node.py" --engine "$engine" &
detector_pid=$!
timeout 65 rostopic echo -n 1 --noarr "$output" > "$stage/output.log" 2>&1 &
probe_pid=$!
while kill -0 "$probe_pid" 2>/dev/null; do
    kill -0 "$detector_pid" 2>/dev/null || fail 'RTMDet 进程在输出第一帧前退出。'
    sleep 0.25
done
wait "$probe_pid" || fail '在 65 秒内没有收到带框图像。'
probe_pid=''

roslaunch "$overlay/share/foxglove_bridge/launch/foxglove_bridge.launch" \
    address:="$foxglove_address" port:=8766 capabilities:='[]' \
    topic_whitelist:="['^${output}$']" > "$stage/bridge.log" 2>&1 &
bridge_pid=$!
if [[ ${RTMDET_OPTIONAL_FOXGLOVE:-0} == 1 ]]; then
    printf '带框图像：%s。Foxglove 预览端口：8766。\n' "$output"
    wait -n "$camera_pid" "$detector_pid" || true
    fail '相机或检测进程提前退出。'
fi

ready=0
for (( attempt=0; attempt<60; attempt++ )); do
    if (: > "/dev/tcp/$foxglove_address/8766") 2>/dev/null; then
        ready=1
        break
    fi
    kill -0 "$bridge_pid" 2>/dev/null || break
    sleep 0.25
done
(( ready )) || fail 'Foxglove Bridge 未在 8766 端口启动。'

printf '\n带框图像：%s\n' "$output"
printf 'Foxglove 连接 ws://%s:8766。\n' "$foxglove_address"
printf '按 Ctrl+C 停止本次测试。\n'
wait -n "$camera_pid" "$detector_pid" "$bridge_pid" || true
fail '相机、检测或桥接提前退出。'
