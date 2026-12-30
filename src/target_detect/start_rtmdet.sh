#!/usr/bin/env bash
set -eo pipefail
root=$(cd -- "$(dirname -- "$0")" && pwd -P)
runtime="$root/rtmdet-orin02"
load_ros_environment() {
    source /opt/ros/noetic/setup.bash
    source /root/Fast-Drone-XI35/devel/setup.bash
}
load_ros_environment
unset ROS_HOSTNAME
export ROS_IP=192.168.31.148
export ROS_MASTER_URI=http://192.168.31.148:11311
export PYTHONPATH="$runtime/model${PYTHONPATH:+:$PYTHONPATH}"
export LD_LIBRARY_PATH=$root/dependencies/openblas/usr/lib/aarch64-linux-gnu/openblas-pthread${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
exec "$root/venv/bin/python" -u "$runtime/app/rtmdet_live_node.py" \
    --engine "$runtime/model/rtmdet_tiny_640_fp16.engine" "$@"
