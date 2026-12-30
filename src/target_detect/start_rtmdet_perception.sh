#!/usr/bin/env bash
set -eo pipefail
root=$(cd -- "$(dirname -- "$0")" && pwd -P)
load_environment() {
    source /root/Fast-Drone-XI35/devel/setup.bash
    source "$root/.fusion_ws/devel/setup.bash" --extend
}
load_environment
unset ROS_HOSTNAME
export ROS_IP=192.168.31.148
export ROS_MASTER_URI="${ROS_MASTER_URI:-http://192.168.31.148:11311}"
exec roslaunch rtmdet_lidar_perception perception.launch "$@"
