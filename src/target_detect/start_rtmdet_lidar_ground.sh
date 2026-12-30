#!/usr/bin/env bash
set -eo pipefail
root=$(cd -- "$(dirname -- "$0")" && pwd -P)
source /root/Fast-Drone-XI35/devel/setup.bash
source "$root/.fusion_ws/devel/setup.bash" --extend
unset ROS_HOSTNAME
export ROS_IP=192.168.31.148
export ROS_MASTER_URI=http://192.168.31.148:11311
if (( $# == 0 )) && (exec 3<>/dev/tcp/127.0.0.1/11311) 2>/dev/null; then
    echo "ROS port 11311 is already in use." >&2
    exit 1
fi
exec roslaunch -p 11311 rtmdet_lidar_perception ground_test.launch "$@"
