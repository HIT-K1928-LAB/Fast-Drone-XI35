#!/usr/bin/env bash
set -e
source /opt/ros/noetic/setup.bash
source /root/cv_bridge4.5.4_ws/devel/setup.bash
source /root/Fast-Drone-XI35/devel/setup.bash
source /root/Fast-Drone-XI35/src/target_detect/.fusion_ws/devel/setup.bash --extend
export ROS_MASTER_URI=http://192.168.31.148:11311
export ROS_IP=192.168.31.148
if ! rostopic list >/dev/null 2>&1; then
  roscore >/tmp/orin06_roscore.log 2>&1 &
  sleep 2
fi
if [ -e /dev/ttyTHS0 ]; then
  fcu=/dev/ttyTHS0
elif [ -e /dev/ttyACM0 ]; then
  fcu=/dev/ttyACM0
elif [ -e /dev/ttyUSB0 ]; then
  fcu=/dev/ttyUSB0
else
  echo 'No PX4 serial device found' >&2
  exit 1
fi
roslaunch mavros px4.launch fcu_url:="serial://${fcu}:921600" >/tmp/orin06_mavros.log 2>&1 &
sleep 4
if ! rosnode list 2>/dev/null | grep -qx "/hikrobot_camera"; then
  roslaunch hikrobot_camera hikrobot_camera_indoor.launch >/tmp/orin06_camera.log 2>&1 &
  sleep 5
fi
sleep 4
roslaunch livox_ros_driver2 msg_MID360s.launch >/tmp/orin06_livox.log 2>&1 &
sleep 3
python3 /root/Fast-Drone-XI35/src/target_detect/aft_to_mavros_odometry.py >/tmp/orin06_odom_bridge.log 2>&1 &
sleep 1
exec roslaunch fast_livo mapping_mid360_hikrobot_rk3588.launch img_en:=true