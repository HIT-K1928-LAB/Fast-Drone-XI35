#!/usr/bin/env bash
# 同时启动：海康工业相机 + MAVROS(px4) 节点
# 飞控接线：飞控 TELE2/uart4(/dev/ttyS3) -> Orin /dev/ttyTHS0，波特率 921600
#
# 用法：
#   ./start_cam_mavros.sh                                  # 默认串口 ttyTHS0:921600
#   FCU_URL=udp://127.0.0.1:14550 ./start_cam_mavros.sh   # 改用 UDP
#   ./start_cam_mavros.sh serial:///dev/ttyTHS0:921600    # 或直接传 fcu_url
set -u

# ===== 可按本机修改 =====
WS_DIR="/root/Fast-Drone-XI35"
# 第一个参数优先，否则取环境变量，最后用默认串口
FCU_URL="${1:-${FCU_URL:-serial:///dev/ttyTHS0:921600}}"
# ========================

# 加载 ROS 与工作区环境
# shellcheck source=/dev/null
source /opt/ros/noetic/setup.bash
# shellcheck source=/dev/null
source "${WS_DIR}/devel/setup.bash"

PIDS=()

cleanup() {
  echo ""
  echo "[bringup] 正在停止相机与 MAVROS 节点..."
  # 先按命令行兜底清理，再收记录到的 pid
  pkill -f "hikrobot_camera.launch" 2>/dev/null
  pkill -f "mavros px4.launch"       2>/dev/null
  for pid in "${PIDS[@]}"; do
    kill "$pid" 2>/dev/null
  done
  wait 2>/dev/null
  echo "[bringup] 已退出。"
  exit 0
}

trap cleanup SIGINT SIGTERM

# 1. 海康相机（话题 /hikrobot_camera/rgb）
echo "[bringup] 启动海康相机..."
roslaunch hikrobot_camera hik.launch &
PIDS+=("$!")

# 2. MAVROS px4（命名空间 /mavros，px4ctrl 订阅 /mavros/imu/data、/mavros/state）
echo "[bringup] 启动 MAVROS，fcu_url=${FCU_URL} ..."
roslaunch mavros px4.launch fcu_url:="${FCU_URL}" &
PIDS+=("$!")

echo "[bringup] 相机 + MAVROS 已启动，按 Ctrl-C 退出。"
wait
