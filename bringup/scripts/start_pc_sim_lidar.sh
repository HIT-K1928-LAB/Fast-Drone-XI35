#!/usr/bin/env bash
# ============================================================
# start_pc_sim_lidar.sh
# Fast-Drone-XI35 pc_sim lidar 模式 —— 单终端一键启动
#
# 在一个终端运行本脚本，自动在 tmux 中按顺序拉起：
#   simulator (Gazebo+PX4+MAVROS, Xvfb)
#     -> lidar_bridge (等 /iris_0/velodyne_points)
#     -> FAST-LIVO2   (等 /iris_0/velodyne_points_fastlivo)
#     -> px4ctrl      (等 /aft_mapped_to_init)
#     -> params       (自动 set COM_RCL_EXCEPT=4)
#   takeoff / ego 两个窗口留手动（等 AUTO_HOVER 再起 EGO）
#
# 已适配：depth 直连（无需 relay）、PX4 ROS_PACKAGE_PATH 顺序、
#         headless Xvfb + llvmpipe、按实测话题 /iris_0/velodyne_points
# 用法：  bash start_pc_sim_lidar.sh [工程根目录，默认 /root/Fast-Drone-XI35]
# 查看：  tmux attach -t fd_xi35   （Ctrl+b 然后按窗口数字切换）
# ============================================================

set -eu

ROOT="${1:-/root/Fast-Drone-XI35}"
PX4_DIR="$ROOT/third_party/px4_sitl"
PX4_BUILD_DIR="$PX4_DIR/build/px4_sitl_default"
SITL_GAZEBO="$PX4_DIR/Tools/sitl_gazebo"

SESSION="fd_xi35"

# 每个 pane 统一的环境前缀：source + PX4 相关 export（ROS_PACKAGE_PATH 必须在 source devel 之后追加）
ENV_PRE="cd $ROOT && source /opt/ros/noetic/setup.bash && \
export FAST_DRONE_ROOT=$ROOT PX4_DIR=$PX4_DIR PX4_BUILD_DIR=$PX4_BUILD_DIR SITL_GAZEBO=$SITL_GAZEBO \
GAZEBO_PLUGIN_PATH=$PX4_BUILD_DIR/build_gazebo LD_LIBRARY_PATH=$PX4_BUILD_DIR/build_gazebo \
GAZEBO_MODEL_PATH=$ROOT/src/simulation/gazebo_models:$SITL_GAZEBO/models:$ROOT/src/simulation/uav_simulator/simulation_bridges/models && \
source $ROOT/devel/setup.bash && export ROS_PACKAGE_PATH=$PX4_DIR:$SITL_GAZEBO:\$ROS_PACKAGE_PATH"

echo "[start] 工程根目录: $ROOT"
echo "[start] 清理旧 session: $SESSION"
tmux kill-session -t "$SESSION" 2>/dev/null || true
sleep 1

# ---------- 窗口 1: simulator (Gazebo + PX4 SITL + MAVROS, Xvfb) ----------
tmux new-session -d -s "$SESSION" -n simulator
tmux send-keys -t "$SESSION:simulator" \
  "$ENV_PRE && LIBGL_ALWAYS_SOFTWARE=1 xvfb-run -a -s \"-screen 0 1280x720x24 +extension GLX +render -noreset\" \
roslaunch $ROOT/bringup/profiles/pc_sim/launch/simulator.launch" Enter

# ---------- 窗口 2: lidar_bridge (等 velodyne 话题) ----------
tmux new-window -t "$SESSION" -n bridge
tmux send-keys -t "$SESSION:bridge" \
  "$ENV_PRE && until rostopic info /iris_0/velodyne_points >/dev/null 2>&1; do sleep 2; done; \
echo '[bridge] velodyne ready'; roslaunch $ROOT/bringup/profiles/pc_sim/launch/lidar_bridge.launch" Enter

# ---------- 窗口 3: FAST-LIVO2 (等 bridge 输出) ----------
tmux new-window -t "$SESSION" -n fastlivo2
tmux send-keys -t "$SESSION:fastlivo2" \
  "$ENV_PRE && until rostopic info /iris_0/velodyne_points_fastlivo >/dev/null 2>&1; do sleep 2; done; \
echo '[fastlivo2] bridge ready'; roslaunch $ROOT/bringup/profiles/pc_sim/launch/fastlivo2.launch" Enter

# ---------- 窗口 4: px4ctrl (等 LIVO 里程计) ----------
tmux new-window -t "$SESSION" -n px4ctrl
tmux send-keys -t "$SESSION:px4ctrl" \
  "$ENV_PRE && until rostopic info /aft_mapped_to_init >/dev/null 2>&1; do sleep 2; done; \
echo '[px4ctrl] livox odom ready'; roslaunch $ROOT/bringup/profiles/pc_sim/launch/lidar/px4ctrl.launch" Enter

# ---------- 窗口 5: px4 params (自动，等 MAVROS) ----------
tmux new-window -t "$SESSION" -n params
tmux send-keys -t "$SESSION:params" \
  "$ENV_PRE && bash $ROOT/bringup/scripts/set_px4_sim_params.sh iris_0 COM_RCL_EXCEPT 4 && \
echo '[params] DONE, 此窗口可关闭'" Enter

# ---------- 窗口 6: takeoff (手动，等 px4ctrl 就绪后执行) ----------
tmux new-window -t "$SESSION" -n takeoff
tmux send-keys -t "$SESSION:takeoff" \
  "$ENV_PRE && echo '== px4ctrl 就绪后执行: bash $ROOT/bringup/commands/takeoff.sh =='" Enter

# ---------- 窗口 7: ego (手动，等 AUTO_HOVER 后执行) ----------
tmux new-window -t "$SESSION" -n ego
tmux send-keys -t "$SESSION:ego" \
  "$ENV_PRE && echo '== 进入 AUTO_HOVER 后执行: roslaunch $ROOT/bringup/profiles/pc_sim/launch/lidar/ego_planner.launch =='" Enter

echo ""
echo "=========================================================="
echo " tmux session [$SESSION] 已创建，7 个窗口:"
echo "   0 simulator | 1 bridge | 2 fastlivo2 | 3 px4ctrl"
echo "   4 params    | 5 takeoff | 6 ego"
echo ""
echo " 查看:  tmux attach -t $SESSION   (Ctrl+b 数字键切换窗口)"
echo " 流程:  simulator 起来后 bridge/fastlivo2/px4ctrl 会自动串联"
echo "        等 px4ctrl 出现 AUTO_HOVER 后，切到 takeoff 窗口执行起飞"
echo "        起飞完成后再切到 ego 窗口启动 EGO-Planner"
echo " 退出:  tmux kill-session -t $SESSION"
echo "=========================================================="
#（注：内容由AI生成）
