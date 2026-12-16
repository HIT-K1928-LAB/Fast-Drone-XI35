#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# tof_sim_node.py —— 在 pc_sim 仿真中模拟 TOF（光流测距）数据源
#
# 作用：
#   真实环境里 TOF/光流模块朝下测距，输出"离地高度"。
#   pc_sim 的 PX4 SITL 没有模拟该传感器，本节点用 PX4 估计高度
#   （/iris_0/mavros/local_position/pose 的 z，仿真中近似真值）填充
#   mavros_msgs/OpticalFlowRad.distance 字段，发布到 kf_fusion 订阅的话题。
#
# 用法：
#   source /opt/ros/noetic/setup.bash && source devel/setup.bash
#   python3 tof_sim_node.py
#
# 验证：
#   rostopic hz /mavros/px4flow/raw/optical_flow_rad          # 预期 10Hz
#   rostopic echo -n1 /mavros/px4flow/raw/optical_flow_rad | grep distance   # ≈飞机高度
#
# 注意：
#   kf_fusion 的 tof_topic 配置为 /mavros/px4flow/raw/optical_flow_rad（无 iris_0 前缀），
#   本节点必须发这个话题；kf_fusion 的 TofMeas 仅在 distance>0.19 时有效。

import rospy
from mavros_msgs.msg import OpticalFlowRad
from geometry_msgs.msg import PoseStamped


class TofSim:
    def __init__(self):
        self.z = 0.0
        rospy.Subscriber('/iris_0/mavros/local_position/pose',
                         PoseStamped, self.pose_cb, queue_size=1)
        self.pub = rospy.Publisher('/mavros/px4flow/raw/optical_flow_rad',
                                   OpticalFlowRad, queue_size=10)
        rospy.Timer(rospy.Duration(0.1), self.tick)  # 10Hz，高于 tof_merge_freq=5

    def pose_cb(self, msg):
        self.z = msg.pose.position.z

    def tick(self, _):
        msg = OpticalFlowRad()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = 'base_link'
        msg.distance = float(self.z)   # 离地高度（飞机 z 即离地高度）
        msg.quality = 100
        self.pub.publish(msg)


if __name__ == '__main__':
    rospy.init_node('tof_sim_node')
    rospy.loginfo('[tof_sim] publishing /mavros/px4flow/raw/optical_flow_rad (10Hz, distance=z)')
    TofSim()
    rospy.spin()
#（注：内容由AI生成）
