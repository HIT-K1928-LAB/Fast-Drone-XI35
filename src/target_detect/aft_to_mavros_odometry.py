#!/usr/bin/env python3
import rospy
from nav_msgs.msg import Odometry


def callback(message):
    output = Odometry()
    output.header = message.header
    output.header.frame_id = "odom"
    output.child_frame_id = "base_link"
    output.pose = message.pose
    output.twist = message.twist
    output.pose.covariance = message.pose.covariance
    output.twist.covariance = message.twist.covariance
    publisher.publish(output)


rospy.init_node("aft_to_mavros_odometry")
publisher = rospy.Publisher("/mavros/odometry/out", Odometry, queue_size=10)
rospy.Subscriber("/aft_mapped_to_init", Odometry, callback, queue_size=10)
rospy.spin()
