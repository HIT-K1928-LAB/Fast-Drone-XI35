#!/usr/bin/env python3
"""Stamp calibrated intrinsics with the camera driver's original header."""

import rospy
from sensor_msgs.msg import CameraInfo


def main():
    rospy.init_node("rtmdet_ground_camera_info")
    width = rospy.get_param("~width")
    height = rospy.get_param("~height")
    fx = rospy.get_param("~fx")
    fy = rospy.get_param("~fy")
    cx = rospy.get_param("~cx")
    cy = rospy.get_param("~cy")
    distortion_coeffs = rospy.get_param("~distortion_coeffs", [0.0] * 5)
    info = CameraInfo(
        width=width, height=height, distortion_model="plumb_bob", D=distortion_coeffs,
        K=[fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0],
        R=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        P=[fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0],
    )
    publisher = rospy.Publisher("/rtmdet_ground/camera_info", CameraInfo, queue_size=1)

    def relay(message):
        if message.header.stamp.is_zero() or not message.header.frame_id:
            return
        if message.width and message.width != width or message.height and message.height != height:
            rospy.logwarn_throttle(2, "Hikrobot image size differs from the ground-test intrinsics.")
            return
        info.header = message.header
        publisher.publish(info)

    subscriber = rospy.Subscriber("/hikrobot_camera/camera_info", CameraInfo, relay, queue_size=1)
    rospy.spin()
    subscriber.unregister()


if __name__ == "__main__":
    main()
