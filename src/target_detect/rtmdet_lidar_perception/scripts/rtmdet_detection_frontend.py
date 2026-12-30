#!/usr/bin/env python3
"""Publish RTMDet boxes in source image pixels for the LiDAR fusion node."""

from pathlib import Path
import sys
import threading
import time

import cv2
import numpy as np
import rospy
from sensor_msgs.msg import CompressedImage, Image

from rtmdet_lidar_perception.msg import Detection2D, Detection2DArray


def main():
    rospy.init_node("rtmdet_detection_frontend")
    runtime_dir = Path(rospy.get_param("~runtime_dir"))
    model_dir = runtime_dir / "model"
    sys.path[:0] = [str(runtime_dir / "app"), str(model_dir)]
    from rtmdet_live_node import Runtime, annotated_jpeg, bgr_image
    from rtmdet_edge_io import postprocess, preprocess

    image_topic = rospy.get_param("~image_topic", "/hikrobot_camera/rgb")
    detections_topic = rospy.get_param("~detections_topic", "/rtmdet_tiny/detections")
    confidence = float(rospy.get_param("~confidence", 0.60))
    rate = float(rospy.get_param("~detect_hz", 10.0))
    if not 0 <= confidence <= 1 or not np.isfinite(rate) or rate <= 0:
        raise ValueError("Invalid confidence or detect_hz")

    cv2.setNumThreads(1)
    detector = Runtime(model_dir / "rtmdet_tiny_640_fp16.engine")
    detections_pub = rospy.Publisher(detections_topic, Detection2DArray, queue_size=1)
    preview_pub = rospy.Publisher("/rtmdet_tiny/annotated/compressed", CompressedImage, queue_size=1)
    ready = threading.Condition()
    latest = None

    def receive(message):
        nonlocal latest
        with ready:
            latest = message
            ready.notify()

    subscriber = rospy.Subscriber(
        image_topic, Image, receive, queue_size=1, buff_size=2**25, tcp_nodelay=True,
    )
    next_frame_at = 0.0
    try:
        while not rospy.is_shutdown():
            with ready:
                ready.wait_for(lambda: latest is not None, timeout=0.25)
                if latest is None:
                    continue
                message, latest = latest, None

            now = time.monotonic()
            if now < next_frame_at:
                continue
            next_frame_at = now + 1.0 / rate
            try:
                frame = bgr_image(message)
                tensor, scale = preprocess(frame)
                boxes = postprocess(detector(tensor), scale, frame.shape)
            except (ValueError, cv2.error) as error:
                rospy.logwarn_throttle(2, f"Invalid RTMDet input frame: {error}")
                continue
            boxes = boxes[np.isfinite(boxes).all(axis=1) & (boxes[:, 4] >= confidence)]
            detections = Detection2DArray(
                header=message.header, image_width=message.width, image_height=message.height,
                detections=[
                    Detection2D(
                        x_min=x1, y_min=y1, x_max=x2, y_max=y2, score=score, class_id=0,
                    )
                    for x1, y1, x2, y2, score in boxes.tolist()
                ],
            )
            # Empty arrays represent a processed frame with no detections.
            detections_pub.publish(detections)
            if preview_pub.get_num_connections():
                preview_pub.publish(annotated_jpeg(frame, boxes, message.header))
    finally:
        subscriber.unregister()


if __name__ == "__main__":
    main()
