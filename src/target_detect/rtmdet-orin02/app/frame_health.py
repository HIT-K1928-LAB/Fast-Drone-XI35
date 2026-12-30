#!/usr/bin/env python3
"""Observe existing ROS image streams without opening/resetting the camera."""
from collections import deque
import json
import os
from pathlib import Path
import sys
import threading
import time

import rospy
from sensor_msgs.msg import Image, CompressedImage


def main():
    target = Path(sys.argv[1])
    rospy.init_node('orin02_recording_health', anonymous=True, disable_signals=True)
    guard = threading.Lock()
    values = {'raw': {'times': deque()}, 'annotated': {'times': deque()}}

    def receive(msg, name):
        now = time.monotonic()
        with guard:
            item = values[name]
            item['last'] = now
            item['times'].append(now)
            while item['times'] and item['times'][0] < now - 10:
                item['times'].popleft()
            item['age'] = ((rospy.Time.now() - msg.header.stamp).to_sec()
                           if msg.header.stamp.to_sec() else None)
            if name == 'raw':
                item['width'], item['height'] = msg.width, msg.height

    rospy.Subscriber('/camera/color/image_raw', Image,
                     lambda msg: receive(msg, 'raw'), queue_size=1,
                     buff_size=2**22, tcp_nodelay=True)
    rospy.Subscriber('/rtmdet_tiny/annotated/compressed', CompressedImage,
                     lambda msg: receive(msg, 'annotated'), queue_size=1,
                     buff_size=2**22, tcp_nodelay=True)
    while not rospy.is_shutdown():
        now = time.monotonic()
        snapshot = {'updated': now}
        with guard:
            for name, item in values.items():
                times = [t for t in item['times'] if now - t < 10]
                rate = ((len(times) - 1) / (times[-1] - times[0])
                        if len(times) > 1 and times[-1] > times[0] else 0)
                snapshot[name] = {k: v for k, v in item.items() if k != 'times'}
                snapshot[name]['fps'] = round(rate, 1)
        pending = target.with_suffix('.tmp')
        pending.write_text(json.dumps(snapshot))
        os.replace(str(pending), str(target))
        time.sleep(1)


if __name__ == '__main__':
    main()
