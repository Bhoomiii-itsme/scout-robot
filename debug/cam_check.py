#!/usr/bin/env python3
"""Is the L515 really streaming? Counts colour and depth frames for a few seconds (read-only).
    python3 cam_check.py [seconds=15] [min_hz=0.5]
Exit 0 = both streams at least min_hz, 1 = not (prints the rates). Used by scout_boot.sh after the stack
starts: a cold-booted L515 often enumerates but sends nothing (4 Dec 2026)."""
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

T = float(sys.argv[1]) if len(sys.argv) > 1 else 15.0
MIN_HZ = float(sys.argv[2]) if len(sys.argv) > 2 else 0.5
TOPICS = {'colour': '/camera/color/image_raw', 'depth': '/camera/aligned_depth_to_color/image_raw'}

rclpy.init()
n = Node('cam_check')
count = {k: 0 for k in TOPICS}
for k, t in TOPICS.items():
    # raw=True: only counting, so skip unpacking the images
    n.create_subscription(Image, t, lambda _m, k=k: count.__setitem__(k, count[k] + 1), qos_profile_sensor_data,
                          raw=True)
end = time.monotonic() + T
while time.monotonic() < end:
    rclpy.spin_once(n, timeout_sec=0.1)
hz = {k: v / T for k, v in count.items()}
ok = all(v >= MIN_HZ for v in hz.values())
print('cam_check: ' + ', '.join(f'{k} {v:.1f} Hz' for k, v in hz.items()) + (' OK' if ok else ' -> CAMERA NOT STREAMING'))
n.destroy_node()
rclpy.shutdown()
sys.exit(0 if ok else 1)
