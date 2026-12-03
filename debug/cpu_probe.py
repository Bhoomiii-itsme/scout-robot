#!/usr/bin/env python3
"""Read-only CPU probe: what does one Python subscriber cost? usage: cpu_probe.py tf|tfplain|depth|depthraw [s]"""
import os, sys, time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from tf2_ros import Buffer, TransformListener
mode = sys.argv[1]; dur = float(sys.argv[2]) if len(sys.argv) > 2 else 20
rclpy.init(); n = rclpy.create_node('cpu_probe_' + mode); cnt = [0]
if mode == 'tf':
    b = Buffer(); l = TransformListener(b, n)
elif mode == 'tfplain':
    from tf2_msgs.msg import TFMessage
    from rclpy.qos import QoSProfile
    n.create_subscription(TFMessage, '/tf', lambda m: cnt.__setitem__(0, cnt[0] + 1), QoSProfile(depth=100))
else:
    n.create_subscription(Image, '/camera/aligned_depth_to_color/image_raw',
                          lambda m: cnt.__setitem__(0, cnt[0] + 1), qos_profile_sensor_data, raw=(mode == 'depthraw'))
t0 = time.time(); c0 = time.process_time()
while time.time() - t0 < dur: rclpy.spin_once(n, timeout_sec=0.1)
print(f'{mode}: {100 * (time.process_time() - c0) / (time.time() - t0):.0f}% of one core, {cnt[0] / dur:.1f} msg/s')
