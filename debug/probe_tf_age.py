"""Read-only: age of odom->base_footprint/base_link TF and of /odometry/filtered stamps over 15 s."""
import time, numpy as np, rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from nav_msgs.msg import Odometry
rclpy.init(); n = Node('probe_tf_age'); tf_age, od_age = [], []
def now(): return n.get_clock().now()
def on_tf(m):
    for t in m.transforms:
        if t.header.frame_id == 'odom':
            tf_age.append((now() - Time.from_msg(t.header.stamp)).nanoseconds * 1e-9)
n.create_subscription(TFMessage, '/tf', on_tf, 100)
n.create_subscription(Odometry, '/odometry/filtered', lambda m: od_age.append((now() - Time.from_msg(m.header.stamp)).nanoseconds * 1e-9), 50)
end = time.time() + 15
while time.time() < end: rclpy.spin_once(n, timeout_sec=0.05)
for name, a in (('odom->* TF', tf_age), ('/odometry/filtered', od_age)):
    a = np.array(a)
    if a.size: print(f'{name}: {a.size/15:.1f} Hz, age median {np.median(a)*1000:.0f} ms, p95 {np.percentile(a,95)*1000:.0f} ms, max {a.max()*1000:.0f} ms')
    else: print(name, 'none')
