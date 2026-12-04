"""Yaw drift of the live EKF vs the test EKF over N s."""
import sys, time, math, rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
T = float(sys.argv[1]); rclpy.init(); n = Node('ekfcmp'); d = {}
def yw(q): return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
def cb(k):
    def f(m):
        y = yw(m.pose.pose.orientation); d.setdefault(k, [y, y, 0]); d[k][1] = y; d[k][2] += 1
    return f
for k in ('/odometry/filtered', '/test/odometry/filtered'): n.create_subscription(Odometry, k, cb(k), 10)
end = time.time() + T
while time.time() < end: rclpy.spin_once(n, timeout_sec=0.05)
for k, v in d.items(): print(f'{k}: {v[2]} msgs, yaw change {math.degrees((v[1]-v[0]+math.pi)%(2*math.pi)-math.pi):+.2f} deg in {T:.0f} s')
