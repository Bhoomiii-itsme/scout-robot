#!/usr/bin/env python3
"""Read-only: log EKF yaw, VO yaw and gyro yaw rate once a second. usage: yaw_trace.py [seconds]"""
import math, sys, time
import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from rclpy.qos import qos_profile_sensor_data
DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 180
rclpy.init(); n = rclpy.create_node('yaw_trace')
yaw = {}; gmax = [0.0]
def mk(t):
    def cb(m):
        q = m.pose.pose.orientation
        yaw[t] = math.degrees(math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
    return cb
for t in ('/odometry/filtered', '/vo'): n.create_subscription(Odometry, t, mk(t), 10)
def g(m):
    w = -m.angular_velocity.y  # base yaw rate = -optical y
    if abs(w) > abs(gmax[0]): gmax[0] = w
n.create_subscription(Imu, '/camera/imu', g, qos_profile_sensor_data)
t0 = time.time(); nxt = t0 + 1
while time.time() - t0 < DUR:
    rclpy.spin_once(n, timeout_sec=0.05)
    if time.time() >= nxt:
        nxt += 1
        print(f"{time.strftime('%H:%M:%S')} ekf_yaw={yaw.get('/odometry/filtered', float('nan')):+7.1f}  "
              f"vo_yaw={yaw.get('/vo', float('nan')):+7.1f}  gyro_peak={math.degrees(gmax[0]):+6.1f} deg/s", flush=True)
        gmax[0] = 0.0
