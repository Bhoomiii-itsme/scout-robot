"""Integrate yaw-axis gyro (optical -y) from two IMU topics for N s: raw vs unbiased drift."""
import sys, time, math, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32MultiArray
T = float(sys.argv[1]); rclpy.init(); n = Node('yawint')
acc = {'/camera/imu': [None, 0.0, 0], '/camera/imu_unbiased': [None, 0.0, 0]}
def cb(topic):
    def f(m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9; a = acc[topic]
        if a[0] is not None and 0 < t - a[0] < 0.2: a[1] += -m.angular_velocity.y * (t - a[0])
        a[0] = t; a[2] += 1
    return f
for k in acc: n.create_subscription(Imu, k, cb(k), qos_profile_sensor_data)
bias = {}
n.create_subscription(Float32MultiArray, '/camera/gyro_bias', lambda m: bias.__setitem__('b', list(m.data)), 1)
end = time.time() + T
while time.time() < end: rclpy.spin_once(n, timeout_sec=0.05)
for k, a in acc.items(): print(f'{k}: {a[2]} msgs, integrated yaw {math.degrees(a[1]):+.2f} deg over {T:.0f} s ({math.degrees(a[1])/T*60:+.2f} deg/min)')
if 'b' in bias: print('bias deg/s', [round(math.degrees(x), 4) for x in bias['b'][:3]], 'learned s', round(bias['b'][3]))
