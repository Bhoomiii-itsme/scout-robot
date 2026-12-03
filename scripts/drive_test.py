import time, rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

DURATION = 5.0   # seconds
SPEED = 0.10     # commanded m/s

class T(Node):
    def __init__(s):
        super().__init__('drive_test')
        s.pub = s.create_publisher(Twist, '/cmd_vel', 10)
        s.create_subscription(Odometry, '/wheel/odom', s.cb, 10)
        s.x = None
    def cb(s, m):
        s.x = m.pose.pose.position.x

rclpy.init(); n = T()
t0 = time.time()
while n.x is None and time.time() - t0 < 5:
    rclpy.spin_once(n, timeout_sec=0.1)
if n.x is None:
    print('No /wheel/odom - is base_controller running?'); raise SystemExit
x0 = n.x
print('Driving for %.1f s...' % DURATION)
msg = Twist(); msg.linear.x = SPEED
end = time.time() + DURATION; last = 0.0
try:
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.02)
        if time.time() - last >= 0.05:
            n.pub.publish(msg); last = time.time()
finally:
    for _ in range(10):
        n.pub.publish(Twist()); time.sleep(0.05)
end = time.time() + 1.5
while time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.05)
print('Odometry distance: %.3f m' % (n.x - x0))
print('Now measure the real distance with the tape.')
rclpy.shutdown()
