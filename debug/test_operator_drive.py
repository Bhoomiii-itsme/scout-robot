"""operator_drive alone on /xtest topics (no gate, no wheels): forward until stop, 90-degree turns stop by
themselves even when odometry is frozen, release False stops at once.  Run inside scout_auto."""
import subprocess, time, rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
P = subprocess.Popen(['/workspace/robot_ws/install/scout_web/lib/scout_web/operator_drive', '--ros-args', '-r', '__node:=drive_x',
                      '-p', 'output_topic:=/xtest/drive_out', '-p', 'odom_topic:=/xtest/odom', '-r', '/operator/drive:=/xtest/drive',
                      '-r', '/motion/release:=/xtest/release', '-r', '/operator/drive_state:=/xtest/drive_state'],
                     stdout=open('/tmp/xt_drive.log', 'w'), stderr=subprocess.STDOUT)
rclpy.init(); n = Node('drive_test'); out = []
dr = n.create_publisher(String, '/xtest/drive', 10); rl = n.create_publisher(Bool, '/xtest/release', 10)
od = n.create_publisher(Odometry, '/xtest/odom', 10)
n.create_subscription(Twist, '/xtest/drive_out', lambda m: out.append((time.monotonic(), m.linear.x, m.angular.z)), 10)
ok = True
YAW = [0.0]
def spin(sec, odom_rate=0.0, yaw_rate=0.0):
    end = time.monotonic() + sec; nx = 0.0
    while time.monotonic() < end:
        if odom_rate and time.monotonic() >= nx:
            nx = time.monotonic() + 1 / odom_rate; YAW[0] -= yaw_rate / odom_rate; yaw = YAW[0]
            m = Odometry(); import math; m.pose.pose.orientation.z = math.sin(yaw / 2); m.pose.pose.orientation.w = math.cos(yaw / 2); od.publish(m)
        rclpy.spin_once(n, timeout_sec=0.02)
def moving(a, b): return [o for o in out if a <= o[0] <= b and (abs(o[1]) > 1e-3 or abs(o[2]) > 1e-3)]
def check(name, c):
    global ok; ok &= bool(c); print(('PASS ' if c else 'FAIL ') + name, flush=True)
spin(10)
t = time.monotonic(); dr.publish(String(data='forward')); spin(3); dr.publish(String(data='stop')); spin(1)
m = moving(t, t + 3.2); check(f'forward drives until stop ({len(m)} msgs), then zero', len(m) >= 20 and not moving(t + 3.4, time.monotonic()))
t = time.monotonic(); dr.publish(String(data='left')); spin(6, odom_rate=20, yaw_rate=0.7)
m = moving(t, time.monotonic()); d = m[-1][0] - m[0][0] if m else 0
check(f'left with live odometry stops near 82 deg ({d:.1f} s at 0.7 rad/s = {d * 0.7 * 57.3:.0f} deg)', 1.5 < d < 3.0)   # 82 deg = 2.0 s + simulated-odometry lag
t = time.monotonic(); dr.publish(String(data='right')); spin(8, odom_rate=20, yaw_rate=0.0)   # odometry frozen (wheels stuck / no odom)
m = moving(t, time.monotonic()); d = m[-1][0] - m[0][0] if m else 0
check(f'right with FROZEN odometry stops at the nominal time ({d:.1f} s)', 0 < d <= 2.3)
t = time.monotonic(); dr.publish(String(data='right')); spin(6)                             # no odometry at all
m = moving(t, time.monotonic()); d = m[-1][0] - m[0][0] if m else 0
check(f'right with NO odometry stops at the nominal time ({d:.1f} s)', 0 < d <= 2.3)
t = time.monotonic(); dr.publish(String(data='back')); spin(1.5); rl.publish(Bool(data=False)); spin(0.3); t2 = time.monotonic(); spin(2)
check('release False stops the drive at once', moving(t, t + 1.4) and not moving(t2, time.monotonic()))
P.terminate(); P.wait(5)
print('RESULT', 'PASS' if ok else 'FAIL')
