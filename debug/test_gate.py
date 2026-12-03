"""Offline tests for cmd_vel_gate. Never touches /cmd_vel: the unlocked gate writes /test_gate_out."""
import subprocess, time, sys
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, String

OUT = '/test_gate_out'
def start(enabled):
    return subprocess.Popen(['ros2', 'run', 'scout_safety', 'cmd_vel_gate', '--ros-args',
        '-p', f'motion_enabled:={str(enabled).lower()}', '-p', 'input_topic:=/test_gate_in',
        '-p', f'output_topic:={OUT}', '-p', 'stop_topics:=[/test_stop]', '-r', '__node:=test_gate'],
        stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)

rclpy.init(); n = Node('gate_tester')
got = []; states = []
n.create_subscription(Twist, OUT, lambda m: got.append((m.linear.x, m.angular.z)), 10)
pin = n.create_publisher(Twist, '/test_gate_in', 10)
pstop = n.create_publisher(Bool, '/test_stop', 10)
def spin(t):
    e = time.time() + t
    while time.time() < e: rclpy.spin_once(n, timeout_sec=0.02)
def send(v, w, k=10):
    for _ in range(k):
        m = Twist(); m.linear.x = v; m.angular.z = w; pin.publish(m); spin(0.05)
ok = True
def check(name, cond):
    global ok; ok &= cond; print(('PASS ' if cond else 'FAIL ') + name)

p = start(False); spin(3.0)
send(0.2, 0.3); spin(0.5)
check('locked gate forwards nothing', len(got) == 0)
r = subprocess.run(['ros2', 'param', 'set', '/test_gate', 'motion_enabled', 'true'], capture_output=True, text=True)
check('runtime unlock refused: ' + (r.stdout + r.stderr).strip()[:70], 'read-only' in (r.stdout + r.stderr).lower() or 'failed' in r.stdout.lower())
p.terminate(); p.wait()

got.clear(); p = start(True); spin(3.0)
send(0.10, 0.2); spin(0.3)
check(f'unlocked forwards small cmd {got[-1] if got else None}', bool(got) and abs(got[-1][0]-0.10) < 1e-6)
got.clear(); send(0.50, 0.0); spin(0.3)
check(f'speed capped to 0.25 ({max(g[0] for g in got) if got else None})', bool(got) and max(g[0] for g in got) <= 0.25 + 1e-9)
got.clear(); send(0.50, 2.4); spin(0.3)
v, w = got[-1] if got else (9, 9)
check(f'v and w scaled together (v={v:.3f} w={w:.3f}, curvature {w/v:.2f} == 4.8)', abs(w / v - 4.8) < 1e-6 and w <= 1.2 + 1e-9)
got.clear(); spin(1.0)
check('zero sent after input timeout', got[-1:] == [(0.0, 0.0)])
for _ in range(3): pstop.publish(Bool(data=True)); spin(0.05)
got.clear(); send(0.1, 0.0); spin(0.3)
check('stop topic True blocks motion', all(g == (0.0, 0.0) for g in got))
for _ in range(3): pstop.publish(Bool(data=False)); spin(0.05)
got.clear(); send(0.1, 0.0)
check('stop released -> forwards again', any(g[0] > 0 for g in got))
spin(1.5); got.clear(); send(0.1, 0.0)
check(f'silent stop source (>1 s) treated as STOP (forwarded: {got})', not any(g[0] != 0.0 or g[1] != 0.0 for g in got))
p.terminate(); p.wait()
print('RESULT', 'PASS' if ok else 'FAIL')
