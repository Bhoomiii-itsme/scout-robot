"""Operator-release test with the motor path DISCONNECTED: a second base_controller + cmd_vel_gate in the /reltest
namespace, ARMED with require_release:=true, writing to a fake serial port (pty), never /dev/ttyTHS0.
Checks: no release -> only v,0,0; release -> commands pass; release False (STOP) -> zero at once and locked;
release silent -> locked after release_timeout; safety stop still wins while released.
Run inside scout_auto:  python3 /workspace/debug/test_release.py"""
import os
import pty
import subprocess
import threading
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

NS = '/reltest'
master, slave = pty.openpty()
tty.setraw(slave)
port = os.ttyname(slave)
assert not port.startswith('/dev/ttyTHS'), port
serial_lines = []


def read_pty():
    buf = b''
    while True:
        try:
            buf += os.read(master, 1024)
        except OSError:
            return
        while b'\n' in buf:
            line, buf = buf.split(b'\n', 1)
            serial_lines.append((time.monotonic(), line.decode('ascii', 'replace')))


threading.Thread(target=read_pty, daemon=True).start()
procs = [
    subprocess.Popen(['ros2', 'run', 'robot_base', 'base_controller', '--ros-args', '-r', f'__ns:={NS}',
                      '-p', f'serial_port:={port}', '-p', 'motors_enabled:=true', '-p', 'require_release:=true',
                      '-p', f'release_topic:={NS}/motion/release', '-p', 'cmd_timeout:=0.4'],
                     stdout=open('/tmp/reltest_base.log', 'w'), stderr=subprocess.STDOUT),
    subprocess.Popen(['ros2', 'run', 'scout_safety', 'cmd_vel_gate', '--ros-args', '-r', f'__ns:={NS}',
                      '-p', 'motion_enabled:=true', '-p', 'require_release:=true',
                      '-p', f'release_topic:={NS}/motion/release', '-p', f'input_topic:={NS}/cmd_vel_nav2',
                      '-p', f'output_topic:={NS}/cmd_vel', '-p', f'stop_topics:=["{NS}/stop"]'],
                     stdout=open('/tmp/reltest_gate.log', 'w'), stderr=subprocess.STDOUT),
]

rclpy.init()
n = Node('reltest_driver')
rel = n.create_publisher(Bool, f'{NS}/motion/release', 10)
stop = n.create_publisher(Bool, f'{NS}/stop', 10)
cmd = n.create_publisher(Twist, f'{NS}/cmd_vel_nav2', 10)
st = {}
latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
n.create_subscription(String, f'{NS}/cmd_vel_gate/state', lambda m: st.__setitem__('gate', m.data), latched)
n.create_subscription(Bool, f'{NS}/base_controller/motors_enabled', lambda m: st.__setitem__('motors', m.data), 10)
ok = True


def run(sec, release=None, stop_val=False, v=0.1):
    end = time.monotonic() + sec
    while time.monotonic() < end:
        if release is not None:
            rel.publish(Bool(data=release))
        stop.publish(Bool(data=stop_val))
        t = Twist(); t.linear.x = v
        cmd.publish(t)
        rclpy.spin_once(n, timeout_sec=0.1)


def moving_lines(since):
    return [l for t, l in serial_lines if t >= since and l.startswith('v,') and not l.startswith('v,0.000,0.000')]


def check(name, cond):
    global ok
    ok &= bool(cond)
    print(('PASS ' if cond else 'FAIL ') + name, flush=True)


run(14.0, release=None)                     # nodes start, no release yet
t0 = time.monotonic(); run(2.0, release=None)
check(f'armed but not released: no wheel command (gate={st.get("gate")}, motors={st.get("motors")})',
      not moving_lines(t0) and st.get('gate') == 'LOCKED' and st.get('motors') is False)
t0 = time.monotonic(); run(2.0, release=True)
mv = moving_lines(t0)
check(f'released: commands reach the serial port ({len(mv)} lines, e.g. {mv[-1] if mv else None}, '
      f'gate={st.get("gate")}, motors={st.get("motors")})', mv and st.get('gate') == 'FORWARDING' and st.get('motors'))
t0 = time.monotonic(); run(2.0, release=True, stop_val=True)
late = [l for t, l in serial_lines if t >= t0 + 0.5 and l.startswith('v,') and not l.startswith('v,0.000,0.000')]
check(f'safety stop wins while released (gate={st.get("gate")}, moving lines after 0.5 s: {len(late)})',
      not late and st.get('gate', '').startswith('STOPPED'))
run(1.0, release=True)
t0 = time.monotonic(); run(5.0, release=True, stop_val=True, v=-0.1)     # backing off during a safety stop
rev = [t for t, l in serial_lines if t >= t0 and l.startswith('v,-')]
check(f'safety stop: reverse allowed but capped near 3 s (reverse for {(rev[-1] - rev[0]) if rev else 0:.1f} s)',
      rev and 2.0 <= rev[-1] - rev[0] <= 3.8)
run(1.0, release=True)
t0 = time.monotonic(); run(2.0, release=False)
late = [l for t, l in serial_lines if t >= t0 + 0.3 and l.startswith('v,') and not l.startswith('v,0.000,0.000')]
check(f'STOP (release False): locked at once (moving lines after 0.3 s: {len(late)}, gate={st.get("gate")}, '
      f'motors={st.get("motors")})', not late and st.get('gate') == 'LOCKED' and st.get('motors') is False)
run(1.0, release=True)
t0 = time.monotonic(); run(3.0, release=None)   # release publisher goes silent (radio_link died)
late = [l for t, l in serial_lines if t >= t0 + 2.0 and l.startswith('v,') and not l.startswith('v,0.000,0.000')]
check(f'release silent: locked within 1.5 s (moving lines after 2 s: {len(late)}, motors={st.get("motors")})',
      not late and st.get('motors') is False)
t0 = time.monotonic(); run(2.0, release=True)
check(f'continue (release True again): commands pass ({len(moving_lines(t0))} lines)', moving_lines(t0))
run(1.0, release=False)
for p in procs:
    p.terminate()
for p in procs:
    p.wait(timeout=10)
print('RESULT', 'PASS' if ok else 'FAIL')
