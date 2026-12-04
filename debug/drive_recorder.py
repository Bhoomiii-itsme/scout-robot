#!/usr/bin/env python3
"""Read-only drive recorder: WHY does Scout stop and go during autonomous goals? (5 Dec 2026)

Follows one command through the whole chain, 10 rows a second, and at the end says where the time went:
  controller (/cmd_vel_nav) -> velocity smoother (/cmd_vel_nav2) -> cmd_vel_gate (/cmd_vel) -> base_controller
  -> wheels (/wheel/odom twist = what the wheels really did)
plus the goal status, the safety monitor, the gate state, the operator release, the motor lock and how fresh the
depth image is. Publishes nothing; never touches the motors. Images are counted raw (not unpacked), so the
recorder itself costs little CPU.

usage (in scout_auto, with the ROS env from the handoff):
  python3 /workspace/debug/drive_recorder.py [seconds=120] [out.csv]
Start it, then let Scout explore (or send one goal). Summary at the end, CSV for plots.
"""
import csv
import math
import sys
import time
from collections import Counter

import rclpy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
MOVE_V, MOVE_W = 0.02, 0.05          # m/s, rad/s: below this a command or a wheel speed counts as "still"
STALE_CMD_S = 0.5                     # a command older than this counts as zero
ACTIVE = {1, 2}                       # GoalStatus ACCEPTED, EXECUTING


class Recorder(Node):
    def __init__(self):
        super().__init__('drive_recorder')
        self.last = {}                 # topic -> (monotonic time, value)
        self.count = Counter()         # topic -> messages since the last row
        for topic in ('/cmd_vel_nav', '/cmd_vel_nav2', '/cmd_vel', '/cmd_vel_recovery', '/cmd_vel_operator'):
            self.create_subscription(Twist, topic, lambda m, t=topic: self.put(t, (m.linear.x, m.angular.z)), 10)
        self.create_subscription(Odometry, '/wheel/odom', lambda m: self.put(
            'wheel', (m.twist.twist.linear.x, m.twist.twist.angular.z)), 20)
        self.create_subscription(Odometry, '/odometry/filtered', self.on_pose, 10)
        self.create_subscription(String, '/safety/status', lambda m: self.put('safety', m.data), LATCHED)
        self.create_subscription(Bool, '/safety/stop', lambda m: self.put('stop', m.data), 10)
        self.create_subscription(String, '/cmd_vel_gate/state', lambda m: self.put('gate', m.data), LATCHED)
        self.create_subscription(Bool, '/motion/release', lambda m: self.put('release', m.data), 10)
        self.create_subscription(Bool, '/base_controller/motors_enabled', lambda m: self.put('motors', m.data), LATCHED)
        self.create_subscription(String, '/explore/status', lambda m: self.put('explore', m.data), LATCHED)
        self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', self.on_goal, LATCHED)
        self.create_subscription(Image, '/camera/aligned_depth_to_color/image_raw', lambda m: self.put('depth', 1),
                                 qos_profile_sensor_data, raw=True)

    def put(self, key, value):
        self.last[key] = (time.monotonic(), value)
        self.count[key] += 1

    def on_pose(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.put('pose', (m.pose.pose.position.x, m.pose.pose.position.y, yaw))

    def on_goal(self, m):
        st = [s.status for s in m.status_list]
        self.put('goal', 'active' if any(s in ACTIVE for s in st) else (f'ended:{st[-1]}' if st else 'none'))

    def cmd(self, key):
        """(v, w) if fresh, else (0, 0)."""
        t, v = self.last.get(key, (0.0, (0.0, 0.0)))
        return v if time.monotonic() - t < STALE_CMD_S else (0.0, 0.0)

    def val(self, key, default=''):
        return self.last.get(key, (0.0, default))[1]

    def age(self, key):
        t = self.last.get(key, (None, None))[0]
        return round(time.monotonic() - t, 2) if t else ''


def moving(vw):
    return abs(vw[0]) > MOVE_V or abs(vw[1]) > MOVE_W


def classify(goal, nav, gate, wheel, safety, release, motors):
    """Where is the chain broken in this tenth of a second?"""
    if goal != 'active':
        return 'no goal'
    if not moving(nav):
        return 'goal, controller says 0'
    if not moving(gate):
        if str(safety).startswith('STOP'):
            return 'blocked: safety STOP'
        if release is False:
            return 'blocked: no operator release'
        if motors is False:
            return 'blocked: motors locked'
        return 'blocked: gate (other)'
    if not moving(wheel):
        return 'commanded, wheels still (stall?)'
    return 'moving'


def main():
    dur = float(sys.argv[1]) if len(sys.argv) > 1 else 120.0
    out = sys.argv[2] if len(sys.argv) > 2 else f'/workspace/logs/drive_rec_{time.strftime("%H%M%S")}.csv'
    rclpy.init()
    n = Recorder()
    rows, states, safety_changes, prev_safety = 0, Counter(), 0, None
    rates = Counter()
    t0 = time.monotonic()
    next_row = t0
    with open(out, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t', 'class', 'goal', 'explore', 'nav_v', 'nav_w', 'smooth_v', 'smooth_w', 'gate_v', 'gate_w',
                    'wheel_v', 'wheel_w', 'x', 'y', 'yaw_deg', 'safety', 'gate', 'release', 'motors',
                    'depth_age_s', 'nav_msgs', 'depth_msgs'])
        while time.monotonic() - t0 < dur:
            rclpy.spin_once(n, timeout_sec=0.02)
            if time.monotonic() < next_row:
                continue
            next_row += 0.1
            nav, smooth, gate, wheel = n.cmd('/cmd_vel_nav'), n.cmd('/cmd_vel_nav2'), n.cmd('/cmd_vel'), n.cmd('wheel')
            goal, safety = n.val('goal', 'none'), n.val('safety')
            release, motors = n.val('release', None), n.val('motors', None)
            c = classify(goal, nav, gate, wheel, safety, release, motors)
            states[c] += 1
            if safety != prev_safety:
                safety_changes += prev_safety is not None
                prev_safety = safety
            for k in ('/cmd_vel_nav', 'depth'):
                rates[k] += n.count[k]
            x, y, yaw = n.val('pose', (float('nan'),) * 3)
            w.writerow([round(time.monotonic() - t0, 1), c, goal, n.val('explore'), *[round(a, 3) for a in nav],
                        *[round(a, 3) for a in smooth], *[round(a, 3) for a in gate], *[round(a, 3) for a in wheel],
                        round(x, 3), round(y, 3), round(math.degrees(yaw), 1), safety, n.val('gate'), release, motors,
                        n.age('depth'), n.count['/cmd_vel_nav'], n.count['depth']])
            n.count.clear()
            rows += 1
    el = time.monotonic() - t0
    print(f'{rows} rows in {el:.0f} s -> {out}')
    print('where the time went (goal active rows matter):')
    for k, v in states.most_common():
        print(f'  {100 * v / max(rows, 1):5.1f}%  {k}')
    print(f'controller commands {rates["/cmd_vel_nav"] / el:.1f}/s (Nav2 controller_frequency: 5), '
          f'aligned depth {rates["depth"] / el:.1f}/s, safety status changed {safety_changes}x')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
