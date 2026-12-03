"""No-motion integration test: Stage 1 + nav2_scout + agent nodes must already be running,
with base_controller motors_enabled=false and cmd_vel_gate enable_motion=false.

Publishes ONLY fake perception (/semantic_descriptions) and operator text (/user_query).
It never publishes /cmd_vel, /cmd_vel_nav2 or Nav2 goals itself.
The whole time it counts messages on /cmd_vel: the test FAILS if even one appears.
Run it against a FRESHLY started agent layer: the decision engine remembers visited/failed spots
(0.75 m) and hazards (1.5 m, 120 s), and the robot does not move between runs, so a second run in
the same engine lifetime can (correctly) skip the INVESTIGATE step.
"""
import random
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

from custom_msgs.msg import AgentDecision, Alert, NavResult, SemanticObject, SemanticScene

RUN = '_' + str(int(time.time()) % 100000)  # unique object ids per run: the engine remembers ids it has seen
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class T(Node):
    def __init__(self):
        super().__init__('agent_integration_test')
        self.cmd_vel = 0
        self.cmd_vel_nav2 = 0
        self.nonzero_nav2 = 0
        self.decisions, self.results, self.alerts, self.replies, self.modes = [], [], [], [], []
        self.mux, self.gate, self.safety = [], [], []
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd_vel, 50)
        self.create_subscription(Twist, '/cmd_vel_nav2', self.on_nav2, 50)
        self.create_subscription(AgentDecision, '/agent_decisions', lambda m: self.decisions.append(m), 50)
        self.create_subscription(NavResult, '/nav_result', lambda m: self.results.append(m), 50)
        self.create_subscription(Alert, '/alerts', lambda m: self.alerts.append(m), 50)
        self.create_subscription(String, '/user_response', lambda m: self.replies.append(m.data), 50)
        self.create_subscription(String, '/agent_mode', lambda m: self.modes.append(m.data), 50)
        self.create_subscription(String, '/goal_mux/active', lambda m: self.mux.append(m.data), 50)
        self.create_subscription(String, '/cmd_vel_gate/state', lambda m: self.gate.append(m.data), LATCHED)
        self.create_subscription(String, '/safety/status', lambda m: self.safety.append(m.data), LATCHED)
        self.scene_pub = self.create_publisher(SemanticScene, '/semantic_descriptions', 10)
        self.query_pub = self.create_publisher(String, '/user_query', 10)

    def on_cmd_vel(self, m):
        self.cmd_vel += 1

    def on_nav2(self, m):
        self.cmd_vel_nav2 += 1
        if m.linear.x != 0.0 or m.angular.z != 0.0:
            self.nonzero_nav2 += 1

    def spin(self, s):
        end = time.time() + s
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def scene(self, *objs, summary=''):
        msg = SemanticScene()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera_color_frame'
        for obj in objs:
            oid, label, dist, desc = obj[:4]
            bearing = obj[4] if len(obj) > 4 else 0.0
            o = SemanticObject()
            o.object_id, o.class_label, o.confidence, o.distance_m, o.description = oid + RUN, label, 0.9, dist, desc
            o.bearing_rad = bearing
            o.has_position = False
            msg.objects.append(o)
        msg.scene_summary = summary
        self.scene_pub.publish(msg)

    def ask(self, text):
        self.query_pub.publish(String(data=text))


def main():
    rclpy.init()
    t = T()
    ok = True

    def check(name, cond, info=''):
        nonlocal ok
        ok &= bool(cond)
        print(('PASS ' if cond else 'FAIL ') + name + (f'  [{info}]' if info else ''), flush=True)

    t.spin(4.0)
    print('gate state:', t.gate[-1:] or '?', '| safety:', t.safety[-1:] or '?', flush=True)
    check('cmd_vel_gate is LOCKED', t.gate and t.gate[-1] == 'LOCKED', t.gate[-1:])

    # 1. human mode: a person is NOT investigated, query works
    t.ask('switch to human monitoring mode'); t.spin(1.5)
    n0 = len(t.decisions)
    t.scene(('p1', 'person', 2.0, 'a man standing in the corridor')); t.spin(2.0)
    check('HUMAN mode: person produces no INVESTIGATE',
          not any(d.decision_type == 'INVESTIGATE' for d in t.decisions[n0:]))
    t.ask('what have you observed?'); t.spin(1.5)
    check('query_node answers STATUS', any('seen' in r.lower() for r in t.replies), t.replies[-1:])

    # 2. autonomous mode: person -> INVESTIGATE in odom frame -> action_node -> goal_mux -> Nav2 (motion locked)
    t.ask('switch to autonomous mode'); t.spin(2.5)
    check('mode switched to AUTONOMOUS_AGENT', t.modes and t.modes[-1] == 'AUTONOMOUS_AGENT', t.modes[-1:])
    n0, r0 = len(t.decisions), len(t.results)
    # off to one side at a random spot: the engine (correctly) won't investigate near a remembered hazard
    # (1.5 m, 120 s) or a spot it already visited (0.75 m), and the robot does not move between runs
    pb = random.choice((-1, 1)) * random.uniform(0.6, 1.2); pd = random.uniform(2.0, 2.5)
    t.scene(('p2', 'person', pd, 'a woman walking', pb)); t.spin(3.0)
    inv = [d for d in t.decisions[n0:] if d.decision_type == 'INVESTIGATE']
    check('AUTONOMOUS: new person -> INVESTIGATE', inv,
          f'{inv[0].reason}; goal ({inv[0].target_pose.pose.position.x:.2f},{inv[0].target_pose.pose.position.y:.2f}) '
          f'frame={inv[0].target_pose.header.frame_id}' if inv else [d.decision_type for d in t.decisions[n0:]])
    if inv:
        check('goal is in the odom frame', inv[0].target_pose.header.frame_id == 'odom')
    t.spin(4.0)
    print('goal_mux states seen:', t.mux, '| /cmd_vel_nav2 msgs:', t.cmd_vel_nav2,
          '(non-zero', t.nonzero_nav2, ') | /nav_result:', [r.status for r in t.results[r0:]], flush=True)

    # 3. hazard while navigating -> CRITICAL ALERT with cancel_navigation
    n0 = len(t.decisions)
    t.scene(('h1', 'object', 2.0, 'smoke coming from a socket')); t.spin(3.0)
    al = [d for d in t.decisions[n0:] if d.decision_type == 'ALERT']
    check('hazard -> CRITICAL ALERT', al and al[0].alert_level == 'CRITICAL',
          f'{al[0].reason} cancel_navigation={al[0].cancel_navigation}' if al else '')
    check('alert_node published a HAZARD alert', any(a.event == 'HAZARD' for a in t.alerts),
          [f'{a.level}/{a.event}' for a in t.alerts][-4:])
    t.spin(4.0)

    # 4. warning-tier hazard (new keyword) -> WARNING alert, no cancel
    n0 = len(t.decisions)
    t.scene(('w1', 'object', 1.5, 'a ladder lying across the path')); t.spin(2.0)
    al = [d for d in t.decisions[n0:] if d.decision_type == 'ALERT']
    check('new WARNING keyword (ladder) -> WARNING ALERT without cancel',
          al and al[0].alert_level == 'WARNING' and not al[0].cancel_navigation, al[0].reason if al else '')

    # 5. operator queries
    t.ask('any hazards?'); t.spin(1.5)
    check('"any hazards?" reports the alert', any('alert' in r.lower() for r in t.replies[-2:]), t.replies[-1:])
    t.ask('what do you see?'); t.spin(0.5)
    t.scene(('d1', 'door', 3.0, 'a wooden door')); t.spin(1.5)
    check('"what do you see?" -> scan reply', any(r.lower().startswith('i see') for r in t.replies[-3:]), t.replies[-1:])
    t.ask('go to the door'); t.spin(3.0)
    check('"go to the door" -> human override reply', any('going to the door' in r.lower() for r in t.replies[-3:]),
          t.replies[-2:])
    t.spin(3.0)
    t.ask('stop'); t.spin(2.0)
    check('"stop" -> human mode', t.modes and t.modes[-1] == 'HUMAN_MONITORING', t.replies[-1:])

    # 6. the one that matters
    t.spin(2.0)
    check('NO message ever reached /cmd_vel', t.cmd_vel == 0, f'/cmd_vel={t.cmd_vel}, /cmd_vel_nav2={t.cmd_vel_nav2}')
    print('decisions:', [(d.decision_type, d.alert_level, d.object_id) for d in t.decisions], flush=True)
    print('nav results:', [r.status for r in t.results], flush=True)
    print('alerts:', [(a.level, a.event, a.message[:50]) for a in t.alerts], flush=True)
    print('safety status:', t.safety[-1:], '| mux:', t.mux, flush=True)
    print('RESULT', 'PASS' if ok else 'FAIL', flush=True)
    t.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
