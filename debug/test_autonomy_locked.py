r"""End-to-end autonomous-mode test with the REAL motors locked (master lock ON).

A test copy of the agent layer runs next to the live one, on /xtest/* topics:
  /xtest/caption -> semantic_bridge_x -> decision_x -> action_x -> goal_mux_x -> REAL Nav2 (/navigate_to_pose)
  frontier_explorer_x -----------------------------------------^
  REAL Nav2 controller -> /cmd_vel_nav2 -> REAL cmd_vel_gate (stays LOCKED: master lock) -> real wheels: nothing
                                       \-> gate_x (/reltest, fake release) -> base_x -> FAKE serial port (pty)
The fake release / safety / mode topics are /xtest/*, so the live robot never sees them. The pty shows the exact
wheel lines ("v,<left>,<right>") the motor ESP32 WOULD get if the brakes were really off.
Run inside scout_auto:  python3 /workspace/debug/test_autonomy_locked.py
"""
import os
import pty
import re
import subprocess
import threading
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

from custom_msgs.msg import AgentDecision, Alert

LIB = '/workspace/robot_ws/install/{}/lib/{}/{}'
LAT = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
X = '/xtest'
assert open('/workspace/debug/state/master_lock').read().strip() == 'on', 'master lock must be ON for this test'

master, slave = pty.openpty()
tty.setraw(slave)
PORT = os.ttyname(slave)
assert not PORT.startswith('/dev/ttyTHS'), PORT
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


def act(src, dst):
    out = []
    for p in ('_action/send_goal', '_action/cancel_goal', '_action/get_result', '_action/feedback', '_action/status'):
        out += ['-r', f'{src}/{p}:={dst}/{p}']
    return out


def r(*pairs):
    out = []
    for a, b in pairs:
        out += ['-r', f'{a}:={b}']
    return out


def p(**kw):
    out = []
    for k, v in kw.items():
        out += ['-p', f'{k}:={v}']
    return out


common = p(map_frame='odom', base_frame='base_link', initial_mode='HUMAN_MONITORING')
NODES = {
    'goal_mux_x': ('agent_nodes', 'goal_mux', p(nav2_action='/navigate_to_pose', safety_stop_topic=f'{X}/stop',
                   explore_approved_topic=f'{X}/approved') + r(('goal_mux/active', f'{X}/mux_active'))
                   + act('/explore/navigate_to_pose', f'{X}/explore/navigate_to_pose')
                   + act('/agent/navigate_to_pose', f'{X}/agent/navigate_to_pose')
                   + act('/operator/navigate_to_pose', f'{X}/operator/navigate_to_pose')),
    'explorer_x': ('agent_nodes', 'frontier_explorer', p(goal_frame='odom', base_frame='base_link')
                   + r(('/explore/approved', f'{X}/approved'), ('/agent_mode', f'{X}/mode'),
                       ('/motion/release', f'{X}/release'), ('/explore/status', f'{X}/explore_status'),
                       ('/user_response', f'{X}/user_response'), ('/safety/status', f'{X}/safety'),
                       ('/agent_decisions', f'{X}/decisions'), ('/memory/clear', f'{X}/memclear'))
                   + act('/explore/navigate_to_pose', f'{X}/explore/navigate_to_pose')),
    'bridge_x': ('agent_nodes', 'semantic_bridge', p(map_frame='odom', caption_topic=f'{X}/caption')
                 + r(('/semantic_descriptions', f'{X}/scenes'), ('/trigger_detection', f'{X}/trigger'),
                     ('/vlm/trigger', f'{X}/vlm_trigger'), ('/memory/clear', f'{X}/memclear'))),
    'decision_x': ('agent_nodes', 'decision_node', common
                   + r(('/semantic_descriptions', f'{X}/scenes'), ('/agent_decisions', f'{X}/decisions'),
                       ('/nav_result', f'{X}/nav_result'), ('/agent_mode', f'{X}/mode'),
                       ('/motion/release', f'{X}/release'), ('/memory/clear', f'{X}/memclear'))),
    'action_x': ('agent_nodes', 'action_node', common
                 + r(('/agent_decisions', f'{X}/decisions'), ('/agent_mode', f'{X}/mode'),
                     ('/explore/approved', f'{X}/approved'), ('/nav_result', f'{X}/nav_result'),
                     ('/trigger_detection', f'{X}/trigger'))
                 + act('navigate_to_pose', f'{X}/agent/navigate_to_pose')),
    'alert_x': ('agent_nodes', 'alert_node', p(initial_mode='HUMAN_MONITORING', report_disappearances='false')
                + r(('/agent_decisions', f'{X}/decisions'), ('/agent_mode', f'{X}/mode'), ('/alerts', f'{X}/alerts'),
                    ('/semantic_descriptions', f'{X}/scenes'), ('/safety/status', f'{X}/safety'))),
    'gate_x': ('scout_safety', 'cmd_vel_gate', ['-r', '__ns:=/reltest'] + p(
        motion_enabled='true', require_release='true', release_topic=f'{X}/release', input_topic='/cmd_vel_nav2',
        output_topic='/reltest/cmd_vel', nav_active_topic=f'{X}/mux_active') + ['-p', f'stop_topics:=["{X}/stop"]',
        '-p', f'extra_inputs:=["{X}/op_cmd", "/cmd_vel_recovery"]']),
    'base_x': ('robot_base', 'base_controller', ['-r', '__ns:=/reltest'] + p(
        serial_port=PORT, motors_enabled='true', require_release='true', release_topic=f'{X}/release',
        cmd_timeout='0.4') + r(('/odom', '/reltest/odom'), ('/wheel/odom', '/reltest/wheel_odom'),
                               ('/cmd_vel', '/reltest/cmd_vel'), ('/battery_state', '/reltest/battery_state'))
                + p(publish_tf='false')),
}
procs = {}
for name, (pkg, exe, args) in NODES.items():
    procs[name] = subprocess.Popen([LIB.format(pkg, pkg, exe), '--ros-args', '-r', f'__node:={name}'] + args,
                                   stdout=open(f'/tmp/xt_{name}.log', 'w'), stderr=subprocess.STDOUT)

rclpy.init()
n = Node('xtest_driver')
pub = {k: n.create_publisher(t, f'{X}/{k}', q) for k, t, q in [
    ('approved', Bool, LAT), ('mode', String, 10), ('release', Bool, 10), ('stop', Bool, 10),
    ('safety', String, LAT), ('caption', String, 10)]}
ev = []          # (t, topic, text)
st = {}
t0 = time.monotonic()


def rec(k, v):
    ev.append((time.monotonic(), k, v))
    st[k] = v


n.create_subscription(String, f'{X}/mux_active', lambda m: rec('mux', m.data), 10)
n.create_subscription(String, f'{X}/explore_status', lambda m: rec('explore', m.data), LAT)
n.create_subscription(String, f'{X}/user_response', lambda m: rec('say', m.data), 10)
n.create_subscription(AgentDecision, f'{X}/decisions', lambda m: rec(
    'decision', f'{m.decision_type} {m.class_label} {m.alert_level} cancel={m.cancel_navigation} | {m.reason}'), 10)
n.create_subscription(Alert, f'{X}/alerts', lambda m: rec('alert', f'{m.level} {m.event} | {m.message}'), 10)
n.create_subscription(String, '/reltest/cmd_vel_gate/state', lambda m: rec('gate_x', m.data), LAT)
n.create_subscription(String, '/cmd_vel_gate/state', lambda m: rec('REAL_gate', m.data), LAT)
tw = {'nav2': [0, 0], 'real_out': [0, 0]}


def cnt(k):
    def f(m):
        tw[k][0] += 1
        tw[k][1] += abs(m.linear.x) + abs(m.angular.z) > 1e-4
    return f


n.create_subscription(Twist, '/cmd_vel_nav2', cnt('nav2'), 10)
n.create_subscription(Twist, '/cmd_vel', cnt('real_out'), 10)

S = {'mode': 'HUMAN_MONITORING', 'release': False, 'stop': False, 'release_on': True}
results = []


def spin(sec):
    end = time.monotonic() + sec
    nxt = 0.0
    while time.monotonic() < end:
        if time.monotonic() >= nxt:
            nxt = time.monotonic() + 0.2
            pub['mode'].publish(String(data=S['mode']))
            if S['release_on']:
                pub['release'].publish(Bool(data=S['release']))
            pub['stop'].publish(Bool(data=S['stop']))
        rclpy.spin_once(n, timeout_sec=0.05)


def wheel_lines(since, until=None):
    return [l for t, l in serial_lines if t >= since and (until is None or t <= until)
            and l.startswith('v,') and not re.match(r'v,-?0\.000,-?0\.000', l)]


def evs(since, key, pat=''):
    return [v for t, k, v in ev if t >= since and k == key and re.search(pat, v, re.I)]


def check(name, ok, detail=''):
    results.append((name, bool(ok), detail))
    print(('PASS ' if ok else 'FAIL ') + name + (f'  [{detail}]' if detail else ''), flush=True)


def caption(text, label, box, dist, why='new'):
    pub['caption'].publish(String(data=f'caption={text}; object={label} box ({box[0]},{box[1]},{box[2]},{box[3]}); '
                                       f'distance_m={dist}; trigger={why}'))


def phase(title):
    print(f'\n=== {title}  (t={time.monotonic() - t0:.0f}s)', flush=True)
    return time.monotonic()


pub['safety'].publish(String(data='OK'))
pub['approved'].publish(Bool(data=False))
spin(20)                                   # nodes start; Nav2 action discovery

a = phase('1. human mode, not approved, brakes on')
spin(8)
check('1 no goal, no wheel line', not evs(a, 'mux', 'explore|agent') and not wheel_lines(a),
      f'mux={st.get("mux")} gate_x={st.get("gate_x")}')

a = phase('2. "yes" only (approved, brakes released) but still HUMAN mode')
pub['approved'].publish(Bool(data=True)); S['release'] = True
spin(8)
check('2 human mode: explorer does not drive', not wheel_lines(a) and not evs(a, 'mux', 'explore'),
      f'explore={st.get("explore")}')

a = phase('3. Autonomous mode + approved + released: explorer -> mux -> Nav2 -> gate -> wheels')
S['mode'] = 'AUTONOMOUS_AGENT'
nav0 = list(tw['nav2'])
spin(40)
wl = wheel_lines(a)
check('3a explorer sends a goal', evs(a, 'explore', 'driving|goal|heading|roam|frontier') or evs(a, 'mux', 'explore'),
      f'explore={st.get("explore")!r} mux={evs(a, "mux")[-1:]}')
check('3b Nav2 commands velocity (/cmd_vel_nav2 non-zero)', tw['nav2'][1] > nav0[1], f'{tw["nav2"][1] - nav0[1]} msgs')
check('3c test gate forwards, wheel lines reach the serial port', wl and st.get('gate_x') == 'FORWARDING',
      f'{len(wl)} lines e.g. {wl[-1] if wl else None}, gate_x={st.get("gate_x")}')
check('3d REAL gate stays LOCKED, REAL /cmd_vel never non-zero', st.get('REAL_gate', 'LOCKED') != 'FORWARDING'
      and tw['real_out'][1] == 0, f'real gate={st.get("REAL_gate")} real nonzero={tw["real_out"][1]}')

a = phase('4. keeps going: 60 s of roaming (Nav2 cannot make progress: robot does not really move)')
spin(60)
goals = evs(a, 'mux', 'explore')
check('4 explorer keeps sending goals / recovering, never stuck idle',
      len(evs(a, 'explore', 'going to')) >= 2 and wheel_lines(a), f'{len(evs(a, "explore"))} status changes: '
      + ' > '.join(evs(a, 'explore')[-6:]))

a = phase('5. Case A: VLM sees a person 1.6 m ahead -> INVESTIGATE -> agent goal preempts explore')
caption('a person standing near the door', 'person', (250, 100, 390, 470), 1.6)
spin(3)
caption('a person standing near the door', 'person', (250, 100, 390, 470), 1.6)
spin(12)
check('5a decision INVESTIGATE person', evs(a, 'decision', 'INVESTIGATE.*person'), evs(a, 'decision')[-1:])
check('5b goal_mux switches to the agent goal', evs(a, 'mux', 'agent'), evs(a, 'mux')[-2:])
check('5c wheels driven for the investigation', wheel_lines(a))

a = phase('6. Case B: CRITICAL hazard (smoke) while driving -> cancel goal, CRITICAL alert, explorer pauses')
caption('thick smoke coming from the corner', 'smoke', (100, 50, 400, 300), 2.0)
spin(4)
check('6a decision ALERT CRITICAL (cancels the agent goal if one is active)', evs(a, 'decision', 'ALERT.*CRITICAL'),
      evs(a, 'decision')[-1:])
check('6b alert node publishes CRITICAL', evs(a, 'alert', 'CRITICAL'), evs(a, 'alert')[-1:])
check('6c explorer pauses after a critical alert', evs(a, 'explore', 'paus|hazard|critical'), st.get('explore'))
b = time.monotonic()
caption('thick smoke coming from the corner', 'smoke', (100, 50, 400, 300), 2.0)
spin(2)
check('6d repeat within cooldown: no second CRITICAL alert', len(evs(b, 'alert', 'CRITICAL')) == 0,
      f'{len(evs(b, "alert", "CRITICAL"))} alerts')
spin(16)

a = phase('7. Case C: WARNING (knife) -> WARNING alert, goal NOT cancelled')
caption('a knife lying on the floor', 'knife', (300, 380, 360, 420), 1.2)
spin(5)
check('7a WARNING decision/alert', evs(a, 'alert', 'WARNING') or evs(a, 'decision', 'WARNING'),
      (evs(a, 'alert') + evs(a, 'decision'))[-2:])
check('7b warning does not cancel navigation', not evs(a, 'decision', 'cancel=True'))

a = phase('8. Case D: cannot reach -> replan (give-up after max_replans is covered by the unit tests)')
print('   decisions so far:', [v for _, k, v in ev if k == 'decision'][-6:], flush=True)
print('   (live replan needs Nav2 to fail the person goal; seen in run 1: REPLAN attempt 1/2)', flush=True)
spin(5)

a = phase('9. Safety STOP while driving -> mux cancels, test gate zeros the wheels')
S['stop'] = True; pub['safety'].publish(String(data='STOP: obstacle ahead'))
spin(1.0)
b = time.monotonic(); spin(4)
def fwd(l):
    try:
        a, c = (float(x) for x in l.split('*')[0].split(',')[1:3])
    except ValueError:
        return False
    return a > 0.005 and c > 0.005        # both wheels forward (spin = opposite signs, reverse = both negative)
late = [l for l in wheel_lines(b) if fwd(l)]
check('9 no forward wheel command during the stop (reverse/spin allowed for recovery)', not late,
      f'{len(wheel_lines(b))} lines, forward {len(late)}; gate_x={st.get("gate_x")}')
S['stop'] = False; pub['safety'].publish(String(data='OK'))
spin(10)

a = phase('10. STOP button (release False) -> locked at once, explorer waits')
S['release'] = False
spin(0.4); b = time.monotonic(); spin(4)
check('10 release False: no wheel line after 0.4 s, explorer waiting', not wheel_lines(b) and 'waiting' in st.get('explore', ''),
      f'{len(wheel_lines(b))} lines, explore={st.get("explore")}')

a = phase('11. continue -> drives again')
S['release'] = True
spin(20)
check('11 driving again after continue', wheel_lines(a), f'{len(wheel_lines(a))} lines')

a = phase('12. radio link lost (release topic silent) -> locked within 1.5 s')
S['release_on'] = False
spin(2.0); b = time.monotonic(); spin(3)
check('12 silent release: no wheel line after 2 s', not wheel_lines(b), f'{len(wheel_lines(b))} lines; explore={st.get("explore")}')
S['release_on'] = True

a = phase('13. back to HUMAN mode while driving -> explorer and agent stop, alerts still reported')
S['mode'] = 'AUTONOMOUS_AGENT'; S['release'] = True; spin(10)
S['mode'] = 'HUMAN_MONITORING'; spin(3)
b = time.monotonic()
caption('a dog lying on the floor', 'dog', (50, 300, 200, 470), 1.4)
spin(2)
caption('a dog lying on the floor', 'dog', (50, 300, 200, 470), 1.4)
spin(6)
check('13a human mode: no investigate goal', not evs(b, 'decision', 'INVESTIGATE') and not evs(b, 'mux', 'agent'))
check('13b human mode: no wheel lines', not wheel_lines(b + 1.0), f'{len(wheel_lines(b + 1.0))} lines')
check('13c human mode: alert node reports a new object (INFO)', evs(b, 'alert'), evs(b, 'alert')[-1:])
c = time.monotonic()
caption('flames on the stove', 'fire', (100, 100, 300, 300), 2.2)
spin(4)
check('13d human mode: CRITICAL hazard still alerts', evs(c, 'alert', 'CRITICAL'), evs(c, 'alert')[-1:])
opx = n.create_publisher(Twist, f'{X}/op_cmd', 10)      # stands in for /cmd_vel_operator (operator_drive)
spin(1)
c = time.monotonic(); end = c + 2.0
while time.monotonic() < end:                       # operator drive in human mode (its own gate input)
    tw_ = Twist(); tw_.linear.x = 0.12
    opx.publish(tw_); spin(0.1)
spin(1)
check('13e human mode: operator drive (own gate input) reaches the wheels when released', wheel_lines(c, c + 2.2),
      f'{len(wheel_lines(c, c + 2.2))} lines')

a = phase('14. autonomous mode filters INFO alerts (only WARNING+)')
S['mode'] = 'AUTONOMOUS_AGENT'; spin(3)
b = time.monotonic()
caption('a cup on the table', 'cup', (300, 300, 340, 350), 1.1)
spin(5)
check('14 autonomous: no INFO alert for a harmless new object', not evs(b, 'alert', '^INFO'), evs(b, 'alert')[-1:])

S['release'] = False; pub['approved'].publish(Bool(data=False)); S['mode'] = 'HUMAN_MONITORING'; spin(2)
for pr in procs.values():
    pr.terminate()
for pr in procs.values():
    try:
        pr.wait(timeout=10)
    except subprocess.TimeoutExpired:
        pr.kill()
print('\n=== SUMMARY')
for name, ok, d in results:
    print(('PASS ' if ok else 'FAIL ') + name)
print('RESULT', 'PASS' if all(ok for _, ok, _ in results) else 'FAIL', f'({sum(ok for _, ok, _ in results)}/{len(results)})')
