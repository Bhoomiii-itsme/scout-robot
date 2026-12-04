#!/usr/bin/env python3
"""Radio text link: commands, VLM captions, replies, alerts and a tiny status line over a serial radio.

Default radio: an ESP32 running firmware/scout_espnow_bridge (ESP-NOW, ~250-byte packets), plugged into a
Jetson USB port. The same code also drives LoRa modules (mode:=transparent for EBYTE E22/E220/E32,
mode:=rylr for REYAX RYLR89x/RYLR998). The motor ESP32 on /dev/ttyTHS0 is NEVER opened by this node.
Only short text goes over the radio: no map, no images (those stay on the Wi-Fi/USB test page).

Wire format: one ASCII line per packet, at most max_line bytes, ending in *XX (XOR checksum of
everything before the '*', two hex digits) so corrupted or foreign packets are dropped.
Lines starting with '#' are the ESP32 bridge's own notices (#RSSI, #LINK, #PAIRED, ...), never commands.

  robot -> operator
    S <seq> L<0|1> R<0|1> G<L|F|S|?> F<O|S|?> M<A|H|?> E<-|W|Y|N> B<0|1> P<x>,<y>,<yaw_deg> V<v>
                      L1 = full speed driving impossible (gate not forwarding or base motors off)
                      R1 = motors released (base motors on + operator release): even with L1 (a safety stop)
                           the gate still lets REVERSE and TURNS through, so Scout CAN move
                      status (every status_period_s, and at once when lock/safety/explore changes)
                      E = explore question: - not ready yet, W waiting for the operator, Y approved, N not yet
                      (no map or network details: the map lives only on the separate map console, 4 Dec 2026)
    P <text>          question for the operator (boot: "Scout is ready. Start exploring the area now?")
    C <caption>       new VLM caption           R <reply>      query_node reply (/user_response)
    A <I|W|C> <text>  alert                     K <ok|no> <reason>   command acknowledged / refused
    + <more text>     continuation of the previous C/R/A line when the text did not fit in one packet
  operator -> robot  (prefixed by the PIN when pin is set:  "<pin> Q go to the door*XX")
    Q <text>   operator text -> /user_query (same motion rule as the web page)
    X          stop (always allowed)
    D          ask the VLM for a caption now (/vlm/trigger)
    ?          send a status line now
    E <Y|N|?>  answer the explore question (Y = start exploring, N = not yet, ? = ask me again)
    M <H|A>    mode: H = human monitoring (always allowed), A = autonomous (a motion command: refused while locked)
    V <F|B|L|R|S> drive: forward / back / turn left / turn right, kept up until stop (S, X or "stop").
               Releases the brakes and pauses exploring; refused while the master lock is on. operator_drive
               turns it into slow /cmd_vel_operator, so the motion gate and the safety stop still apply.
    W CLEAR    clear the object memory (/memory/clear: object_memory, query_node, decision_node)
    Z RESET    start a new, empty map (/rtabmap/reset); the old database file is copied first (rtabmap.db.pre_reset_*).
               Also clears the object memory (/memory/clear): its positions belong to the old map.
    L <ON|OFF> MASTER LOCK. ON = motors locked whatever the operator answers; OFF = yes/continue release them.
               The site sends it only for text TYPED in the command box ("master lock on" / "master lock off"),
               never for speech; Q text that mentions the master lock is refused here too. The state is saved
               in master_lock_file and survives reboots; no file = ON.

    O NODES    STOP + stop all nodes (the site's top-right STOP button sends X first, then this): the motors are
               locked at once, then `stack.sh down` runs in the background (rtabmap saves its map). The robot answers
               "K ok nodes stopping", then "K ok nodes stopped" (or "K no nodes ..."); the site then closes its radio
               link. Refused while the stack is still starting (stopping then could corrupt rtabmap.db). This node,
               the web console and the VLM keep running, so the stack can be started again without a reboot.
    H          operator heartbeat (the site sends it every 0.4 s while connected)

LATE COMMANDS ARE DROPPED: one thread only reads the radio (H and X are handled right there); every other
command goes to a worker with the time it was read and is ignored if it waited more than max_cmd_age_s.
Before (4 Dec 2026) a 2.7 GB map backup copied on the reading thread stopped all reading for ~55 s, and the
site's retries then ran in one burst: two more map resets and a stale "yes, explore" that released the motors.

EXPLORE + OPERATOR RELEASE: "yes" (E Y, also sent for "continue") sets /explore/approved and RELEASES
motion: /motion/release True, re-published at 2 Hz (at once on any change). STOP (X) or "not yet" (E N) sets it False at once.
The release also drops by itself when nothing has been heard from the operator for operator_timeout_s
(1.5 s: radio out of range, page closed; checked every 0.1 s), so a lost link means stopped within ~1.6 s:
cmd_vel_gate locks and sends a zero Twist, base_controller brakes.
base_controller and cmd_vel_gate obey the release only when they were started ARMED (motors_enabled:=true /
enable_motion:=true with require_release:=true). Started locked (the default), the release changes nothing.

MOTION RULE: identical to the web console (scout_web.command_filter.MotionGuard). This node never
publishes /cmd_vel or action goals; motion text is refused while either lock is on.
"""
from __future__ import annotations

import math
import queue
import threading
import time
from collections import deque

import rclpy
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import Empty as EmptySrv

from scout_web.command_filter import MotionGuard, clean_text
import re
import glob
import os
import subprocess

from scout_web.radio_proto import frame, rylr_parse, rylr_send, split_text, unframe

try:
    from custom_msgs.msg import Alert as AlertMsg
except Exception:  # pragma: no cover
    AlertMsg = None

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


DRIVE_RE = re.compile(r'^(please )?(go |move |drive |turn |rotate )?(?P<d>forward|forwards|ahead|straight|back|backward|backwards|'
                      r'reverse|left|right)( please)?$', re.I)


def drive_word(text: str):
    m = DRIVE_RE.match(text.strip().rstrip('.!'))
    if not m:
        return None
    d = m.group('d').lower()
    return {'forwards': 'forward', 'ahead': 'forward', 'straight': 'forward', 'backward': 'back',
            'backwards': 'back', 'reverse': 'back'}.get(d, d)


class RadioLink(Node):
    def __init__(self) -> None:
        super().__init__('radio_link')
        ro = ParameterDescriptor(read_only=True)
        p = self.declare_parameter
        p('port', 'auto', ro)                 # auto = first USB serial ESP32 (never /dev/ttyTHS*)
        p('baud', 115200, ro)                 # ESP32 bridge: 115200; LoRa modules: usually 9600
        p('mode', 'espnow', ro)               # espnow | transparent | rylr
        p('rylr_address', 0, ro)              # destination address for AT+SEND (rylr mode)
        p('max_line', 240, ro)                # bytes per packet incl. checksum (ESP-NOW: <= 248; LoRa: ~200)
        p('min_gap_s', 0.05, ro)              # at most one packet per gap (LoRa: ~1.0 for airtime)
        p('status_period_s', 15.0, ro)
        p('pin', '', ro)
        p('allow_motion_commands', False,
          ParameterDescriptor(read_only=True, description='false = the radio can never send a motion command'))
        p('odom_topic', '/odometry/filtered', ro)
        p('explore_prompt', True, ro)          # ask the operator before exploring (boot question)
        p('explore_require_vlm', True, ro)     # "ready" also needs the VLM node (/vlm/caption publisher)
        p('explore_repeat_s', 30.0, ro)        # repeat the question while unanswered
        p('explore_reask_s', 0.0, ro)          # after "not yet": ask again after this long (0 = only on request)
        p('rtabmap_db', '/root/.ros/rtabmap.db', ro)   # copied before a map reset
        p('stack_script', '/workspace/debug/stack.sh', ro)   # O NODES runs "<it> down"
        p('operator_timeout_s', 1.5, ro)       # release drops when the operator has been silent this long
        p('max_cmd_age_s', 2.0, ro)            # a command that waited longer than this (robot busy) is ignored
        p('master_lock_file', '/workspace/debug/state/master_lock', ro)   # 'on' / 'off'; missing = on
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.g = g
        self.guard = MotionGuard(bool(g('allow_motion_commands')))
        self.out: deque = deque(maxlen=20)   # pending lines (oldest dropped first when the radio is slow)
        self.out_lock = threading.Lock()
        self.gate, self.motors, self.motors_t = 'UNKNOWN', None, 0.0
        self.safety, self.mode = 'UNKNOWN', '?'
        self.pose = None
        self.seq = 0
        self.last_key = None
        self.explore = '-' if g('explore_prompt') else 'N'
        self.explore_t = 0.0                  # last time the question was sent / answered
        self.ready_logged = False

        self.create_subscription(String, '/vlm/caption',      # the frame stamp is for the robot's nodes only
                                 lambda m: self.send_text('C', re.sub(r'; stamp=[\d.]+', '', m.data)), 10)
        self.create_subscription(String, '/user_response', lambda m: self.send_text('R', m.data), 10)
        self.radio_state = {}
        self.create_subscription(String, '/cmd_vel_gate/state', self.on_gate, LATCHED)
        self.create_subscription(String, '/safety/status', self.on_safety, LATCHED)
        self.create_subscription(String, '/agent_mode', self.on_mode, 10)
        self.create_subscription(Bool, '/base_controller/motors_enabled', self.on_motors, 10)
        self.create_subscription(Odometry, g('odom_topic'), self.on_odom, 2)
        if AlertMsg is not None:
            self.create_subscription(AlertMsg, '/alerts', self.on_alert, 10)
        self.query_pub = self.create_publisher(String, '/user_query', 10)
        self.trigger_pub = self.create_publisher(Empty, '/vlm/trigger', 10)
        self.reset_cli = self.create_client(EmptySrv, '/rtabmap/reset')
        self.map_reset_pub = self.create_publisher(Empty, '/map_reset', 10)
        self.memory_clear_pub = self.create_publisher(Empty, '/memory/clear', 10)
        self.drive_pub = self.create_publisher(String, '/operator/drive', 10)
        self.last_reset = 0.0
        self.released = False
        self.op_seen = 0.0
        self.master = self._load_master()
        self.get_logger().warn(f'master lock {"ON (motors stay locked)" if self.master else "OFF"}')
        self.release_pub = self.create_publisher(Bool, '/motion/release', 10)
        self.release_sent = (None, 0.0)      # (value, time) last published on /motion/release
        self.create_timer(0.1, self.publish_release)
        self.explore_pub = self.create_publisher(Bool, '/explore/approved', LATCHED)
        self.explore_state_pub = self.create_publisher(String, '/explore/state', LATCHED)
        self._set_explore(self.explore, log=False)
        self.create_timer(float(g('status_period_s')), self.send_status)
        self.create_timer(2.0, self.explore_tick)

        self.ser = None
        self.not_radio = {}                  # port -> skip until (monotonic): answered, but not as the radio
        self.port_file = os.path.join(os.path.dirname(str(g('master_lock_file'))), 'radio_port')
        self.link = {'n': 0, 'gap': 0.0, 'last': 0.0, 'rssi': [], 'boots': 0, 'lost': 0}   # 30 s link report
        self.create_timer(30.0, self.link_report)
        self.cmd_q: queue.Queue = queue.Queue(maxsize=50)    # (time read, body) for the worker
        self.resetting = False
        self.stopping_nodes = False
        self.rx_thread = threading.Thread(target=self.radio_loop, daemon=True)
        self.rx_thread.start()
        self.cmd_thread = threading.Thread(target=self.command_loop, daemon=True)
        self.cmd_thread.start()

    # ---------------------------------------------------------- ROS inputs
    def on_gate(self, m):
        self.gate = m.data
        self._maybe_status()

    def on_safety(self, m):
        self.safety = m.data
        self._maybe_status()

    def on_mode(self, m):
        self.mode = 'A' if m.data.startswith('AUTO') else 'H' if m.data.startswith('HUMAN') else '?'

    def on_motors(self, m):
        self.motors, self.motors_t = bool(m.data), time.monotonic()
        self._maybe_status()

    def on_odom(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, math.degrees(yaw), m.twist.twist.linear.x)

    def on_alert(self, m):
        self.send_text('A', f'{(m.level or "I")[0]} {m.message or m.class_label}')

    def _locked(self):
        """The real motor lock (status L): gate not forwarding or base motors not enabled."""
        return not (self.gate == 'FORWARDING' and self.motors is True and time.monotonic() - self.motors_t <= 3.0)

    def _released(self) -> bool:
        """Hard state of the brakes: base motors enabled (fresh) and the operator's release held. During a safety
        stop _locked() is True but reverse / turns still reach the wheels, so the page must not say 'locked'."""
        return self.motors is True and time.monotonic() - self.motors_t <= 3.0 and self.release_ok()

    def _why_locked(self) -> str:
        if self.safety.startswith('STOP'):
            why = self.safety.split(':', 1)[1].strip() if ':' in self.safety else self.safety
            return ('safety stop (' + why + '). If Scout is on a stand or a table the camera sees no floor: '
                    'put it on the floor')
        if self.gate.startswith('STOPPED'):
            return 'the motion gate is stopped (' + self.gate + ')'
        if not self.release_ok():
            return 'the motors are not released (say "continue")'
        if self.motors is not True or self.gate == 'LOCKED':
            return 'the motors are not armed on the robot (ARM_MOTORS in /etc/default/scout-robot)'
        return 'unknown'

    # ---------------------------------------------------------- operator release
    def _load_master(self) -> bool:
        try:
            with open(str(self.g('master_lock_file'))) as f:
                return f.read().strip().lower() != 'off'
        except OSError:
            return True

    def set_master(self, on: bool):
        path = str(self.g('master_lock_file'))
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path + '.tmp', 'w') as f:
                f.write('on\n' if on else 'off\n')
            os.replace(path + '.tmp', path)
        except OSError as exc:
            self.get_logger().error(f'could not save the master lock to {path}: {exc}')
            if not on:
                self.send('K no master lock: could not save the setting on the robot')
                return
        self.master = on
        self.get_logger().warn(f'master lock {"ON" if on else "OFF"} (typed by the operator)')
        if on:
            self.set_release(False, 'master lock on')
            self.send('K ok master lock on')
            self.send_text('R', 'Master lock ON: the motors stay locked even after "yes" or "continue". '
                                'Type "master lock off" to undo.')
        else:
            self.released = False          # never moves at the moment of unlocking: a fresh yes/continue is needed
            self.send('K ok master lock off')
            self.send_text('R', 'Master lock OFF: "yes" / "continue" release the motors, STOP locks them.'
                           + (' Say "continue" to drive now.' if self.explore == 'Y' else ''))
        self.release_pub.publish(Bool(data=self.release_ok()))
        self.send_status()

    def release_ok(self) -> bool:
        return self.released and not self.master and time.monotonic() - self.op_seen <= float(self.g('operator_timeout_s'))

    def publish_release(self):
        now = time.monotonic()
        if self.released and now - self.op_seen > float(self.g('operator_timeout_s')):
            self.released = False
            self.drive_pub.publish(String(data='stop'))      # also end a manual drive command
            self.get_logger().warn(f'operator silent for {now - self.op_seen:.1f} s: motion release dropped (locked)')
            self.send_text('A', 'W Lost contact with the operator: motors locked. Say "continue" to go on.')
            if self.explore == 'Y':
                self._set_explore('N')
        ok = self.release_ok()
        if ok != self.release_sent[0] or now - self.release_sent[1] >= 0.5:   # at once on change, else 2 Hz
            self.release_sent = (ok, now)
            self.release_pub.publish(Bool(data=ok))

    def set_release(self, on: bool, why: str):
        if on != self.released:
            self.get_logger().warn(f'motion {"RELEASED" if on else "LOCKED"} by the operator ({why})')
        self.released = on
        self.release_pub.publish(Bool(data=self.release_ok()))

    # ---------------------------------------------------------- explore question + network
    def _ready_parts(self):
        missing = []
        if self.gate == 'UNKNOWN':
            missing.append('motion gate')
        if self.pose is None:
            missing.append('odometry')
        if self.g('explore_require_vlm') and self.count_publishers('/vlm/caption') == 0:
            missing.append('VLM')
        return missing

    def _set_explore(self, state: str, log: bool = True):
        self.explore = state
        self.explore_t = time.monotonic()
        self.explore_pub.publish(Bool(data=state == 'Y'))
        self.explore_state_pub.publish(String(data={'-': 'NOT_READY', 'W': 'WAITING_FOR_OPERATOR',
                                                    'Y': 'APPROVED', 'N': 'NOT_YET'}[state]))
        if log:
            self.get_logger().info(f'explore question: {state}')
        self._maybe_status()

    def _ask_explore(self):
        self.explore_t = time.monotonic()
        self.send('P Scout is ready. Start exploring the area now?')
        self.send_status()

    def explore_tick(self):
        now = time.monotonic()
        if self.explore == '-':
            missing = self._ready_parts()
            if missing:
                return
            self.get_logger().info('stack ready: asking the operator whether to start exploring')
            self._set_explore('W')
            self._ask_explore()
        elif self.explore == 'W' and now - self.explore_t >= float(self.g('explore_repeat_s')):
            self._ask_explore()
        elif self.explore == 'N' and float(self.g('explore_reask_s')) > 0 and \
                now - self.explore_t >= float(self.g('explore_reask_s')) and not self._ready_parts():
            self._set_explore('W')
            self._ask_explore()

    def on_explore_answer(self, arg: str):
        a = arg.strip().upper()[:1]
        if a == 'Y':
            self._set_explore('Y')
            self.set_release(True, 'start/continue')
            self.send('K ok explore')
            self.create_timer_once(1.5, self._report_release)
        elif a == 'N':
            self.set_release(False, 'not yet')
            self._set_explore('N')
            self.send('K ok not yet')
            self.send_text('R', 'OK, Scout will wait. Press "Start exploring" when you are ready.')
        elif a == '?':
            missing = self._ready_parts()
            if missing:
                self._set_explore('-')
                self.send_text('R', 'Scout is not ready yet: waiting for ' + ', '.join(missing) + '.')
            else:
                self._set_explore('W')
                self._ask_explore()

    def create_timer_once(self, sec, fn):
        holder = []

        def cb():
            holder[0].cancel()
            fn()
        holder.append(self.create_timer(sec, cb))

    def _report_release(self):
        if self.master:
            self.send_text('R', 'Exploring approved, but the MASTER LOCK is on, so the motors stay locked. '
                                'Type "master lock off" to allow driving.')
        elif self._locked():
            self.send_text('R', 'Exploring approved, but Scout cannot drive yet: ' + self._why_locked() + '.')
        else:
            self.send_text('R', 'Brakes off. ' + ('Scout is in autonomous mode, so it starts exploring now.'
                                if self.mode.startswith('A') else
                                'Switch to Autonomous mode to let Scout explore on its own, or say forward / back / '
                                'left / right.') + ' STOP or "stop" puts the brakes on.')
        self.send_status()

    def _maybe_status(self):
        if not hasattr(self, 'seq'):
            return
        key = (self._locked(), self._released(), self.master, self.gate, self.safety[:4], self.explore)
        if key != self.last_key:
            self.last_key = key
            self.send_status()

    def send_status(self):
        self.seq = (self.seq + 1) % 1000
        g = {'LOCKED': 'L', 'FORWARDING': 'F'}.get(self.gate, 'S' if self.gate.startswith('STOPPED') else '?')
        f = 'O' if self.safety == 'OK' else 'S' if self.safety.startswith('STOP') else '?'
        pos = ''
        if self.pose:
            x, y, yaw, v = self.pose
            pos = f' P{x:.2f},{y:.2f},{yaw:.0f} V{v:.2f}'
        self.send(f'S {self.seq} L{1 if self._locked() else 0} R{1 if self._released() else 0} G{g} F{f} M{self.mode} E{self.explore} B{1 if self.master else 0}{pos}',
                  front=True)

    # ---------------------------------------------------------- operator input
    def on_packet(self, body: str):
        """Reader thread: heartbeat and STOP at once, everything else to the worker with its arrival time."""
        pin = str(self.g('pin') or '')
        if pin:
            if not body.startswith(pin + ' '):
                self.get_logger().warn('radio packet without the right PIN ignored')
                return
            body = body[len(pin) + 1:]
        cmd = body.partition(' ')[0]
        now = time.monotonic()
        L = self.link
        if L['last']:
            L['gap'] = max(L['gap'], now - L['last'])
        L['n'] += 1
        L['last'] = now
        self.op_seen = now
        if cmd == 'H':
            return
        if cmd == 'X':
            self.run_command(body)
            return
        try:
            self.cmd_q.put_nowait((now, body))
        except queue.Full:
            self.get_logger().warn(f'radio command dropped (robot busy, queue full): {body[:40]!r}')

    def link_report(self):
        """Every 30 s: operator packets heard, longest silence, robot-side signal, ESP32 restarts."""
        L, now = self.link, time.monotonic()
        silence = max(L['gap'], now - L['last']) if L['last'] else 0.0
        r = L['rssi']
        sig = f'rssi {min(r)}..{max(r)} dBm (avg {sum(r) / len(r):.0f})' if r else 'rssi -'
        if L['n'] or L['boots'] or L['lost']:
            self.get_logger().info(f'link 30s: {L["n"]} operator packets, longest silence {silence:.1f} s, {sig}'
                                   + (f', ESP32 restarted {L["boots"]}x' if L['boots'] else '')
                                   + (f', bridge reported link lost {L["lost"]}x' if L['lost'] else ''))
        self.link.update(n=0, gap=0.0, rssi=[], boots=0, lost=0)

    def command_loop(self):
        """Worker thread: run commands in order; one that waited too long is dropped (never replayed late)."""
        while rclpy.ok():
            try:
                t, body = self.cmd_q.get(timeout=0.5)
            except queue.Empty:
                continue
            age = time.monotonic() - t
            if age > float(self.g('max_cmd_age_s')):
                self.get_logger().warn(f'radio command ignored: it waited {age:.1f} s (robot busy): {body[:40]!r}')
                self.send(f'K no "{body[:30]}" arrived too late ({age:.0f} s) and was ignored: send it again')
                continue
            try:
                self.run_command(body)
            except Exception as exc:  # noqa: BLE001  (one bad command must not stop the worker)
                self.get_logger().error(f'radio command {body[:40]!r} failed: {exc}')

    def run_command(self, body: str):
        cmd, _, arg = body.partition(' ')
        if cmd == 'X':
            self.set_release(False, 'STOP')          # first: STOP always wins
            self.drive_pub.publish(String(data='stop'))
            self.query_pub.publish(String(data='stop'))
            self.send('K ok stop')
            if self.explore == 'Y':
                self._set_explore('N')          # STOP also withdraws the explore approval
        elif cmd == 'E':
            self.on_explore_answer(arg)
        elif cmd == 'M':
            m = arg.strip().upper()[:1]
            if m not in ('H', 'A'):
                return
            if m == 'H':
                self.on_packet_text('switch to human monitoring mode')
            else:
                self.to_autonomous()

        elif cmd == 'Z':
            if arg.strip().upper() == 'RESET':
                self.reset_map()
        elif cmd == 'V':
            self.drive({'F': 'forward', 'B': 'back', 'L': 'left', 'R': 'right'}.get(arg.strip().upper()[:1], 'stop'))
        elif cmd == 'W':
            if arg.strip().upper() == 'CLEAR':
                self.memory_clear_pub.publish(Empty())
                self.get_logger().warn('operator cleared the object memory')
                self.send('K ok memory cleared')
        elif cmd == 'L':
            a = arg.strip().upper()
            if a in ('ON', 'OFF'):
                self.set_master(a == 'ON')
        elif cmd == 'D':
            self.trigger_pub.publish(Empty())
            self.send('K ok describe')
        elif cmd == '?':
            self.send_status()
        elif cmd == 'Q':
            self.on_packet_text(arg)
        elif cmd == 'O':
            if arg.strip().upper() == 'NODES':
                self.stop_nodes()

    def drive(self, d: str):
        if d == 'stop':
            self.drive_pub.publish(String(data='stop'))
            self.send('K ok drive stop')
            return
        if self.master:
            self.send('K no the master lock is on: type "master lock off" first')
            return
        if self.mode == 'A':
            # the operator takes over: human mode stops the explorer and the decision engine's goals
            self.query_pub.publish(String(data='switch to human monitoring mode'))
            self.send_text('R', 'Switched to Human monitoring: you are driving now.')
        self.set_release(True, 'drive ' + d)
        self.drive_pub.publish(String(data=d))
        self.send(f'K ok drive {d}')
        if self.safety.startswith('STOP'):
            self.send_text('R', f'Driving {d} is set, but Scout cannot move yet: ' + self._why_locked() + '.')

    def to_autonomous(self):
        # never refused. Autonomous means "drive on your own": it also takes the brakes off (and approves
        # exploring) unless the master lock is on. STOP / "not yet" / a lost link put them back on.
        self.query_pub.publish(String(data='switch to autonomous mode'))
        self.send('K ok mode')
        if self.master:
            self.get_logger().info('radio: mode -> autonomous (master lock ON: brakes stay on)')
            self.send_text('R', 'Autonomous mode, but the master lock is on, so Scout stays still. '
                                'Type "master lock off" to let it drive.')
            return
        self.get_logger().info('radio: mode -> autonomous, brakes off')
        self.mode = 'A'
        self._set_explore('Y')
        self.set_release(True, 'autonomous mode')
        self.create_timer_once(2.0, self._report_release)

    def stop_nodes(self):
        """STOP, then stop the whole stack in the background (stack.sh down waits for rtabmap to save)."""
        self.run_command('X')                       # motors locked first, whatever happens next
        if self.stopping_nodes:
            self.send('K ok nodes stopping')
            return
        self.stopping_nodes = True
        self.send('K ok nodes stopping')
        self.send_text('R', 'Stopping all nodes safely (the map is saved first, up to a minute).')
        threading.Thread(target=self._stop_nodes_bg, daemon=True).start()

    def _stop_nodes_bg(self):
        try:
            r = subprocess.run(['bash', str(self.g('stack_script')), 'down'], capture_output=True, text=True,
                               timeout=180)
            last = (r.stdout.strip().splitlines() or [''])[-1]
            self.get_logger().warn(f'operator stopped all nodes: rc={r.returncode} {last}')
            if r.returncode == 2:
                self.send('K no nodes: Scout is still starting (map loading); press STOP again once it is up')
            elif last == 'all stopped':
                self.send('K ok nodes stopped')
            else:
                self.send(f'K no nodes: {last[:120] or "stack.sh down failed"}')
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'stopping the nodes failed: {exc}')
            self.send(f'K no nodes: {str(exc)[:120]}')
        finally:
            self.stopping_nodes = False

    def reset_map(self):
        now = time.monotonic()
        if now - self.last_reset < 10.0:
            self.send('K no map reset already asked less than 10 s ago')
            return
        if not self.reset_cli.service_is_ready():
            self.send('K no map reset: RTAB-Map is not running')
            return
        if self.resetting:
            self.send('K no map reset: one is still running (copying the old map)')
            return
        self.last_reset = now
        self.resetting = True
        self.send('K ok map reset started')
        self.send_text('R', 'Resetting the map: saving a copy of the old map first (up to a minute for a big map).')
        threading.Thread(target=self._reset_map_bg, daemon=True).start()

    def _reset_map_bg(self):
        """Background: the backup of a big rtabmap.db takes ~1 min and must not hold up the radio."""
        try:
            self._reset_map_work()
        finally:
            self.resetting = False
            self.last_reset = time.monotonic()      # the 10 s guard counts from the end of the reset

    def _reset_map_work(self):
        db = str(self.g('rtabmap_db'))
        backup = ''
        if os.path.isfile(db):
            backup = f'{db}.pre_reset_{time.strftime("%Y%m%d_%H%M%S")}'
            try:
                import shutil
                shutil.copy2(db, backup)
            except OSError as exc:
                self.get_logger().error(f'map reset refused: could not back up {db}: {exc}')
                self.send('K no map reset: could not back up the old map')
                return
        self.get_logger().warn(f'operator reset the map (old database copied to {backup or "nothing: no file"})')
        self.reset_cli.call_async(EmptySrv.Request())
        self.map_reset_pub.publish(Empty())         # web_console + frontier_explorer drop the old map now
        self.memory_clear_pub.publish(Empty())      # remembered object positions belong to the old map
        self.send('K ok map reset')
        self.send_text('R', 'Map reset: Scout starts a new, empty map and forgets the objects it had seen.'
                       + (' The old map file was kept on the robot.' if backup else ''))

    def on_packet_text(self, arg: str):
        if True:
            text = clean_text(arg)
            if not text:
                return
            d = drive_word(text)
            if d:
                self.drive(d)
                return
            if re.search(r'\b(switch|change|go|set|put)\b.*\bauto(nomous)?\b|^auto(nomous)?( mode)?$', text, re.I):
                self.to_autonomous()          # same as the Autonomous button: allowed when the master lock is off
                return
            if re.match(r'^(please )?(start |begin )?explor(e|ing)( the area| now)?$|^yes,? (start )?explor', text, re.I):
                self.on_explore_answer('Y')   # same as the "Start exploring" button
                return
            if re.search(r'master\s*-?\s*lock', text, re.I):
                self.send('K no the master lock can only be changed by typing "master lock on/off" on the website')
                return
            if text.lower().startswith(('stop', 'halt', 'freeze', 'abort')):
                self.set_release(False, 'stop said')
                self.drive_pub.publish(String(data='stop'))
                if self.explore == 'Y':
                    self._set_explore('N')
            kind, moves = self.guard.classify(text)
            if moves and kind == 'NAVIGATE' and self.guard.allow_motion:
                # 5 Dec 2026: "go to the chair" also in HUMAN mode. Like the drive pad, a go-to releases the motors
                # itself (master lock off only); query_node then sends it as an operator goal. The gate, the
                # safety stops and STOP still apply. Questions never needed this: they are not motion.
                if self.master:
                    self.send('K no the master lock is on: type "master lock off" first')
                    return
                self.set_release(True, f'go to: {text[:40]}')
                self.query_pub.publish(String(data=text))
                self.get_logger().info(f'radio command -> /user_query: {text!r} ({kind}, motors released)')
                self.send(f'K ok {kind.lower()}')
                if self.safety.startswith('STOP'):
                    self.send_text('R', 'Going there as soon as the safety stop clears: ' + self._why_locked() + '.')
                return
            if moves:
                reasons = self.guard.lock_reasons(self.gate, self.motors, time.monotonic() - self.motors_t)
                if reasons:
                    self.get_logger().warn(f'radio: refused motion command {text!r}: {"; ".join(reasons)}')
                    self.send('K no locked: ' + reasons[0])
                    return
            self.query_pub.publish(String(data=text))
            self.get_logger().info(f'radio command -> /user_query: {text!r} ({kind})')
            self.send(f'K ok {kind.lower()}')

    # ---------------------------------------------------------- radio
    def send_text(self, kind: str, text: str):
        """Long text -> first line '<kind> ...' then '+ ...' continuation lines (max 4 packets)."""
        for i, part in enumerate(split_text(text, int(self.g('max_line')) - 5, max_parts=4)):
            self.send(('+ ' if i else kind + ' ') + part)

    def send(self, body: str, front: bool = False):
        line = frame(body, int(self.g('max_line')))
        with self.out_lock:
            (self.out.appendleft if front else self.out.append)(line)

    def _write(self, line: str):
        if self.g('mode') == 'rylr':
            self.ser.write(rylr_send(int(self.g('rylr_address')), line))
        else:
            self.ser.write(line.encode('ascii') + b'\n')

    def _pick_ports(self):
        """Candidate radio ports. 'auto': every USB serial device (never /dev/ttyTHS*), the one that answered
        last time first. Other USB ESP32s may be plugged in (e.g. the motor board for power), so each auto
        candidate must answer the bridge's #STATUS before it is used (see radio_loop)."""
        port = str(self.g('port'))
        if port != 'auto':
            cands = [port]
        else:
            byid = sorted(glob.glob('/dev/serial/by-id/*'))
            seen = {os.path.realpath(c) for c in byid}
            cands = byid + [c for c in sorted(glob.glob('/dev/ttyUSB*')) + sorted(glob.glob('/dev/ttyACM*'))
                            if os.path.realpath(c) not in seen]
            try:
                with open(self.port_file) as fh:
                    last = fh.read().strip()
                if last in cands:
                    cands.remove(last)
                    cands.insert(0, last)
            except OSError:
                pass
        out = [c for c in cands if c and not os.path.basename(os.path.realpath(c)).startswith('ttyTHS')]
        if not out:
            raise RuntimeError('no USB radio found' if not cands else f'{cands[0]} is the motor UART, refusing')
        return out

    def _is_bridge(self, ser) -> bool:
        """True if the device on ser answers like the ESP-NOW bridge firmware (#READY / #STATUS / #PAIRED)."""
        ser.reset_input_buffer()
        ser.write(b'#STATUS\n')
        end, buf = time.monotonic() + 3.0, b''
        while time.monotonic() < end:
            buf += ser.read(256)
            if re.search(rb'#(STATUS|READY|PAIRED|UNPAIRED|LINK)', buf):
                return True
        return False

    def _bridge_notice(self, raw: str):
        raw = raw.strip()
        if raw.startswith('#RSSI'):
            self.radio_state['rssi'] = raw[5:].strip()
            try:
                self.link['rssi'].append(int(raw[5:].strip()))
            except ValueError:
                pass
            return
        if raw.startswith('#READY'):
            self.link['boots'] += 1          # the robot's ESP32 restarted (brownout?) or the port was reopened
        if raw.startswith('#LINK lost'):
            self.link['lost'] += 1
        if raw.startswith(('#LINK', '#PAIRED', '#READY', '#UNPAIRED', '#ERR')):
            self.get_logger().info(f'radio: {raw[1:]}')

    def _parse_rx(self, raw: str):
        if raw.startswith('#'):
            self._bridge_notice(raw)
            return None
        if self.g('mode') == 'rylr':
            raw, _rssi = rylr_parse(raw)
            if raw is None:
                return None
        body = unframe(raw)
        if body is None and raw.strip():
            self.get_logger().warn(f'radio: bad line dropped (checksum/format): {raw.strip()[:60]!r}',
                                   throttle_duration_sec=5.0)
        elif body is not None and not re.fullmatch(r'(\S+ )?H', body.strip()):   # heartbeats (0.4 s) not logged
            self.get_logger().info(f'radio rx: {body[:40]!r}', throttle_duration_sec=2.0)
        return body

    def radio_loop(self):
        import serial  # pyserial
        buf = b''
        last_tx = 0.0
        while rclpy.ok():
            if self.ser is None:
                try:
                    auto = str(self.g('port')) == 'auto' and self.g('mode') == 'espnow'
                    for port in self._pick_ports():
                        if auto and time.monotonic() < self.not_radio.get(port, 0.0):
                            continue
                        ser = None
                        try:
                            ser = serial.Serial()
                            ser.port, ser.baudrate, ser.timeout = port, int(self.g('baud')), 0.1
                            ser.dtr = ser.rts = False      # do not pull EN / IO0: a probed board keeps running
                            ser.open()
                            if self.g('mode') == 'espnow':
                                time.sleep(1.5)            # some boards still reset on open: let them boot
                                if auto and not self._is_bridge(ser):
                                    # another board (e.g. the motor ESP32 on USB for power): leave it alone
                                    self.not_radio[port] = time.monotonic() + 600.0
                                    raise RuntimeError('no #STATUS answer, skipped for 10 min')
                        except Exception as exc:  # noqa: BLE001  (busy / vanished / not the radio): next port
                            if ser is not None and ser.is_open:
                                ser.close()
                            self.get_logger().warn(f'{port} not used as the radio ({exc})', throttle_duration_sec=30.0)
                            continue
                        self.ser = ser
                        self.get_logger().info(f'radio open on {port} ({self.g("mode")}, {self.g("baud")} baud)')
                        try:
                            with open(self.port_file, 'w') as fh:
                                fh.write(port + '\n')
                        except OSError:
                            pass
                        break
                    if self.ser is None:
                        raise RuntimeError('no USB serial device answered as the radio bridge')
                except Exception as exc:
                    self.get_logger().warn(f'radio not available ({exc}); retrying', throttle_duration_sec=30.0)
                    time.sleep(5.0)
                    continue
            try:
                buf += self.ser.read(256)
                while b'\n' in buf:
                    line, buf = buf.split(b'\n', 1)
                    body = self._parse_rx(line.decode('ascii', 'replace'))
                    if body:
                        self.on_packet(body)
                if len(buf) > 1024:
                    buf = b''
                now = time.monotonic()
                if now - last_tx >= float(self.g('min_gap_s')):
                    with self.out_lock:
                        line = self.out.popleft() if self.out else None
                    if line:
                        self._write(line)
                        last_tx = now
            except Exception as exc:
                self.get_logger().warn(f'radio error: {exc}; reopening')
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None
                time.sleep(2.0)


def main(args=None):
    rclpy.init(args=args)
    node = RadioLink()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
