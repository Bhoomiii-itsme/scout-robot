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
    S <seq> L<0|1> G<L|F|S|?> F<O|S|?> M<A|H|?> P<x>,<y>,<yaw_deg> V<v>     status (every status_period_s,
                                                                          and at once when lock/safety changes)
    C <caption>       new VLM caption           R <reply>      query_node reply (/user_response)
    A <I|W|C> <text>  alert                     K <ok|no> <reason>   command acknowledged / refused
    + <more text>     continuation of the previous C/R/A line when the text did not fit in one packet
  operator -> robot  (prefixed by the PIN when pin is set:  "<pin> Q go to the door*XX")
    Q <text>   operator text -> /user_query (same motion rule as the web page)
    X          stop (always allowed)
    D          ask the VLM for a caption now (/vlm/trigger)
    ?          send a status line now

MOTION RULE: identical to the web console (scout_web.command_filter.MotionGuard). This node never
publishes /cmd_vel or action goals; motion text is refused while either lock is on.
"""
from __future__ import annotations

import math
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

from scout_web.command_filter import MotionGuard, clean_text
import glob
import os

from scout_web.radio_proto import frame, rylr_parse, rylr_send, split_text, unframe

try:
    from custom_msgs.msg import Alert as AlertMsg
except Exception:  # pragma: no cover
    AlertMsg = None

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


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

        self.create_subscription(String, '/vlm/caption', lambda m: self.send_text('C', m.data), 10)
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
        self.create_timer(float(g('status_period_s')), self.send_status)

        self.ser = None
        self.rx_thread = threading.Thread(target=self.radio_loop, daemon=True)
        self.rx_thread.start()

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
        return bool(self.guard.lock_reasons(self.gate, self.motors, time.monotonic() - self.motors_t))

    def _maybe_status(self):
        key = (self._locked(), self.gate, self.safety[:4])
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
        self.send(f'S {self.seq} L{1 if self._locked() else 0} G{g} F{f} M{self.mode}{pos}', front=True)

    # ---------------------------------------------------------- operator input
    def on_packet(self, body: str):
        pin = str(self.g('pin') or '')
        if pin:
            if not body.startswith(pin + ' '):
                self.get_logger().warn('radio packet without the right PIN ignored')
                return
            body = body[len(pin) + 1:]
        cmd, _, arg = body.partition(' ')
        if cmd == 'X':
            self.query_pub.publish(String(data='stop'))
            self.send('K ok stop')
        elif cmd == 'D':
            self.trigger_pub.publish(Empty())
            self.send('K ok describe')
        elif cmd == '?':
            self.send_status()
        elif cmd == 'Q':
            text = clean_text(arg)
            if not text:
                return
            kind, moves = self.guard.classify(text)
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

    def _pick_port(self):
        port = str(self.g('port'))
        if port == 'auto':
            cands = sorted(glob.glob('/dev/serial/by-id/*')) + sorted(glob.glob('/dev/ttyUSB*')) + sorted(glob.glob('/dev/ttyACM*'))
            pref = [c for c in cands if any(k in c for k in ('CP210', 'CH34', 'CH9102', 'Espressif', 'USB_JTAG', 'Silicon_Labs', '1a86'))]
            port = (pref or cands or [''])[0]
        real = os.path.realpath(port) if port else ''
        if not port or os.path.basename(real).startswith('ttyTHS'):
            raise RuntimeError('no USB radio found' if not port else f'{port} is the motor UART, refusing')
        return port

    def _bridge_notice(self, raw: str):
        raw = raw.strip()
        if raw.startswith('#RSSI'):
            self.radio_state['rssi'] = raw[5:].strip()
        elif raw.startswith(('#LINK', '#PAIRED', '#READY', '#UNPAIRED', '#ERR')):
            self.get_logger().info(f'radio: {raw[1:]}')

    def _parse_rx(self, raw: str):
        if raw.startswith('#'):
            self._bridge_notice(raw)
            return None
        if self.g('mode') == 'rylr':
            raw, _rssi = rylr_parse(raw)
            if raw is None:
                return None
        return unframe(raw)

    def radio_loop(self):
        import serial  # pyserial
        buf = b''
        last_tx = 0.0
        while rclpy.ok():
            if self.ser is None:
                try:
                    port = self._pick_port()
                    self.ser = serial.Serial(port, int(self.g('baud')), timeout=0.1)
                    self.get_logger().info(f'radio open on {port} ({self.g("mode")}, {self.g("baud")} baud)')
                    if self.g('mode') == 'espnow':
                        time.sleep(1.5)            # opening the port resets most ESP32 boards
                        self.ser.reset_input_buffer()
                        self.ser.write(b'#STATUS\n')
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
