#!/usr/bin/env python3
"""LoRa text link: commands, VLM captions, replies, alerts and a tiny status line over a serial LoRa radio.

LoRa carries a few hundred bytes per second at best, so ONLY short text goes over it: no map, no images.
The map/website stays on the robot's Wi-Fi hotspot; this link is the long-range / backup channel.

Radio: any LoRa module that behaves as a transparent UART (bytes in on one side come out on the
other), e.g. EBYTE E22/E220/E32 in transparent mode, or a USB LoRa stick in the same mode. Set
`mode:=rylr` for REYAX RYLR89x/RYLR998 modules (AT+SEND framing).

Wire format: one ASCII line per packet, at most max_line bytes, ending in *XX (XOR checksum of
everything before the '*', two hex digits) so corrupted packets are dropped.

  robot -> operator
    S <seq> L<0|1> G<L|F|S|?> F<O|S|?> M<A|H|?> P<x>,<y>,<yaw_deg> V<v>     status (every status_period_s,
                                                                          and at once when lock/safety changes)
    C <caption>       new VLM caption           R <reply>      query_node reply (/user_response)
    A <I|W|C> <text>  alert                     K <ok|no> <reason>   command acknowledged / refused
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
from scout_web.lora_proto import frame, rylr_parse, rylr_send, unframe

try:
    from custom_msgs.msg import Alert as AlertMsg
except Exception:  # pragma: no cover
    AlertMsg = None

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


class LoraLink(Node):
    def __init__(self) -> None:
        super().__init__('lora_link')
        ro = ParameterDescriptor(read_only=True)
        p = self.declare_parameter
        p('port', '/dev/ttyUSB0', ro)
        p('baud', 9600, ro)
        p('mode', 'transparent', ro)          # transparent | rylr
        p('rylr_address', 0, ro)              # destination address for AT+SEND (rylr mode)
        p('max_line', 200, ro)                # bytes per packet, incl. checksum
        p('min_gap_s', 1.0, ro)               # airtime: at most one packet per gap
        p('status_period_s', 15.0, ro)
        p('pin', '', ro)
        p('allow_motion_commands', False,
          ParameterDescriptor(read_only=True, description='false = LoRa can never send a motion command'))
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

        self.create_subscription(String, '/vlm/caption', lambda m: self.send('C ' + m.data), 10)
        self.create_subscription(String, '/user_response', lambda m: self.send('R ' + m.data), 10)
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
        self.send(f'A {(m.level or "I")[0]} {m.message or m.class_label}')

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
                self.get_logger().warn('LoRa packet without the right PIN ignored')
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
                    self.get_logger().warn(f'LoRa: refused motion command {text!r}: {"; ".join(reasons)}')
                    self.send('K no locked: ' + reasons[0])
                    return
            self.query_pub.publish(String(data=text))
            self.get_logger().info(f'LoRa command -> /user_query: {text!r} ({kind})')
            self.send(f'K ok {kind.lower()}')

    # ---------------------------------------------------------- radio
    def send(self, body: str, front: bool = False):
        line = frame(body, int(self.g('max_line')))
        with self.out_lock:
            (self.out.appendleft if front else self.out.append)(line)

    def _write(self, line: str):
        if self.g('mode') == 'rylr':
            self.ser.write(rylr_send(int(self.g('rylr_address')), line))
        else:
            self.ser.write(line.encode('ascii') + b'\n')

    def _parse_rx(self, raw: str):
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
                    self.ser = serial.Serial(self.g('port'), int(self.g('baud')), timeout=0.1)
                    self.get_logger().info(f'LoRa radio open on {self.g("port")} ({self.g("mode")})')
                except Exception as exc:
                    self.get_logger().warn(f'LoRa radio not available ({exc}); retrying', throttle_duration_sec=30.0)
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
                self.get_logger().warn(f'LoRa radio error: {exc}; reopening')
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None
                time.sleep(2.0)


def main(args=None):
    rclpy.init(args=args)
    node = LoraLink()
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
