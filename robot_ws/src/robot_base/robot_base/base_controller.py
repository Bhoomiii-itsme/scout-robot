#!/usr/bin/env python3
"""Base controller: UART bridge to the ESP32 + wheel odometry.

- Left-FRONT encoder is dead: the ESP32 only reports LR, RF, RR ticks.
  Left side distance = LR only; right side distance = mean(RF, RR).
- Wheel odometry is published on /wheel/odom (child frame base_footprint).
  It only publishes the odom->base_footprint TF when publish_tf:=true
  (use that only when NO EKF is running; otherwise the EKF owns that TF).
- Velocity commands are sent as m/s per side: v,<left>,<right>*XX
- dt comes from the ESP32 timestamp, not from arrival time.
- MOTOR LOCK: motors_enabled (default FALSE, read-only; set only at startup).
  While false, every command sent to the ESP32 is forced to v,0.000,0.000.
  Encoders are still read and /wheel/odom is still published.
  To unlock you must restart the node with motors_enabled:=true.
- OPERATOR RELEASE (require_release:=true): motors_enabled:=true only ARMS the wheels; they
  turn only while /motion/release is True and fresh (radio_link: yes to "Start exploring" /
  "Continue" = True, STOP = False, silent for release_timeout = locked).
- CLIFF SENSORS (5 Dec 2026): firmware scout_base sends c,<flags>*XX at 10 Hz (bit0 left cliff, bit1 right
  cliff, bit2 left fitted, bit3 right fitted). Published on base_controller/cliff (String, on change and
  every 1 s): "none fitted" | "ok" | "cliff left" | "cliff right" | "cliff both". The ESP32 itself already
  blocks forward motion at a cliff; the safety monitor turns it into a STOP so Nav2 / the explorer react.
  Older firmware sends no c lines: nothing is published.
"""
import math
import time

import rclpy
import serial
from geometry_msgs.msg import Quaternion, Twist, TransformStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from std_msgs.msg import Bool, String
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster


def xor_checksum(data: bytes) -> int:
    cs = 0
    for b in data:
        cs ^= b
    return cs


def yaw_to_quaternion(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q



def cliff_text(flags: int) -> str:
    """c,<flags> from the scout_base firmware -> the base_controller/cliff text."""
    fitted_l, fitted_r = bool(flags & 4), bool(flags & 8)
    if not (fitted_l or fitted_r):
        return 'none fitted'
    left, right = bool(flags & 1), bool(flags & 2)
    if left and right:
        return 'cliff both'
    if left or right:
        return 'cliff left' if left else 'cliff right'
    return 'ok'

class BaseController(Node):
    def __init__(self):
        super().__init__('base_controller')

        self.declare_parameter('wheel_diameter', 0.083)
        # Effective track width for skid-steer. 0.205 is the GEOMETRIC value; slip makes the
        # effective one larger. TODO: VERIFY - calibrate with a 360 deg spin test.
        self.declare_parameter('track_width', 0.32)
        self.declare_parameter('ticks_per_rev', 1163.0)  # measured, for the firmware's 2x decoding
        self.declare_parameter('serial_port', '/dev/ttyTHS0')  # TODO: VERIFY (loopback test)
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('max_speed', 0.25)          # m/s per side, matches firmware MAX_SPEED_MPS
        self.declare_parameter('cmd_timeout', 0.4)         # s: stop re-sending a stale cmd_vel
        self.declare_parameter('publish_tf', False)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('cmd_vel_topic', 'cmd_vel')
        # UART drain period. 0.02 s (50 Hz) matches the ESP32's ~45-50 encoder lines/s; the old 0.01 s
        # poll woke the Python executor 100 times a second, mostly to find the buffer empty.
        self.declare_parameter('serial_poll_s', 0.02)
        # Wheel angles only animate the wheels (robot_state_publisher -> 4 transforms on /tf). At the encoder
        # rate that was 16 of the 55 /tf messages a second, and every Python TF listener (8 nodes, ~15% of a
        # core each) pays for every one. 1 Hz keeps the wheel frames in the tree; nothing navigates by them.
        self.declare_parameter('joint_states_hz', 1.0)
        self.joint_period = 1.0 / max(float(self.get_parameter('joint_states_hz').value), 0.01)
        self.last_joint_pub = 0.0
        # SAFETY: read-only, so `ros2 param set` cannot unlock the wheels at runtime.
        self.declare_parameter(
            'motors_enabled', False,
            ParameterDescriptor(read_only=True,
                                description='false = always send v,0,0 to the ESP32'))
        self.armed = bool(self.get_parameter('motors_enabled').value)
        ro = ParameterDescriptor(read_only=True)
        self.declare_parameter('require_release', False, ro)
        self.declare_parameter('release_topic', '/motion/release', ro)
        self.declare_parameter('release_timeout', 1.5, ro)
        self.require_release = bool(self.get_parameter('require_release').value)
        self.release_timeout = float(self.get_parameter('release_timeout').value)
        self.release = (False, None)
        self.was_enabled = False
        self.locked_cmds_ignored = 0

        self.wheel_diameter = self.get_parameter('wheel_diameter').value
        self.track = self.get_parameter('track_width').value
        self.ticks_per_rev = self.get_parameter('ticks_per_rev').value
        self.port = self.get_parameter('serial_port').value
        self.baud = self.get_parameter('baud_rate').value
        self.max_speed = self.get_parameter('max_speed').value
        self.cmd_timeout = self.get_parameter('cmd_timeout').value
        self.publish_tf = self.get_parameter('publish_tf').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value

        self.m_per_tick = math.pi * self.wheel_diameter / self.ticks_per_rev

        self.x = self.y = self.theta = 0.0
        self.have_prev = False
        self.prev_us = 0
        self.prev_lr = self.prev_rf = self.prev_rr = 0
        self.left_ticks_total = 0.0
        self.right_ticks_total = 0.0

        self.ser = None
        self.rxbuf = bytearray()
        self.bad_packets = 0

        self.cmd_left = 0.0
        self.cmd_right = 0.0
        self.last_cmd_time = 0.0
        self.zero_sent = True

        self.odom_pub = self.create_publisher(Odometry, 'wheel/odom', 20)
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None
        self.create_subscription(
            Twist, self.get_parameter('cmd_vel_topic').value, self.cmd_vel_cb, 10)
        # latched-style status so other nodes / check scripts can see the lock state
        self.lock_pub = self.create_publisher(Bool, 'base_controller/motors_enabled', 1)
        self.cliff_pub = self.create_publisher(String, 'base_controller/cliff', 10)
        self.cliff_text, self.cliff_sent = None, 0.0
        if self.require_release:
            self.create_subscription(Bool, self.get_parameter('release_topic').value, self.on_release, 10)

        self.create_timer(float(self.get_parameter('serial_poll_s').value), self.read_serial)  # UART drain
        self.create_timer(0.1, self.resend_cmd)      # 10 Hz command refresh
        self.create_timer(2.0, self.try_connect)     # non-blocking (re)connect
        self.create_timer(1.0, self.publish_lock_state)

        self.get_logger().info(
            f'base_controller: port={self.port} m_per_tick={self.m_per_tick:.3e} '
            f'track={self.track} publish_tf={self.publish_tf} (left side from LR encoder only)')
        if self.armed and self.require_release:
            self.get_logger().warn('MOTORS ARMED: the wheels turn only while the operator has released '
                                   'motion (/motion/release); STOP locks them again')
        elif self.armed:
            self.get_logger().warn('MOTORS ENABLED: /cmd_vel WILL move the wheels')
        else:
            self.get_logger().warn(
                'MOTOR LOCK ON (motors_enabled=false): only v,0.000,0.000 is sent; '
                'encoders and /wheel/odom keep working')

    @property
    def motors_enabled(self):
        if not self.armed:
            return False
        if not self.require_release:
            return True
        val, ts = self.release
        return bool(val) and ts is not None and time.monotonic() - ts <= self.release_timeout

    def on_release(self, msg):
        self.release = (bool(msg.data), time.monotonic())
        self._check_release()

    def _check_release(self):
        en = self.motors_enabled
        if en != self.was_enabled:
            self.was_enabled = en
            self.get_logger().warn('operator RELEASED the motors' if en else 'MOTORS LOCKED (operator stop or release lost)')
            if not en:
                self.send_cmd(0.0, 0.0)
            self.lock_pub.publish(Bool(data=en))

    def publish_lock_state(self):
        self.lock_pub.publish(Bool(data=self.motors_enabled))

    # ---------------- serial ----------------
    def try_connect(self):
        if self.ser is not None:
            return
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0)
            self.rxbuf.clear()
            self.have_prev = False
            self.get_logger().info(f'Connected to {self.port}')
        except (serial.SerialException, OSError) as e:
            self.get_logger().warn(f'Cannot open {self.port}: {e}')

    def drop_serial(self, why):
        self.get_logger().error(why)
        try:
            if self.ser:
                self.ser.close()
        finally:
            self.ser = None

    def send_cmd(self, left, right):
        if self.ser is None:
            return
        if not self.motors_enabled:          # MOTOR LOCK: the only place bytes reach the ESP32
            left = right = 0.0
        payload = f'v,{left:.3f},{right:.3f}'.encode('ascii')
        line = payload + f'*{xor_checksum(payload):02X}\n'.encode('ascii')
        try:
            self.ser.write(line)
        except (serial.SerialException, OSError):
            self.drop_serial('Serial write failed')

    def read_serial(self):
        if self.ser is None:
            return
        try:
            n = self.ser.in_waiting
            if n:
                self.rxbuf += self.ser.read(n)
        except (serial.SerialException, OSError):
            self.drop_serial('Serial read failed')
            return
        if len(self.rxbuf) > 4096:
            self.rxbuf.clear()
        while b'\n' in self.rxbuf:
            raw, _, rest = self.rxbuf.partition(b'\n')
            self.rxbuf = bytearray(rest)
            self.parse_line(bytes(raw).strip())

    def parse_line(self, raw: bytes):
        if b'*' not in raw:
            return
        payload, _, cs = raw.rpartition(b'*')
        try:
            if int(cs, 16) != xor_checksum(payload):
                self.bad_packets += 1
                return
            parts = payload.decode('ascii').split(',')
            if parts[0] == 'c' and len(parts) == 2:
                self.on_cliff(int(parts[1]))
                return
            if parts[0] != 'e' or len(parts) != 5:
                return
            us, lr, rf, rr = (int(p) for p in parts[1:])
        except ValueError:
            self.bad_packets += 1
            return
        self.process_ticks(us, lr, rf, rr)

    def on_cliff(self, flags: int):
        text = cliff_text(flags)
        now = time.monotonic()
        if text != self.cliff_text or now - self.cliff_sent >= 1.0:
            if text != self.cliff_text and text.startswith('cliff'):
                self.get_logger().warn(f'CLIFF SENSOR: {text} (the ESP32 blocks forward motion)')
            self.cliff_text, self.cliff_sent = text, now
            self.cliff_pub.publish(String(data=text))

    # ---------------- commands ----------------
    def cmd_vel_cb(self, msg: Twist):
        v, w = msg.linear.x, msg.angular.z
        if not self.motors_enabled and (v != 0.0 or w != 0.0):
            self.locked_cmds_ignored += 1
            self.get_logger().warn(
                f'MOTOR LOCK: ignoring cmd_vel v={v:.3f} w={w:.3f} '
                f'({self.locked_cmds_ignored} ignored so far)',
                throttle_duration_sec=2.0)
        left = v - w * self.track / 2.0
        right = v + w * self.track / 2.0
        m = max(abs(left), abs(right))
        if m > self.max_speed:               # scale both to keep the commanded curvature
            left *= self.max_speed / m
            right *= self.max_speed / m
        self.cmd_left, self.cmd_right = left, right
        self.last_cmd_time = time.monotonic()
        self.zero_sent = False
        self.send_cmd(left, right)

    def resend_cmd(self):
        if self.require_release:
            self._check_release()
        age = time.monotonic() - self.last_cmd_time
        if age < self.cmd_timeout:
            self.send_cmd(self.cmd_left, self.cmd_right)
        elif not self.zero_sent:
            self.send_cmd(0.0, 0.0)
            self.zero_sent = True

    # ---------------- odometry ----------------
    def process_ticks(self, us, lr, rf, rr):
        if not self.have_prev:
            self.prev_us, self.prev_lr, self.prev_rf, self.prev_rr = us, lr, rf, rr
            self.have_prev = True
            return

        dt = ((us - self.prev_us) & 0xFFFFFFFF) / 1e6
        d_lr, d_rf, d_rr = lr - self.prev_lr, rf - self.prev_rf, rr - self.prev_rr
        self.prev_us, self.prev_lr, self.prev_rf, self.prev_rr = us, lr, rf, rr
        if dt <= 0.0 or dt > 0.5:            # dropped packets / reset: skip this interval
            return

        d_left_ticks = float(d_lr)                      # left side = LR encoder only
        d_right_ticks = 0.5 * (d_rf + d_rr)             # right side = mean(RF, RR)
        self.left_ticks_total += d_left_ticks
        self.right_ticks_total += d_right_ticks

        d_left = d_left_ticks * self.m_per_tick
        d_right = d_right_ticks * self.m_per_tick
        d_center = 0.5 * (d_left + d_right)
        d_theta = (d_right - d_left) / self.track

        self.x += d_center * math.cos(self.theta + 0.5 * d_theta)
        self.y += d_center * math.sin(self.theta + 0.5 * d_theta)
        self.theta = math.atan2(math.sin(self.theta + d_theta), math.cos(self.theta + d_theta))

        self.publish(d_center / dt, d_theta / dt)

    def publish(self, v_x, w_z):
        now = self.get_clock().now().to_msg()
        q = yaw_to_quaternion(self.theta)

        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation = q
        odom.twist.twist.linear.x = v_x
        odom.twist.twist.angular.z = w_z
        # Covariances (diagonal). Large values for unobserved axes; yaw-rate is weak (skid-steer slip).
        pc = [0.0] * 36
        pc[0], pc[7], pc[14], pc[21], pc[28], pc[35] = 1e-3, 1e-3, 1e6, 1e6, 1e6, 1e-2
        tc = [0.0] * 36
        tc[0], tc[7], tc[14], tc[21], tc[28], tc[35] = 1e-3, 1e6, 1e6, 1e6, 1e6, 1e-1
        odom.pose.covariance = pc
        odom.twist.covariance = tc
        self.odom_pub.publish(odom)

        if self.tf_broadcaster is not None:
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = self.x
            t.transform.translation.y = self.y
            t.transform.rotation = q
            self.tf_broadcaster.sendTransform(t)

        mono = time.monotonic()
        if mono - self.last_joint_pub < self.joint_period:
            return
        self.last_joint_pub = mono
        js = JointState()
        js.header.stamp = now
        left_angle = self.left_ticks_total / self.ticks_per_rev * 2.0 * math.pi
        right_angle = self.right_ticks_total / self.ticks_per_rev * 2.0 * math.pi
        js.name = ['front_left_wheel_joint', 'rear_left_wheel_joint',
                   'front_right_wheel_joint', 'rear_right_wheel_joint']
        js.position = [left_angle, left_angle, right_angle, right_angle]  # LF mirrors LR (LF encoder dead)
        self.joint_pub.publish(js)


def main(args=None):
    rclpy.init(args=args)
    node = BaseController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.send_cmd(0.0, 0.0)
        if node.ser:
            node.ser.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
