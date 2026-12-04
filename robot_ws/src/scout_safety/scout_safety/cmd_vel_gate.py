#!/usr/bin/env python3
"""cmd_vel gate: the ONLY node allowed to publish /cmd_vel for autonomy.

    Nav2 (velocity_smoother, behavior_server) -> /cmd_vel_nav2 -> [cmd_vel_gate] -> /cmd_vel -> base_controller
    operator_drive -> /cmd_vel_operator, frontier_explorer recovery -> /cmd_vel_recovery (extra_inputs)

Safety rules
  * motion_enabled (default FALSE, read-only): while false nothing is forwarded, ever.
    It can only be turned on by restarting the node with motion_enabled:=true.
  * speed cap: |linear.x| <= max_linear (0.25 m/s), |angular.z| <= max_angular.
    Both are scaled together so the commanded curvature is kept.
  * stop inputs: any Bool True on a topic in `stop_topics` (e.g. the Task-6 safety monitor)
    blocks forwarding and sends one zero Twist. A stop source that goes silent for
    stop_timeout seconds is treated as STOP (fail-safe), once it has published at least once.
  * input timeout: if /cmd_vel_nav2 goes quiet for input_timeout s, one zero Twist is sent.
  * y / z / roll / pitch are always zeroed (skid-steer).

  * operator release (require_release:=true): even when motion_enabled (armed), nothing is
    forwarded unless the operator released motion: /motion/release Bool True, refreshed at
    least every release_timeout s (radio_link publishes it: yes to "Start exploring" / "Continue"
    = True, STOP = False). A silent or False release = LOCKED, and one zero Twist is sent.

base_controller has its own independent lock (motors_enabled), so BOTH must be enabled
before a wheel can turn.
"""
import time

import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import Bool, String


def cap_twist(v, w, max_v, max_w):
    """Scale (v, w) down together so |v| <= max_v and |w| <= max_w. Returns (v, w, scaled)."""
    s = 1.0
    if max_v > 0.0 and abs(v) > max_v:
        s = min(s, max_v / abs(v))
    if max_w > 0.0 and abs(w) > max_w:
        s = min(s, max_w / abs(w))
    return v * s, w * s, s < 1.0


class CmdVelGate(Node):
    def __init__(self):
        super().__init__('cmd_vel_gate')
        ro = ParameterDescriptor(read_only=True)
        self.declare_parameter('motion_enabled', False,
                               ParameterDescriptor(read_only=True,
                                                   description='false = never forward any cmd_vel'))
        self.declare_parameter('input_topic', '/cmd_vel_nav2', ro)
        self.declare_parameter('output_topic', '/cmd_vel', ro)
        self.declare_parameter('max_linear', 0.25, ro)      # m/s (robot limit)
        self.declare_parameter('max_angular', 1.2, ro)      # rad/s
        # While a safety stop is on (floor drop, obstacle), straight REVERSE at most this fast, and turning ON THE
        # SPOT, still pass, so the operator / the explorer's recovery can back away and turn (0 = off).
        # Anything with forward speed stays blocked.
        self.declare_parameter('reverse_on_stop', 0.12, ro)
        self.declare_parameter('reverse_max_s', 3.0, ro)    # s of reversing allowed per safety stop (blind!)
        # Other velocity sources with their own topics (operator drive buttons, explorer recovery): forwarded
        # under the same release / safety rules, but WITHOUT the Nav2-goal check below.
        self.declare_parameter('extra_inputs', [''], ro)
        # Nav2 (input_topic) is forwarded only while goal_mux has a goal active (+ nav_grace_s). Nav2's own
        # recoveries (spin / wait) and the controller can keep publishing for ~20 s after a goal was cancelled
        # or aborted (seen on 4 Dec 2026); without a goal nobody wants that motion. '' = check off.
        self.declare_parameter('nav_active_topic', '', ro)
        self.declare_parameter('nav_grace_s', 1.0, ro)
        self.declare_parameter('input_timeout', 0.5)        # s
        self.declare_parameter('stop_topics', ['/safety/stop'], ro)
        self.declare_parameter('stop_timeout', 1.0)         # s, stale stop source => STOP
        self.declare_parameter('require_release', False, ro)  # true = also needs the operator's release
        self.declare_parameter('release_topic', '/motion/release', ro)
        self.declare_parameter('release_timeout', 1.5, ro)    # s, stale release => locked

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.armed = bool(g('motion_enabled'))
        self.require_release = bool(g('require_release'))
        self.release_timeout = float(g('release_timeout'))
        self.release = (False, None)        # (value, time)
        self.max_v = float(g('max_linear'))
        self.max_w = float(g('max_angular'))
        self.input_timeout = float(g('input_timeout'))
        self.stop_timeout = float(g('stop_timeout'))

        self.pub = self.create_publisher(Twist, g('output_topic'), 10)
        self.create_subscription(Twist, g('input_topic'), lambda m: self.on_cmd(m, nav=True), 10)
        for t in g('extra_inputs'):
            if t:
                self.create_subscription(Twist, t, lambda m: self.on_cmd(m, nav=False), 10)
        self.nav_state, self.nav_state_t, self.nav_idle_since = None, 0.0, None
        self.nav_dropped = 0
        if g('nav_active_topic'):
            self.create_subscription(String, g('nav_active_topic'), self.on_nav_state, 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(String, 'cmd_vel_gate/state', latched)

        self.stop = {}          # topic -> (value, last_time)
        for t in g('stop_topics'):
            if t:
                self.stop[t] = (False, None)
                self.create_subscription(Bool, t, lambda m, t=t: self.on_stop(t, m), 10)

        self.last_in = None
        self.rev_used, self.rev_t, self.rev_why = 0.0, None, ''   # reverse time used in the current stop
        self.zero_sent = True
        self.blocked_count = 0
        self.capped_count = 0
        self.last_state = ''
        if self.require_release:
            self.create_subscription(Bool, g('release_topic'), self.on_release, 10)
        self.was_enabled = False
        self.create_timer(0.1, self.tick)

        if self.armed and self.require_release:
            self.get_logger().warn(f'MOTION ARMED: forwarding only while the operator has released motion '
                                   f'({g("release_topic")}); STOP locks it again')
        elif self.armed:
            self.get_logger().warn(f'MOTION ENABLED: forwarding {g("input_topic")} -> {g("output_topic")} '
                                   f'(cap {self.max_v} m/s, {self.max_w} rad/s)')
        else:
            self.get_logger().warn('MOTION LOCKED (motion_enabled=false): nothing is forwarded to '
                                   f'{g("output_topic")}')
        self.publish_state()

    @property
    def enabled(self):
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
        en = self.enabled
        if en != self.was_enabled:
            self.was_enabled = en
            self.get_logger().warn('operator RELEASED motion' if en else 'motion LOCKED (operator stop or release lost)')
            if not en:
                self.zero_sent = False
                self.send_zero()
            self.publish_state()

    # ---------------------------------------------------------------- stop inputs
    def on_stop(self, topic, msg):
        was = self.stopped_reason()
        self.stop[topic] = (bool(msg.data), time.monotonic())
        if msg.data and not was:
            self.send_zero()
        self.publish_state()

    def stopped_reason(self):
        now = time.monotonic()
        for t, (val, ts) in self.stop.items():
            if ts is not None and val:
                return f'stop from {t}'
            if ts is not None and now - ts > self.stop_timeout:
                return f'{t} silent for {now - ts:.1f}s'
        return ''

    # ---------------------------------------------------------------- commands
    def on_nav_state(self, msg: String):
        now = time.monotonic()
        idle = msg.data.strip().lower() == 'idle'
        if idle and self.nav_idle_since is None:
            self.nav_idle_since = now
        elif not idle:
            self.nav_idle_since = None
        self.nav_state, self.nav_state_t = msg.data, now

    def nav_allowed(self) -> bool:
        """Nav2 velocity wanted? Unknown state (no goal_mux / not heard for 3 s) keeps the old behaviour."""
        if not self.get_parameter('nav_active_topic').value or self.nav_state is None:
            return True
        now = time.monotonic()
        if now - self.nav_state_t > 3.0:
            return True
        return self.nav_idle_since is None or now - self.nav_idle_since <= float(self.get_parameter('nav_grace_s').value)

    def on_cmd(self, msg: Twist, nav: bool = True):
        if nav and not self.nav_allowed():
            # dropped whole (zeros too, so they can not interleave with the operator's drive commands);
            # the input timeout below still sends one clean zero
            if msg.linear.x != 0.0 or msg.angular.z != 0.0:
                self.nav_dropped += 1
                self.get_logger().warn(f'Nav2 velocity without an active goal dropped ({self.nav_dropped}): '
                                       'leftover recovery / controller output', throttle_duration_sec=5.0)
            return
        self.last_in = time.monotonic()
        if not self.enabled:
            self.blocked_count += 1
            if msg.linear.x != 0.0 or msg.angular.z != 0.0:
                self.get_logger().warn(
                    f'MOTION LOCKED: dropped cmd v={msg.linear.x:.3f} w={msg.angular.z:.3f} '
                    f'({self.blocked_count} dropped)', throttle_duration_sec=2.0)
            return
        why = self.stopped_reason()
        rev = float(self.get_parameter('reverse_on_stop').value)
        reverse = msg.linear.x < 0.0 and abs(msg.angular.z) < 0.05
        spin = abs(msg.linear.x) < 0.01 and msg.angular.z != 0.0
        if not why:
            self.rev_used, self.rev_t, self.rev_why = 0.0, None, ''
        elif why != self.rev_why:
            self.rev_used, self.rev_t, self.rev_why = 0.0, None, why
        if reverse and why:
            # the camera looks forward: reversing is blind, so only a short back-off per stop
            now = time.monotonic()
            if self.rev_t is not None and now - self.rev_t < 0.5:
                self.rev_used += now - self.rev_t
            self.rev_t = now
            if self.rev_used > float(self.get_parameter('reverse_max_s').value):
                reverse = False
                self.get_logger().warn(f'STOPPED ({why}): reverse limit reached, not backing further',
                                       throttle_duration_sec=2.0)
        if why and rev > 0.0 and (reverse or spin) and 'silent' not in why:
            out = Twist()
            if reverse:
                out.linear.x = max(msg.linear.x, -rev)
            else:
                out.angular.z = max(-self.max_w, min(self.max_w, msg.angular.z))
            self.get_logger().warn(f'STOPPED ({why}): letting {"reverse" if reverse else "turn on the spot"} through',
                                   throttle_duration_sec=2.0)
            self.pub.publish(out)
            self.zero_sent = False
            return
        if why:
            self.blocked_count += 1
            self.get_logger().warn(f'STOPPED ({why}): dropping cmd_vel', throttle_duration_sec=2.0)
            self.send_zero()
            return
        v, w, scaled = cap_twist(msg.linear.x, msg.angular.z, self.max_v, self.max_w)
        if scaled:
            self.capped_count += 1
        out = Twist()
        out.linear.x, out.angular.z = v, w
        self.pub.publish(out)
        self.zero_sent = False

    def send_zero(self):
        if self.armed and not self.zero_sent:
            self.pub.publish(Twist())
            self.zero_sent = True

    def tick(self):
        self._check_release()
        if self.last_in is not None and time.monotonic() - self.last_in > self.input_timeout:
            self.send_zero()
        if self.stopped_reason() and (self.last_in is None or time.monotonic() - self.last_in > self.input_timeout):
            self.send_zero()
        self.publish_state()

    def publish_state(self):
        why = self.stopped_reason()
        s = ('LOCKED' if not self.enabled else ('STOPPED: ' + why if why else 'FORWARDING'))
        if s != self.last_state:
            self.last_state = s
            self.state_pub.publish(String(data=s))
            self.get_logger().info(f'gate state: {s}')


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.send_zero()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
