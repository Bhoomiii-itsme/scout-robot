#!/usr/bin/env python3
"""Safety monitor: decides when the robot must not move, and says so on /safety/stop.

Publishes
  /safety/stop    std_msgs/Bool   10 Hz. True = STOP. cmd_vel_gate blocks all motion while True,
                                  and treats this topic going silent as STOP. goal_mux rejects
                                  new goals and cancels the active one.
  /safety/status  std_msgs/String latched, on change: "OK" or "STOP: reason; reason"

Checks (each can be switched off with its parameter)
  floor drop   (floor_check)   Depth rows where the camera (at camera_height, tilted by its pitch from
                               the URDF via TF base_link -> depth frame; camera_pitch_deg if no TF) must see the floor
                               0.35-0.9 m ahead (only the rows really in the image), inside the robot's width,
                               cut into 8 strips. A strip is a drop when most of its returns read much FARTHER
                               than the floor (stairs / ledge / hole). STOP when >= 3 neighbouring strips drop in
                               drop_needed of the last drop_window checks. No return (glossy tile at a grazing
                               angle) is 'unknown', never a drop (5 Dec 2026: it stopped Scout at random). The
                               camera sees the floor only from ~0.7 m: the real cliff guard is the downward ToF
                               sensors on the motor ESP32 (scout_base firmware), which this node also reports.
  close obstacle (near_check, on even with floor_check off; 5 Dec 2026)  The image straight ahead, as wide
                               as the robot, from lens height UP (overhangs such as a bed frame count): anything
                               nearer than near_stop_m, or mostly no return there (the L515 measures nothing
                               closer than ~0.25 m, so a board right in front blanks the view) -> STOP after
                               near_frames frames. The reason says "obstacle", so the explorer backs up and turns.
  blind camera (depth_timeout_s) no depth image -> the floor cannot be checked -> STOP.
  localisation (odom_timeout_s, tf_timeout_s) /odometry/filtered silent, or odom->base_link TF stale.
  battery      (min_voltage / min_percentage) only if a sensor_msgs/BatteryState arrives on
                               battery_topic. TODO: VERIFY - the robot has no battery telemetry yet
                               (the ESP32 does not report voltage); require_battery:=true makes a
                               missing battery topic a STOP.
Starts in STOP until the first depth image and odometry arrive (fail-safe).
"""
import collections
import math
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import BatteryState, CameraInfo, Image
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener


def floor_z(v, fy, cy, cam_h, pitch_up=0.0):
    """Depth (along the optical axis) at which row v sees a flat floor, or None if the row looks above it.

    pitch_up: camera tilt in radians, + = nose up. The ray of row v points a = atan((v - cy) / fy) below
    the optical axis, so a - pitch_up below the horizon; it meets the floor at range cam_h / sin(a - pitch_up),
    i.e. depth cam_h * cos(a) / sin(a - pitch_up). Level camera: cam_h * fy / (v - cy).
    """
    a = math.atan2(v - cy, fy)
    below = a - pitch_up
    if below <= 1e-3:
        return None
    return cam_h * math.cos(a) / math.sin(below)


def floor_drop_metrics(depth_m, fx, fy, cx, cy, cam_h, half_width, z_min, z_max, drop_ratio, step=4,
                       pitch_up=0.0):
    """Return (drop_fraction, invalid_fraction, n_checked) over the floor band.

    depth_m: HxW float array in metres (0 = no return). pitch_up: camera tilt in radians (+ = nose up);
    0 = level camera, where a floor pixel in row v (below cy) is at depth z = cam_h * fy / (v - cy).
    """
    h, w = depth_m.shape
    if pitch_up == 0.0:
        v0 = int(math.ceil(cy + cam_h * fy / z_max))
        v1 = int(math.floor(cy + cam_h * fy / z_min))
    else:   # z_exp falls with v: first row with z_exp <= z_max .. last row with z_exp >= z_min
        rows = [v for v in range(max(int(cy) + 1, 0), h) if (floor_z(v, fy, cy, cam_h, pitch_up) or 1e9) <= z_max
                and floor_z(v, fy, cy, cam_h, pitch_up) >= z_min]
        v0, v1 = (rows[0], rows[-1]) if rows else (h, h - 1)
    v0, v1 = max(v0, 0), min(v1, h - 1)
    n = drop = invalid = 0
    for v in range(v0, v1 + 1, step):
        z_exp = floor_z(v, fy, cy, cam_h, pitch_up)
        if z_exp is None:
            continue
        du = int(half_width * fx / z_exp)
        u0, u1 = max(int(cx - du), 0), min(int(cx + du), w - 1)
        row = depth_m[v, u0:u1 + 1:step]
        n += row.size
        invalid += int(np.count_nonzero(row <= 0.0))
        drop += int(np.count_nonzero(row > z_exp * (1.0 + drop_ratio) + 0.05))
    if n == 0:
        return 0.0, 1.0, 0
    return drop / n, invalid / n, n



def floor_band_assess(depth_m, fx, fy, cx, cy, cam_h, half_width, z_min, z_max, drop_ratio, pitch_up=0.0,
                      bins=8, step=2, min_valid=0.30, min_rows=6, min_known_bins=4, min_drop_run=3):
    """Floor check that copes with glossy floors (5 Dec 2026).

    The robot's width is cut into `bins` strips (metric, so each strip covers the same width on the floor at
    every distance). Over the floor band rows that are really IN the image, each strip is
      'drop'    >= min_valid of its pixels return, and most of those are farther than the floor should be
      'floor'   >= min_valid return, mostly where the floor should be
      'unknown' too few returns (glossy tile at a grazing angle, black floor): NOT a drop any more.
    Returns dict(verdict, labels, rows, z_seen) with verdict 'drop' only for >= min_drop_run neighbouring
    drop strips (a real edge, not speckle), 'uncheckable' when the band is (nearly) outside the image or most
    strips are unknown, else 'ok'. z_seen = (nearest, farthest) floor distance the band really covers.
    """
    h, w = depth_m.shape
    rows = []
    for v in range(max(int(cy) + 1, 0), h, step):
        z = floor_z(v, fy, cy, cam_h, pitch_up)
        if z is not None and z_min <= z <= z_max:
            rows.append((v, z))
    if len(rows) < min_rows:
        return dict(verdict='uncheckable', labels=[], rows=len(rows),
                    z_seen=(rows[-1][1], rows[0][1]) if rows else (None, None))
    drop_cnt = np.zeros(bins); valid_cnt = np.zeros(bins); total = np.zeros(bins)
    edges = np.linspace(-half_width, half_width, bins + 1)
    for v, z in rows:
        lateral = (np.arange(w) - cx) * z / fx              # metres left/right of the centre line at that range
        b = np.searchsorted(edges, lateral) - 1
        inside = (b >= 0) & (b < bins)
        row = depth_m[v]
        good = inside & (row > 0)
        far = good & (row > z * (1.0 + drop_ratio) + 0.05)
        total += np.bincount(b[inside], minlength=bins)[:bins]
        valid_cnt += np.bincount(b[good], minlength=bins)[:bins]
        drop_cnt += np.bincount(b[far], minlength=bins)[:bins]
    labels = []
    for i in range(bins):
        if total[i] == 0 or valid_cnt[i] < min_valid * total[i]:
            labels.append('unknown')
        elif drop_cnt[i] > 0.5 * valid_cnt[i]:
            labels.append('drop')
        else:
            labels.append('floor')
    run = best = 0
    for lab in labels:
        run = run + 1 if lab == 'drop' else 0
        best = max(best, run)
    known = sum(lab != 'unknown' for lab in labels)
    if best >= min_drop_run:
        verdict = 'drop'
    elif known < min_known_bins:
        verdict = 'uncheckable'
    else:
        verdict = 'ok'
    return dict(verdict=verdict, labels=labels, rows=len(rows), z_seen=(rows[-1][1], rows[0][1]))


def near_obstacle_metrics(depth_m, fx, cx, cy, half_width, near_m, rows_below=40, step=2):
    """Return (near_fraction, valid_fraction, n) over the region straight ahead, from the top of the image down to
    rows_below pixels under the optical centre (lens height and above: no floor there within near_m), as wide as
    the robot (+3 cm a side) would look at near_m. depth_m: HxW metres, 0 = no return."""
    h, w = depth_m.shape
    half_px = int(round(fx * (half_width + 0.03) / max(near_m, 0.1)))
    c0, c1 = max(0, int(cx) - half_px), min(w, int(cx) + half_px)
    r1 = min(h, int(cy) + rows_below)
    region = depth_m[0:r1:step, c0:c1:step]
    n = int(region.size)
    if n == 0:
        return 0.0, 0.0, 0
    valid = region > 0
    near = valid & (region < near_m)
    return float(np.count_nonzero(near)) / n, float(np.count_nonzero(valid)) / n, n

class SafetyMonitor(Node):
    def __init__(self):
        super().__init__('safety_monitor')
        d = self.declare_parameter
        d('depth_topic', '/camera/aligned_depth_to_color/image_raw')
        d('camera_info_topic', '/camera/color/camera_info')
        d('odom_topic', '/odometry/filtered')
        d('battery_topic', '/battery_state')
        d('odom_frame', 'odom')
        d('base_frame', 'base_link')
        d('floor_check', True)
        d('camera_height', 0.2095)     # m, lens above floor (URDF: 0.0415 + 0.168)
        # Camera tilt (+ = nose up). Read from TF (base_link -> the depth image's frame, i.e. the URDF's
        # camera_joint) so the floor check and the map use the same number; this value only while that TF is missing.
        d('camera_pitch_deg', 0.0)
        d('robot_half_width', 0.12)    # m, from the URDF footprint
        d('floor_z_min', 0.35)         # m, L515 is unreliable closer than ~0.3 m
        d('floor_z_max', 1.20)         # 5 Dec 2026, was 0.9: the camera sees the floor only from ~0.71 m (21 cm up, 5.9 deg nose up),
                                       # so 0.9 left 19 rows; 1.2 gives 36 and still 4 s warning at 0.15 m/s
        d('drop_ratio', 0.5)           # pixel deeper than floor*(1+ratio)+5cm counts as "drop"
        d('drop_fraction', 0.30)       # this share of floor-band pixels => drop
        d('invalid_is_drop', False)    # unused since 5 Dec 2026: no return (glossy tile) is never a drop
        d('invalid_fraction', 0.85)
        d('drop_window', 6)            # floor check: of the last this many checks (5 Hz) ...
        d('drop_needed', 4)            # ... this many must see a drop edge before STOP
        d('check_hz', 5.0)
        d('cliff_topic', '/base_controller/cliff')   # downward IR sensors on the motor ESP32 (always used)
        d('near_check', True)          # close-obstacle stop (independent of floor_check)
        d('near_stop_m', 0.40)         # m from the lens: nearer than this straight ahead = STOP
        d('near_fraction', 0.05)       # share of the region nearer than near_stop_m
        d('near_min_valid', 0.25)      # less valid depth than this share there = something too close to measure
        d('near_frames', 2)            # consecutive checks (5 Hz) before STOP: ~0.4 s, ~6 cm at 0.15 m/s
        d('depth_timeout_s', 1.0)
        d('odom_timeout_s', 1.5)
        d('tf_timeout_s', 1.5)          # Jetson under load: TF arrives 0.5-1.2 s late
        d('min_voltage', 0.0)          # 0 = off
        d('min_percentage', 0.0)       # 0 = off (BatteryState.percentage is 0..1)
        d('require_battery', False)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.p = {n: g(n) for n in ('floor_check', 'camera_height', 'robot_half_width', 'floor_z_min',
                                    'floor_z_max', 'drop_ratio', 'drop_fraction', 'invalid_is_drop',
                                    'invalid_fraction', 'drop_window', 'drop_needed', 'check_hz', 'depth_timeout_s',
                                    'odom_timeout_s', 'tf_timeout_s', 'min_voltage', 'min_percentage',
                                    'require_battery', 'odom_frame', 'base_frame', 'camera_pitch_deg',
                                    'near_check', 'near_stop_m', 'near_fraction', 'near_min_valid', 'near_frames')}
        self.pitch_up = None     # radians, + = nose up, from TF once available (fixed joint: read once)

        self.K = None
        self.last_depth = None
        self.last_depth_check = 0.0
        self.drop_hist = collections.deque(maxlen=max(1, int(self.p['drop_window'])))
        self.floor_reason = ''
        self.floor_metrics = dict(verdict='off', labels=[], rows=0, z_seen=(None, None))
        self.cliff = (None, 0.0)   # (text, monotonic time) from base_controller/cliff
        self.near_count = 0
        self.near_reason = ''
        self.last_odom = None
        self.battery = None   # (time, voltage, percentage)

        self.create_subscription(CameraInfo, g('camera_info_topic'), self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, g('depth_topic'), self.on_depth, qos_profile_sensor_data)
        self.create_subscription(Odometry, g('odom_topic'), self.on_odom, 10)
        self.create_subscription(String, g('cliff_topic'),
                                 lambda m: setattr(self, 'cliff', (m.data, time.monotonic())), 10)
        self.create_subscription(BatteryState, g('battery_topic'), self.on_battery, 10)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)

        self.stop_pub = self.create_publisher(Bool, '/safety/stop', 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, '/safety/status', latched)
        self.last_status = None
        self.create_timer(0.1, self.tick)
        self.get_logger().info('safety_monitor up (starts in STOP until depth + odometry arrive)')

    # ---------------------------------------------------------------- inputs
    def on_info(self, msg):
        k = msg.k
        if k[0] > 0 and k[4] > 0:
            self.K = (k[0], k[4], k[2], k[5])

    def on_odom(self, msg):
        self.last_odom = time.monotonic()

    def on_battery(self, msg):
        self.battery = (time.monotonic(), msg.voltage, msg.percentage)

    def on_depth(self, msg):
        now = time.monotonic()
        self.last_depth = now
        if not (self.p['floor_check'] or self.p['near_check']) or self.K is None:
            return
        if now - self.last_depth_check < 1.0 / max(self.p['check_hz'], 0.1):
            return
        self.last_depth_check = now
        if msg.encoding not in ('16UC1', 'mono16', '32FC1'):
            self.floor_reason = f'unsupported depth encoding {msg.encoding}'
            return
        if msg.encoding == '32FC1':
            depth = np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.step // 4)[:, :msg.width]
            depth = np.nan_to_num(depth, nan=0.0)
        else:
            dt = np.dtype('>u2') if msg.is_bigendian else np.dtype('<u2')
            depth = np.frombuffer(msg.data, dtype=dt).reshape(msg.height, msg.step // 2)[:, :msg.width]
            depth = depth.astype(np.float32) * 0.001
        fx, fy, cx, cy = self.K
        if self.p['near_check']:
            self.check_near(depth, fx, cx, cy)
        if not self.p['floor_check']:
            self.floor_reason = ''
            return
        res = floor_band_assess(depth, fx, fy, cx, cy, self.p['camera_height'], self.p['robot_half_width'],
                                self.p['floor_z_min'], self.p['floor_z_max'], self.p['drop_ratio'],
                                pitch_up=self.camera_pitch(msg.header.frame_id))
        self.floor_metrics = res
        # 5 Dec 2026: a drop needs a solid edge (neighbouring strips) in drop_needed of the last drop_window
        # frames. 'uncheckable' (glossy floor, band outside the image) never stops: it is only logged.
        self.drop_hist.append(res['verdict'] == 'drop')
        if res['verdict'] == 'uncheckable':
            zs = res['z_seen']
            self.get_logger().warn(
                f"floor check: cannot judge the floor now ({res['rows']} band rows, strips {res['labels']}, "
                f"floor seen {zs[0] if zs[0] is None else round(zs[0], 2)}-{zs[1] if zs[1] is None else round(zs[1], 2)} m)",
                throttle_duration_sec=30.0)
        if sum(self.drop_hist) >= self.p['drop_needed']:
            if self.floor_reason == '':
                self.get_logger().warn(f"floor drop: strips {res['labels']}")
            self.floor_reason = 'floor drop ahead (floor farther than expected)'
        elif not any(self.drop_hist):
            self.floor_reason = ''

    def check_near(self, depth, fx, cx, cy):
        near, valid, n = near_obstacle_metrics(depth, fx, cx, cy, self.p['robot_half_width'], self.p['near_stop_m'])
        blind = n > 0 and valid < self.p['near_min_valid']
        close = n > 0 and near >= self.p['near_fraction']
        self.near_count = self.near_count + 1 if (blind or close) else 0
        if self.near_count >= self.p['near_frames']:
            # stable texts (status changes only when the reason does); both say "obstacle" for the explorer
            reason = ('obstacle close ahead (too near for the camera to measure)' if blind
                      else f'obstacle close ahead (nearer than {self.p["near_stop_m"]:.2f} m)')
            if reason != self.near_reason:
                self.get_logger().warn(f'{reason}: {100 * near:.0f}% near, {100 * valid:.0f}% valid')
            self.near_reason = reason
        else:
            self.near_reason = ''

    def camera_pitch(self, frame):
        """Camera tilt in radians (+ = nose up): the optical axis (z of the depth frame) seen from base_link."""
        if self.pitch_up is None and frame:
            try:
                q = self.tf.lookup_transform(self.p['base_frame'], frame, Time()).transform.rotation
                # third column of the rotation matrix = the optical axis in base_link
                ax = 2 * (q.x * q.z + q.w * q.y)
                ay = 2 * (q.y * q.z - q.w * q.x)
                az = 1 - 2 * (q.x * q.x + q.y * q.y)
                self.pitch_up = math.atan2(az, math.hypot(ax, ay))
                self.get_logger().info(f'camera pitch from TF ({self.p["base_frame"]}->{frame}): '
                                       f'{math.degrees(self.pitch_up):+.1f} deg (+ = nose up)')
            except TransformException:
                pass
        return self.pitch_up if self.pitch_up is not None else math.radians(self.p['camera_pitch_deg'])

    @staticmethod
    def wall_close(depth, cx, cy) -> bool:
        """Centre of the image (straight ahead, at and just below lens height): mostly no return or nearer
        than 0.6 m -> something stands right in front (a void would show far readings or none only low down)."""
        h, w = depth.shape
        c = depth[max(0, int(cy) - 40):min(h, int(cy) + 40), max(0, int(cx) - 60):min(w, int(cx) + 60)]
        if c.size == 0:
            return False
        valid = c[c > 0]
        if valid.size < 0.3 * c.size:
            return True
        return float(np.median(valid)) < 0.6

    # ---------------------------------------------------------------- decide
    def reasons(self):
        now = time.monotonic()
        r = []
        if self.last_depth is None:
            r.append('waiting for depth image')
        elif now - self.last_depth > self.p['depth_timeout_s']:
            r.append(f'camera blind (no depth for {now - self.last_depth:.1f}s)')
        elif self.p['floor_check'] and self.K is None:
            r.append('waiting for camera_info')
        else:
            if self.floor_reason:
                r.append(self.floor_reason)
            if self.near_reason:
                r.append(self.near_reason)
        # cliff sensors: the ESP32 already blocks forward motion; this STOP makes Nav2 / the explorer react
        # ("floor" in the text = the explorer backs up and turns). Ignored once older than 1.5 s.
        text, t = self.cliff
        if text and text.startswith('cliff') and now - t < 1.5:
            r.append(f'floor drop ahead ({text.replace("cliff", "cliff sensor")})')
        if self.last_odom is None:
            r.append('waiting for odometry')
        elif now - self.last_odom > self.p['odom_timeout_s']:
            r.append(f'localisation lost (odometry silent {now - self.last_odom:.1f}s)')
        try:
            t = self.tf.lookup_transform(self.p['odom_frame'], self.p['base_frame'], Time())
            age = (self.get_clock().now() - Time.from_msg(t.header.stamp)).nanoseconds * 1e-9
            if age > self.p['tf_timeout_s']:
                r.append(f'localisation lost ({self.p["odom_frame"]}->{self.p["base_frame"]} TF {age:.1f}s old)')
        except TransformException:
            r.append(f'localisation lost (no {self.p["odom_frame"]}->{self.p["base_frame"]} TF)')
        if self.battery is None:
            if self.p['require_battery']:
                r.append('no battery reading')
        else:
            _, v, pct = self.battery
            if self.p['min_voltage'] > 0.0 and v == v and v < self.p['min_voltage']:
                r.append(f'battery low ({v:.2f} V)')
            if self.p['min_percentage'] > 0.0 and pct == pct and pct < self.p['min_percentage']:
                r.append(f'battery low ({pct:.0%})')
        return r

    def tick(self):
        r = self.reasons()
        self.stop_pub.publish(Bool(data=bool(r)))
        status = 'OK' if not r else 'STOP: ' + '; '.join(r)
        if status != self.last_status:
            self.last_status = status
            self.status_pub.publish(String(data=status))
            fm = self.floor_metrics
            strips = ''.join({'drop': 'D', 'floor': '.', 'unknown': '?'}[x] for x in fm['labels'])
            line = f"safety: {status}  [floor: {fm['verdict']} {strips}]"
            if r:  # separate call sites: rclpy forbids one call site switching severity
                self.get_logger().warn(line)
            else:
                self.get_logger().info(line)


def main(args=None):
    rclpy.init(args=args)
    node = SafetyMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.stop_pub.publish(Bool(data=True))
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
