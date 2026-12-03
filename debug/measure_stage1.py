#!/usr/bin/env python3
"""Measure Stage-1 topic rates, stamp delays and the TF tree (read-only, publishes nothing).

usage: python3 measure_stage1.py <label> [seconds]
Writes /workspace/debug/compare_<label>.txt and prints the same text.
"""
import subprocess
import sys
import time
from collections import defaultdict

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Imu
from tf2_msgs.msg import TFMessage

LABEL = sys.argv[1] if len(sys.argv) > 1 else 'run'
DUR = float(sys.argv[2]) if len(sys.argv) > 2 else 20.0

# topic -> (type, raw?)  raw = count only (no deserialisation, cheap for images)
TOPICS = {
    '/camera/color/image_raw': (None, True),
    '/camera/aligned_depth_to_color/image_raw': (None, True),
    '/camera/depth/image_rect_raw': (None, True),
    '/camera/color/camera_info': (CameraInfo, False),
    '/camera/imu': (Imu, False),
    '/wheel/odom': (Odometry, False),
    '/vo': (Odometry, False),
    '/odometry/filtered': (Odometry, False),
}
RAW_TYPES = {}


class Meas(Node):
    def __init__(self):
        super().__init__('stage1_measure')
        be = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT,
                        history=HistoryPolicy.KEEP_LAST)
        self.count = defaultdict(int)
        self.delay = defaultdict(list)
        self.last = {}
        time.sleep(3.0)  # unicast discovery needs a moment
        types = dict(self.get_topic_names_and_types())
        for t, (typ, raw) in TOPICS.items():
            if raw:
                if t not in types:
                    continue
                mod, name = types[t][0].split('/msg/')
                typ = getattr(__import__(mod + '.msg', fromlist=[name]), name)
            self.create_subscription(typ, t, self.make_cb(t, raw), be, raw=raw)
        tfq = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
        tsq = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.edges = defaultdict(set)     # child -> {parents}
        self.edge_dyn = {}
        self.create_subscription(TFMessage, '/tf', lambda m: self.tf_cb(m, False), tfq)
        self.create_subscription(TFMessage, '/tf_static', lambda m: self.tf_cb(m, True), tsq)

    def make_cb(self, t, raw):
        def cb(msg):
            self.count[t] += 1
            if not raw:
                now = self.get_clock().now().nanoseconds * 1e-9
                st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                self.delay[t].append(now - st)
                if t in ('/vo', '/odometry/filtered', '/wheel/odom'):
                    self.last[t] = msg
                if t == '/camera/imu':
                    self.last[t] = msg
        return cb

    def tf_cb(self, msg, static):
        for tr in msg.transforms:
            self.edges[tr.child_frame_id].add(tr.header.frame_id)
            self.edge_dyn[(tr.header.frame_id, tr.child_frame_id)] = 'static' if static else 'dynamic'


def sh(cmd):
    try:
        return subprocess.run(cmd, shell=True, capture_output=True, text=True, timeout=60).stdout.strip()
    except Exception as e:  # noqa
        return f'<{e}>'


def main():
    rclpy.init()
    n = Meas()
    t0 = time.monotonic()
    while time.monotonic() - t0 < 3.0:          # warm-up (discovery)
        rclpy.spin_once(n, timeout_sec=0.1)
    n.count.clear(); n.delay.clear()
    t0 = time.monotonic()
    while time.monotonic() - t0 < DUR:
        rclpy.spin_once(n, timeout_sec=0.05)
    el = time.monotonic() - t0

    out = [f'===== {LABEL}  ({time.strftime("%Y-%m-%d %H:%M:%S")}, {el:.0f}s window) =====', '',
           '--- rates / stamp delay (now - header.stamp) ---']
    for t in TOPICS:
        c = n.count.get(t, 0)
        d = n.delay.get(t, [])
        ds = f'delay mean {sum(d)/len(d):.3f}s max {max(d):.3f}s' if d else ''
        out.append(f'{t:45s} {c/el:6.1f} Hz  {ds}')
    out += ['', '--- last values ---']
    for t in ('/wheel/odom', '/vo', '/odometry/filtered'):
        m = n.last.get(t)
        if m:
            p, q, tw = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist
            out.append(f'{t:22s} frame {m.header.frame_id}->{m.child_frame_id}  x={p.x:+.3f} y={p.y:+.3f} '
                       f'qz={q.z:+.4f}  vx={tw.linear.x:+.3f} wz={tw.angular.z:+.4f}')
    m = n.last.get('/camera/imu')
    if m:
        out.append(f'/camera/imu            frame {m.header.frame_id}  gyro z={m.angular_velocity.z:+.4f} '
                   f'cov[8]={m.angular_velocity_covariance[8]}')
    out += ['', '--- TF (child <- parent) ---']
    bad = 0
    for child in sorted(n.edges):
        ps = n.edges[child]
        kinds = {n.edge_dyn[(p, child)] for p in ps}
        flag = '' if len(ps) == 1 else '   <-- MORE THAN ONE PARENT'
        bad += len(ps) > 1
        out.append(f'{child:40s} <- {",".join(sorted(ps))} ({",".join(sorted(kinds))}){flag}')
    out.append(f'frames with >1 parent: {bad}')
    n.destroy_node()
    rclpy.shutdown()

    out += ['', '--- nodes ---', sh('ros2 node list'), '', '--- topics ---', sh('ros2 topic list -t')]
    for t in ('/vo', '/camera/imu', '/wheel/odom', '/odometry/filtered', '/camera/color/image_raw', '/tf'):
        out += ['', f'--- QoS {t} ---',
                sh(f"ros2 topic info -v {t} | grep -E 'Node name|Endpoint type|Reliability|Durability|Topic type|count'")]
    out += ['', '--- rtabmap /info + /map presence ---',
            sh("timeout 15 ros2 topic echo --once --no-arr /info rtabmap_msgs/msg/Info 2>&1 | grep -E 'ref_id|loop_closure_id' | head -3"),
            '', '--- load ---', sh('cat /proc/loadavg; free -m | head -2')]
    txt = '\n'.join(out)
    open(f'/workspace/debug/compare_{LABEL}.txt', 'w').write(txt + '\n')
    print(txt)


if __name__ == '__main__':
    main()
