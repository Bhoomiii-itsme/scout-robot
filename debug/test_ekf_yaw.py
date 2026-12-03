#!/usr/bin/env python3
"""Stationary EKF yaw-path test (publishes NO motion; only /ekf_yaw_test/* topics).

Starts a second EKF (ekf_yaw_test) with the gyro settings of robot_base/config/ekf.yaml,
fed by a synthetic IMU on /ekf_yaw_test/imu. The synthetic gyro is a known yaw rate about
base_footprint z, expressed in the real IMU frame (camera_imu_optical_frame) via TF.
Pass: the test EKF's twist.angular.z ~= the injected rate and its yaw grows.
usage (CONTAINER, Stage 1 running for TF): python3 test_ekf_yaw.py [imu_frame] [rate] ['vroll, vpitch, vyaw' flags]
"""
import math, subprocess, sys, time, os, signal, tempfile
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener

FRAME = sys.argv[1] if len(sys.argv) > 1 else 'camera_imu_optical_frame'
RATE = float(sys.argv[2]) if len(sys.argv) > 2 else 0.3
# imu0 angular-rate flags (vroll, vpitch, vyaw), as written in ekf.yaml
AV = sys.argv[3] if len(sys.argv) > 3 else 'false, false, true'

YAML_T = """ekf_yaw_test:
  ros__parameters:
    frequency: 20.0
    sensor_timeout: 0.2
    two_d_mode: true
    publish_tf: false
    map_frame: map
    odom_frame: odom_yaw_test
    base_link_frame: base_footprint
    world_frame: odom_yaw_test
    imu0: /ekf_yaw_test/imu
    imu0_config: [false, false, false, false, false, false, false, false, false,
                  {AV}, false, false, false]
    imu0_queue_size: 20
    imu0_remove_gravitational_acceleration: false
"""

YAML = YAML_T.replace('{AV}', AV)

def qrot(q, v):  # rotate v by quaternion q (x,y,z,w)
    x, y, z, w = q
    vx, vy, vz = v
    tx, ty, tz = 2*(y*vz - z*vy), 2*(z*vx - x*vz), 2*(x*vy - y*vx)
    return (vx + w*tx + y*tz - z*ty, vy + w*ty + z*tx - x*tz, vz + w*tz + x*ty - y*tx)

class T(Node):
    def __init__(self):
        super().__init__('ekf_yaw_tester')
        self.buf = Buffer(); TransformListener(self.buf, self)
        self.pub = self.create_publisher(Imu, '/ekf_yaw_test/imu', 50)
        self.out = []
        self.create_subscription(Odometry, '/ekf_yaw_test/odometry/filtered', self.out.append, 50)

def main():
    rclpy.init(); n = T()
    f = tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False); f.write(YAML); f.close()
    ekf = subprocess.Popen(['ros2', 'run', 'robot_localization', 'ekf_node', '--ros-args',
                            '--params-file', f.name, '-r', '__node:=ekf_yaw_test',
                            '-r', 'odometry/filtered:=/ekf_yaw_test/odometry/filtered'],
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT, preexec_fn=os.setsid)
    t0 = time.time(); tr = None
    while time.time() - t0 < 15 and tr is None:
        rclpy.spin_once(n, timeout_sec=0.1)
        try: tr = n.buf.lookup_transform(FRAME, 'base_footprint', rclpy.time.Time())
        except Exception: pass
    if tr is None:
        print('FAIL: no TF base_footprint -> ' + FRAME); os.killpg(ekf.pid, signal.SIGINT); return
    r = tr.transform.rotation
    w_imu = qrot((r.x, r.y, r.z, r.w), (0.0, 0.0, RATE))   # base z-rate expressed in IMU frame
    print(f'IMU frame {FRAME}: base yaw rate {RATE} = gyro ({w_imu[0]:+.3f},{w_imu[1]:+.3f},{w_imu[2]:+.3f})')
    time.sleep(3)
    t0 = time.time()
    while time.time() - t0 < 6:
        m = Imu(); m.header.stamp = n.get_clock().now().to_msg(); m.header.frame_id = FRAME
        m.orientation_covariance[0] = -1.0
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = w_imu
        m.angular_velocity_covariance = [0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01]
        m.linear_acceleration_covariance[0] = -1.0
        n.pub.publish(m); rclpy.spin_once(n, timeout_sec=0.01); time.sleep(0.01)
    os.killpg(ekf.pid, signal.SIGINT); time.sleep(1)
    if not n.out:
        print('FAIL: test EKF published nothing'); print(ekf.stdout.read().decode()[-2000:]); return
    o = n.out[-1]; q = o.pose.pose.orientation
    yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
    wz = o.twist.twist.angular.z
    print(f'test EKF: {len(n.out)} msgs, last wz={wz:+.3f} rad/s, yaw={math.degrees(yaw):+.1f} deg')
    ok = abs(wz - RATE) < 0.05 and abs(yaw) > 0.5
    print('PASS: gyro yaw rate reaches the EKF' if ok else 'FAIL: gyro yaw rate does not reach the EKF')

main()
