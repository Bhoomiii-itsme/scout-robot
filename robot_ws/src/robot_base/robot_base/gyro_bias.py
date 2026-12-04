"""Gyro bias remover for the L515 IMU.

The L515 gyro has a slowly changing bias (measured 4 Dec 2026: ~0.035 deg/s on the yaw axis,
2.1 deg/min of EKF yaw drift with the robot standing still). The EKF integrates the gyro for
heading, so over a 15-minute run the map turns by ~30 deg and walls get drawn twice.

This node learns the bias whenever the robot is standing still and subtracts it:
    /camera/imu  ->  gyro_bias  ->  /camera/imu_unbiased  (same frame, same stamp)

"Still" = over the last `window_s` seconds every gyro axis has a small spread and a small mean,
and, when /wheel/odom is alive, the wheels report no motion. A real turn is >= 10 deg/s, far
above the thresholds, so a turn is never learned as bias. The bias is an exponential average
(time constant `tau_s`) of the window means, so one bad window cannot move it much.
Accelerometer values are passed through unchanged.
"""
import collections
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32MultiArray


class GyroBias(Node):
    def __init__(self):
        super().__init__('gyro_bias')
        p = self.declare_parameter
        self.window_s = p('window_s', 1.0).value
        self.max_std = math.radians(p('max_std_deg_s', 0.4).value)     # spread of a still gyro ~0.07 deg/s
        self.max_mean = math.radians(p('max_mean_deg_s', 0.6).value)   # bias seen so far ~0.06 deg/s
        self.tau_s = p('tau_s', 20.0).value
        self.wheel_eps = p('wheel_eps', 0.01).value                    # m/s and rad/s
        self.bias = [0.0, 0.0, 0.0]
        self.learned_s = 0.0
        self.buf = collections.deque()
        self.wheel_t = None
        self.wheel_moving = False
        self.imu_wall = None
        self.pub = self.create_publisher(Imu, p('output', '/camera/imu_unbiased').value, qos_profile_sensor_data)
        self.bias_pub = self.create_publisher(Float32MultiArray, '/camera/gyro_bias', 1)
        self.create_subscription(Imu, p('input', '/camera/imu').value, self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/wheel/odom', self.on_wheel, 10)
        self.create_timer(5.0, self.report)

    def on_wheel(self, m):
        self.wheel_t = self.get_clock().now().nanoseconds * 1e-9
        t = m.twist.twist
        self.wheel_moving = abs(t.linear.x) > self.wheel_eps or abs(t.angular.z) > self.wheel_eps

    def on_imu(self, m):
        self.imu_wall = self.get_clock().now().nanoseconds * 1e-9
        w = m.angular_velocity
        now = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.buf.append((now, w.x, w.y, w.z))
        out = Imu()
        out.header = m.header
        out.orientation = m.orientation
        out.orientation_covariance = m.orientation_covariance
        out.linear_acceleration = m.linear_acceleration
        out.linear_acceleration_covariance = m.linear_acceleration_covariance
        out.angular_velocity_covariance = m.angular_velocity_covariance
        out.angular_velocity.x = w.x - self.bias[0]
        out.angular_velocity.y = w.y - self.bias[1]
        out.angular_velocity.z = w.z - self.bias[2]
        self.pub.publish(out)
        # judge each full window once (non-overlapping windows keep this cheap at ~100-200 Hz)
        if now - self.buf[0][0] < self.window_s:
            return
        if now < self.buf[0][0]:          # clock jumped back
            self.buf.clear()
            return
        if len(self.buf) >= 20 and self.still():
            dt = now - self.buf[0][0]
            # plain average until 3 time constants are learned, then an exponential average
            a = dt / self.tau_s if self.learned_s > 3 * self.tau_s else dt / (self.learned_s + dt)
            n = len(self.buf)
            for i in range(3):
                mean = sum(s[i + 1] for s in self.buf) / n
                self.bias[i] += min(1.0, a) * (mean - self.bias[i])
            self.learned_s += dt
        self.buf.clear()

    def still(self):
        wall = self.get_clock().now().nanoseconds * 1e-9
        if self.wheel_t is not None and wall - self.wheel_t < 1.0 and self.wheel_moving:
            return False
        n = len(self.buf)
        for i in range(1, 4):
            vals = [s[i] for s in self.buf]
            mean = sum(vals) / n
            if abs(mean) > self.max_mean:
                return False
            if math.sqrt(sum((v - mean) ** 2 for v in vals) / n) > self.max_std:
                return False
        return True

    def report(self):
        wall = self.get_clock().now().nanoseconds * 1e-9
        if self.imu_wall is None or wall - self.imu_wall > 2.0:
            # the EKF then has no gyro: heading follows the (weak) wheel yaw rate only
            self.get_logger().warn('no /camera/imu for %s: L515 motion module stalled? restart the camera' % (
                'ever' if self.imu_wall is None else '%.0f s' % (wall - self.imu_wall)), throttle_duration_sec=30.0)
        self.bias_pub.publish(Float32MultiArray(data=[float(b) for b in self.bias] + [float(self.learned_s)]))
        self.get_logger().info('gyro bias deg/s x=%+.4f y=%+.4f z=%+.4f (learned over %.0f s still)' % (
            *[math.degrees(b) for b in self.bias], self.learned_s), throttle_duration_sec=60.0)


def main():
    rclpy.init()
    n = GyroBias()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
