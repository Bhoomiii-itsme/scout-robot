// Gyro bias remover for the L515 IMU: C++ port of robot_base/gyro_bias.py (5 Dec 2026).
//
// Same topics, parameters and maths as the Python node; only the cost changes. The Python node unpacked and
// republished every IMU message (~200 a second) and used ~30 % of a core on the Jetson.
//
//   /camera/imu  ->  gyro_bias  ->  /camera/imu_unbiased  (same frame, same stamp)
//
// The bias is learned whenever the robot stands still: over the last window_s seconds every gyro axis has a
// small spread and a small mean, and, when /wheel/odom is alive, the wheels report no motion. A real turn is
// >= 10 deg/s, far above the thresholds, so a turn is never learned as bias. The bias is an exponential average
// (time constant tau_s) of the window means. Accelerometer values pass through unchanged.
// Also publishes /camera/gyro_bias [bx, by, bz, learned_s] every 5 s.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <deque>
#include <memory>
#include <optional>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"

using namespace std::chrono_literals;

namespace
{
constexpr double kDeg = M_PI / 180.0;

struct Sample
{
  double t, x, y, z;
};
}  // namespace

class GyroBias : public rclcpp::Node
{
public:
  GyroBias()
  : Node("gyro_bias")
  {
    window_s_ = declare_parameter("window_s", 1.0);
    max_std_ = declare_parameter("max_std_deg_s", 0.4) * kDeg;    // spread of a still gyro ~0.07 deg/s
    max_mean_ = declare_parameter("max_mean_deg_s", 0.6) * kDeg;  // bias seen so far ~0.06 deg/s
    tau_s_ = declare_parameter("tau_s", 20.0);
    wheel_eps_ = declare_parameter("wheel_eps", 0.01);           // m/s and rad/s
    const auto output = declare_parameter("output", std::string("/camera/imu_unbiased"));
    const auto input = declare_parameter("input", std::string("/camera/imu"));

    pub_ = create_publisher<sensor_msgs::msg::Imu>(output, rclcpp::SensorDataQoS());
    bias_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>("/camera/gyro_bias", 1);
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      input, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Imu::UniquePtr m) {on_imu(std::move(m));});
    wheel_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/wheel/odom", 10, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {on_wheel(*m);});
    timer_ = create_wall_timer(5s, [this]() {report();});
    RCLCPP_INFO(get_logger(), "gyro_bias (C++) %s -> %s", input.c_str(), output.c_str());
  }

private:
  void on_wheel(const nav_msgs::msg::Odometry & m)
  {
    wheel_t_ = now().seconds();
    const auto & t = m.twist.twist;
    wheel_moving_ = std::abs(t.linear.x) > wheel_eps_ || std::abs(t.angular.z) > wheel_eps_;
  }

  void on_imu(sensor_msgs::msg::Imu::UniquePtr m)
  {
    imu_wall_ = std::chrono::steady_clock::now();
    auto & w = m->angular_velocity;
    const double t = m->header.stamp.sec + m->header.stamp.nanosec * 1e-9;
    buf_.push_back({t, w.x, w.y, w.z});
    // correct in place and hand the same message on (no copy)
    w.x -= bias_[0];
    w.y -= bias_[1];
    w.z -= bias_[2];
    pub_->publish(std::move(m));
    // judge each full window once (non-overlapping windows keep this cheap)
    if (t - buf_.front().t < window_s_) {
      return;
    }
    if (t < buf_.front().t) {  // clock jumped back
      buf_.clear();
      return;
    }
    if (buf_.size() >= 20 && still()) {
      const double dt = t - buf_.front().t;
      // plain average until 3 time constants are learned, then an exponential average
      const double a = learned_s_ > 3 * tau_s_ ? dt / tau_s_ : dt / (learned_s_ + dt);
      const auto mean = means();
      for (int i = 0; i < 3; ++i) {
        bias_[i] += std::min(1.0, a) * (mean[i] - bias_[i]);
      }
      learned_s_ += dt;
    }
    buf_.clear();
  }

  std::array<double, 3> means() const
  {
    std::array<double, 3> s{0.0, 0.0, 0.0};
    for (const auto & b : buf_) {
      s[0] += b.x;
      s[1] += b.y;
      s[2] += b.z;
    }
    const double n = static_cast<double>(buf_.size());
    return {s[0] / n, s[1] / n, s[2] / n};
  }

  bool still() const
  {
    if (wheel_t_ && now().seconds() - *wheel_t_ < 1.0 && wheel_moving_) {
      return false;
    }
    const auto mean = means();
    std::array<double, 3> var{0.0, 0.0, 0.0};
    for (const auto & b : buf_) {
      var[0] += (b.x - mean[0]) * (b.x - mean[0]);
      var[1] += (b.y - mean[1]) * (b.y - mean[1]);
      var[2] += (b.z - mean[2]) * (b.z - mean[2]);
    }
    const double n = static_cast<double>(buf_.size());
    for (int i = 0; i < 3; ++i) {
      if (std::abs(mean[i]) > max_mean_ || std::sqrt(var[i] / n) > max_std_) {
        return false;
      }
    }
    return true;
  }

  void report()
  {
    const auto wall = std::chrono::steady_clock::now();
    if (!imu_wall_ || wall - *imu_wall_ > 2s) {
      // the EKF then has no gyro: heading follows the (weak) wheel yaw rate only
      if (imu_wall_) {
        const double s = std::chrono::duration<double>(wall - *imu_wall_).count();
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 30000,
          "no /camera/imu for %.0f s: L515 motion module stalled? restart the camera", s);
      } else {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 30000,
          "no /camera/imu for ever: L515 motion module stalled? restart the camera");
      }
    }
    std_msgs::msg::Float32MultiArray msg;
    msg.data = {static_cast<float>(bias_[0]), static_cast<float>(bias_[1]), static_cast<float>(bias_[2]),
      static_cast<float>(learned_s_)};
    bias_pub_->publish(msg);
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 60000,
      "gyro bias deg/s x=%+.4f y=%+.4f z=%+.4f (learned over %.0f s still)",
      bias_[0] / kDeg, bias_[1] / kDeg, bias_[2] / kDeg, learned_s_);
  }

  double window_s_, max_std_, max_mean_, tau_s_, wheel_eps_;
  std::array<double, 3> bias_{0.0, 0.0, 0.0};
  double learned_s_ = 0.0;
  std::deque<Sample> buf_;
  std::optional<double> wheel_t_;
  bool wheel_moving_ = false;
  std::optional<std::chrono::steady_clock::time_point> imu_wall_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr bias_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr wheel_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GyroBias>());
  rclcpp::shutdown();
  return 0;
}
