#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>

using namespace std::chrono_literals;
using Twist = geometry_msgs::msg::Twist;
using Scan = sensor_msgs::msg::LaserScan;
using Clock = std::chrono::steady_clock;

// Lease commands on wall time so pausing simulation cannot extend a lease.
class DriveGuard final : public rclcpp::Node {
 public:
  DriveGuard() : Node("drive_guard") {
    output_ = create_publisher<Twist>("/drive", 1);
    accepted_ = create_publisher<Scan>("/checked_scan", 1);
    health_ = create_publisher<std_msgs::msg::Bool>("/scan_valid", 1);
    command_ = create_subscription<Twist>("/cmd_vel", 1, [this](const Twist &msg, const rclcpp::MessageInfo &info) {
      // Twist is unstamped. DDS source time and the rearm boundary are both
      // system time on this single host. Reject queued pre-recovery samples.
      const auto sent = info.get_rmw_message_info().source_timestamp;
      const auto age = std::chrono::nanoseconds(system_clock_.now().nanoseconds() - sent);
      if (!valid_ || sent <= rearmed_ || age < 0ns || age >= 400ms) {
        target_ = Twist{};
        return;
      }
      target_ = Twist{};
      if (std::isfinite(msg.linear.x) && std::isfinite(msg.angular.z)) {
        target_.linear.x = std::clamp(msg.linear.x, -0.35, 0.6);
        target_.angular.z = std::clamp(msg.angular.z, -1.2, 1.2);
      }
      received_ = Clock::now() - age;
    });
    scan_ = create_subscription<Scan>("/scan", rclcpp::SensorDataQoS().keep_last(1),
      [this](const Scan &msg) {
        const auto sim = simulation_time();
        // Do not construct rclcpp::Time from untrusted negative stamps.
        const auto stamp = int64_t(msg.header.stamp.sec) * 1000000000LL + msg.header.stamp.nanosec;
        if (!usable(msg) || msg.header.stamp.nanosec >= 1000000000 || stamp <= last_stamp_ || stamp <= 0 ||
            sim - stamp > max_age || stamp - sim > 100000000) {
          inhibit();
          return;
        }
        // An arriving frame can beat the periodic expiry check. Discard any
        // command from before a long gap even in that callback ordering.
        if (sim - last_stamp_ > max_age || Clock::now() - scanned_ > 1500ms)
          inhibit();
        last_stamp_ = stamp;
        double rear = std::numeric_limits<double>::infinity();
        points_.clear();
        double nearest = std::numeric_limits<double>::infinity();
        for (size_t i = 0; i < msg.ranges.size(); ++i) {
          const double angle = msg.angle_min + i * msg.angle_increment;
          const double r = msg.ranges[i];
          if (!std::isfinite(r) || r < msg.range_min || r > msg.range_max) continue;
          // Scanner sits 10 cm forward of the axle. Test the swept corners
          // about the axle, and allow 22 cm behind the rear bumper.
          double x = 0.10 + r * std::cos(angle), y = r * std::sin(angle);
          if (r < 1.2) points_.emplace_back(x, y);
          if (x < 0 && std::abs(y) < 0.36) rear = std::min(rear, -x);
          if (std::abs(angle) < 0.45)
            nearest = std::min(nearest, r);
        }
        clear_ = std::isfinite(nearest) && nearest > 0.75;
        rear_clear_ = std::isfinite(rear) && rear > 0.59;
        clear_scan_ = std::isfinite(nearest) && std::isfinite(rear);
        if (!clear_scan_) {
          inhibit();
          return;
        }
        scanned_ = Clock::now();
        if (!valid_) {
          rearmed_ = system_clock_.now().nanoseconds();
          valid_ = true;
        }
        accepted_->publish(msg);
      });
    timer_ = create_wall_timer(50ms, [this]() {
      auto now = Clock::now();
      if (simulation_time() - last_stamp_ > max_age || now - scanned_ > 1500ms)
        inhibit();
      std_msgs::msg::Bool state;
      state.data = valid_;
      health_->publish(state);
      Twist drive = target_;
      // Fail closed if two publishers compete on the selected input.
      if (command_->get_publisher_count() > 1 || !valid_ || now - received_ >= 400ms) {
        target_ = Twist{};
        drive = Twist{};
      }
      if (!clear_ && drive.linear.x > 0)
        drive.linear.x = 0;
      if (!rear_clear_ && drive.linear.x < 0) drive.linear.x = 0;
      if (std::abs(drive.angular.z) > 0.001 && !safe_arc(drive)) drive = Twist{};
      output_->publish(drive);
    });
  }

 private:
  // Age in simulated nanoseconds is independent of real-time factor.
  static constexpr int64_t max_age = 300000000;
  int64_t last_stamp_ = 0, previous_time_ = 0, rearmed_ = 0;
  bool valid_ = false;

  void inhibit() {
    valid_ = false;
    target_ = Twist{};
  }

  int64_t simulation_time() {
    const int64_t t = get_clock()->now().nanoseconds();
    if (t < previous_time_) {
      inhibit();
      last_stamp_ = 0;
    }
    previous_time_ = t;
    return t;
  }

  static bool usable(const Scan &s) {
    // This robot has 361 one-degree rays in an enclosed warehouse.
    if (s.header.frame_id != "laser" || s.ranges.size() != 361 ||
        !(std::abs(s.angle_min + M_PI) < .001 && std::abs(s.angle_max - M_PI) < .001 &&
          std::abs(s.angle_increment - M_PI/180) < .00001 &&
          std::isfinite(s.range_max) && s.range_min > 0 && s.range_max > s.range_min)) return false;
    return std::all_of(s.ranges.begin(), s.ranges.end(), [&s](float r) {
      return (std::isfinite(r) && r >= s.range_min && r <= s.range_max) ||
             r == std::numeric_limits<float>::infinity();
    });
  }

  // Sweep the padded chassis and wheels along the requested arc. A full
  // spin circle would reject small steering corrections alongside a crate.
  bool safe_arc(const Twist &cmd) const {
    if (!clear_scan_) return false;
    const double radius = cmd.linear.x / cmd.angular.z;
    for (int i = 0; i <= 6; ++i) {
      double a = cmd.angular.z * i * 0.05;
      double c = std::cos(a), s = std::sin(a);
      for (auto [x, y] : points_) {
        double dx = x - radius * s, dy = y - radius * (1 - c);
        double u = std::abs(c * dx + s * dy), v = std::abs(c * dy - s * dx);
        if ((u < 0.40 && v < 0.275) || (u < 0.13 && v < 0.35)) return false;
      }
    }
    return true;
  }

  std::vector<std::pair<double, double>> points_;
  rclcpp::Clock system_clock_{RCL_SYSTEM_TIME};
  Twist target_;
  bool clear_ = false, rear_clear_ = false, clear_scan_ = false;
  Clock::time_point received_{}, scanned_{};
  rclcpp::Publisher<Scan>::SharedPtr accepted_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr health_;
  rclcpp::Publisher<Twist>::SharedPtr output_;
  rclcpp::Subscription<Twist>::SharedPtr command_;
  rclcpp::Subscription<Scan>::SharedPtr scan_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DriveGuard>());
  rclcpp::shutdown();
}
