#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

using namespace std::chrono_literals;
using Twist = geometry_msgs::msg::Twist;
using Scan = sensor_msgs::msg::LaserScan;
using Clock = std::chrono::steady_clock;

// Lease commands on wall time so pausing simulation cannot extend a lease.
class DriveGuard final : public rclcpp::Node {
 public:
  DriveGuard() : Node("drive_guard") {
    output_ = create_publisher<Twist>("/drive", 1);
    command_ = create_subscription<Twist>("/cmd_vel", 1, [this](const Twist &msg) {
      target_ = Twist{};
      if (std::isfinite(msg.linear.x) && std::isfinite(msg.angular.z)) {
        target_.linear.x = std::clamp(msg.linear.x, -0.35, 0.6);
        target_.angular.z = std::clamp(msg.angular.z, -1.2, 1.2);
      }
      received_ = Clock::now();
    });
    scan_ = create_subscription<Scan>("/scan", rclcpp::SensorDataQoS(),
      [this](const Scan &msg) {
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
        scanned_ = Clock::now();
      });
    timer_ = create_wall_timer(50ms, [this]() {
      auto now = Clock::now();
      Twist drive = target_;
      // Fail closed if two publishers compete on the selected input.
      if (command_->get_publisher_count() > 1 ||
          now - received_ > 400ms || now - scanned_ > 1500ms)
        drive = Twist{};
      if (!clear_ && drive.linear.x > 0)
        drive.linear.x = 0;
      if (!rear_clear_ && drive.linear.x < 0) drive.linear.x = 0;
      if (std::abs(drive.angular.z) > 0.001 && !safe_arc(drive)) drive = Twist{};
      output_->publish(drive);
    });
  }

 private:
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
  Twist target_;
  bool clear_ = false, rear_clear_ = false, clear_scan_ = false;
  Clock::time_point received_{}, scanned_{};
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
