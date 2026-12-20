#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>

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
        double nearest = std::numeric_limits<double>::infinity();
        for (size_t i = 0; i < msg.ranges.size(); ++i) {
          const double angle = msg.angle_min + i * msg.angle_increment;
          const double r = msg.ranges[i];
          if (std::abs(angle) < 0.45 && r >= msg.range_min && r <= msg.range_max)
            nearest = std::min(nearest, r);
        }
        clear_ = std::isfinite(nearest) && nearest > 0.75;
        scanned_ = Clock::now();
      });
    timer_ = create_wall_timer(50ms, [this]() {
      auto now = Clock::now();
      Twist drive = target_;
      if (now - received_ > 400ms || now - scanned_ > 1500ms)
        drive = Twist{};
      if (!clear_ && drive.linear.x > 0)
        drive.linear.x = 0;
      output_->publish(drive);
    });
  }

 private:
  Twist target_;
  bool clear_ = false;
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
