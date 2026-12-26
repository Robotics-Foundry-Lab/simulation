// STAND-IN for the robot's scan_mask, whose source is not on GitHub (only on the robot): /scan_raw ->
// /scan without the sector of the Wi-Fi antenna. Use the real node as soon as it is in the rplidar
// repo; a test with this one says nothing about the real mask.
#include <cmath>
#include <limits>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

using sensor_msgs::msg::LaserScan;

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("scan_mask");
  const double from = node->declare_parameter("from_deg", -23.0) * M_PI / 180.0;
  const double to = node->declare_parameter("to_deg", -13.0) * M_PI / 180.0;
  auto pub = node->create_publisher<LaserScan>("/scan", 10);
  auto sub = node->create_subscription<LaserScan>(
    "/scan_raw", 10, [&](LaserScan::UniquePtr msg) {
      for (size_t i = 0; i < msg->ranges.size(); ++i) {
        const double angle = msg->angle_min + static_cast<double>(i) * msg->angle_increment;
        if (angle >= from && angle <= to) {msg->ranges[i] = std::numeric_limits<float>::infinity();}
      }
      pub->publish(std::move(msg));
    });
  RCLCPP_WARN(node->get_logger(), "Stand-in for the robot's scan_mask");
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
