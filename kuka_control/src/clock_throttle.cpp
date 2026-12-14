// Passes the simulation clock on at a lower rate.
//
// Gazebo publishes /clock at every physics step (500 Hz), and every node with use_sim_time
// receives every message: with some thirty nodes that is a large part of the CPU load.
// 100 Hz is enough for all of them (the arm controller runs inside Gazebo, on its own clock).
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "rosgraph_msgs/msg/clock.hpp"

int main(int argc, char ** argv)
{
  using rosgraph_msgs::msg::Clock;
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("clock_throttle");
  const int64_t period = static_cast<int64_t>(1e9 / node->declare_parameter("rate", 100.0));
  auto pub = node->create_publisher<Clock>("clock", rclcpp::QoS(10));
  int64_t last = -period;
  auto sub = node->create_subscription<Clock>(
    "clock_full", rclcpp::QoS(10).best_effort(),
    [&](const Clock::SharedPtr msg) {
      const int64_t t = rclcpp::Time(msg->clock).nanoseconds();
      if (t >= last && t < last + period) {return;}
      last = t;  // also when the time jumps back: the world was reset
      pub->publish(*msg);
    });
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
