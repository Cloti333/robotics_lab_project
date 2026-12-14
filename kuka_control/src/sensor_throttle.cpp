// Slows down Gazebo sensors that nobody needs right now.
//
// Rendering the cameras and the lidar is a large part of the load. For every sensor this node
// listens to a latched std_msgs/Bool: false sets the sensor to idle_rate, true to its own rate.
// Why not simply unsubscribe, so that Gazebo does not render at all? A Fortress sensor makes up
// for the frames it missed: after 100 s off, it renders one frame per physics step until it has
// done all 1000 of them, and the simulation almost stops.
//
// Parameters (one entry per sensor): enable_topics, sensors (Gazebo topics: the service is
// <sensor>/set_rate), rates [Hz] (not above the one in the model); and idle_rate [Hz].
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <ignition/msgs/double.pb.h>
#include <ignition/transport/Node.hh>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

int main(int argc, char ** argv)
{
  using std_msgs::msg::Bool;
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("sensor_throttle");
  const auto topics = node->declare_parameter("enable_topics", std::vector<std::string>{});
  const auto sensors = node->declare_parameter("sensors", std::vector<std::string>{});
  const auto rates = node->declare_parameter("rates", std::vector<double>{});
  const double idle = node->declare_parameter("idle_rate", 0.5);
  if (topics.size() != sensors.size() || topics.size() != rates.size()) {
    RCLCPP_FATAL(node->get_logger(), "enable_topics, sensors and rates must have the same length");
    return 1;
  }

  ignition::transport::Node gz;
  std::vector<bool> wanted(topics.size(), true), done(topics.size(), true);
  auto apply = [&](size_t i) {
      const std::string service = sensors[i] + "/set_rate";
      std::vector<ignition::transport::ServicePublisher> servers;
      if (!gz.ServiceInfo(service, servers) || servers.empty()) {return;}  // not spawned yet
      ignition::msgs::Double rate;
      rate.set_data(wanted[i] ? rates[i] : idle);
      if (!gz.Request(service, rate)) {return;}
      done[i] = true;
      RCLCPP_INFO(node->get_logger(), "%s: %.1f Hz", sensors[i].c_str(), rate.data());
    };

  std::vector<rclcpp::Subscription<Bool>::SharedPtr> subs;
  for (size_t i = 0; i < topics.size(); ++i) {
    subs.push_back(node->create_subscription<Bool>(
        topics[i], rclcpp::QoS(1).transient_local(), [&, i](const Bool::SharedPtr msg) {
          if (msg->data == wanted[i]) {return;}
          wanted[i] = msg->data;
          done[i] = false;
          apply(i);
        }));
  }
  auto timer = node->create_wall_timer(std::chrono::milliseconds(200), [&]() {
        for (size_t i = 0; i < done.size(); ++i) {
          if (!done[i]) {apply(i);}
        }
      });
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
