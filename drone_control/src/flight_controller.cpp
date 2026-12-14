// Flight controller of the quadcopter: what PX4 or Betaflight is on a real one.
//
//   in   /quadcopter/cmd_vel    geometry_msgs/Twist: velocity along the heading, yaw rate
//        /quadcopter/enable     std_msgs/Bool: arm and disarm
//        /quadcopter/odom_est   the drone's own estimate (drone_navigation/inertial_odom)
//        /quadcopter/imu        gyroscope, straight from Gazebo (as from the chip on the board)
//   out  /quadcopter/command/motor_speed   speed of the four rotors, straight to Gazebo
//
// It never sees the true state. One control step per gyroscope sample (250 Hz). The estimate is
// slower and some 20 ms old, so the attitude is carried on to now with the gyroscope.
// No estimate for 0.3 s: level and sink slowly; for 3 s: motors off.
#include <deque>
#include <memory>
#include <mutex>

#include <geometry_msgs/msg/twist.hpp>
#include <ignition/msgs.hh>
#include <ignition/transport/Node.hh>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>

#include "drone_control/controller.hpp"

using drone_control::Config;
using drone_control::Controller;
using Eigen::Matrix3d;
using Eigen::Vector3d;

namespace
{
Matrix3d turn(const Vector3d & v)
{
  const double n = v.norm();
  return n < 1e-9 ? Matrix3d::Identity() : Eigen::AngleAxisd(n, v / n).toRotationMatrix();
}

Config config(rclcpp::Node & n)
{
  Config c;
  c.mass = n.declare_parameter("mass", c.mass);
  auto gains = [&](const char * name, Vector3d & v) {
      const auto g = n.declare_parameter(name, std::vector<double>{v.x(), v.y(), v.z()});
      v = Vector3d(g.at(0), g.at(1), g.at(2));
    };
  gains("velocity_p", c.kv);
  gains("velocity_i", c.kvi);
  gains("attitude_p", c.ka);
  gains("rate_p", c.kr);
  gains("rate_i", c.kri);
  c.max_tilt = n.declare_parameter("max_tilt", c.max_tilt);
  c.max_acc_xy = n.declare_parameter("max_acc_xy", c.max_acc_xy);
  return c;
}
}  // namespace

class FlightController : public rclcpp::Node
{
public:
  FlightController()
  : Node("flight_controller"), controller_(config(*this))
  {
    const std::string ns = declare_parameter("namespace", "/quadcopter");
    motors_ = gz_.Advertise<ignition::msgs::Actuators>(ns + "/command/motor_speed");
    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      ns + "/cmd_vel", 10, [this](const geometry_msgs::msg::Twist & m) {
        std::lock_guard<std::mutex> lock(mutex_);
        cmd_ = m;
        cmd_time_ = now_;
      });
    enable_sub_ = create_subscription<std_msgs::msg::Bool>(
      ns + "/enable", 10, [this](const std_msgs::msg::Bool & m) {arm(m.data);});
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      ns + "/odom_est", 20, [this](const nav_msgs::msg::Odometry & m) {estimate(m);});
    if (!gz_.Subscribe(ns + "/imu", &FlightController::imu, this)) {
      throw std::runtime_error("cannot subscribe to the IMU");
    }
    RCLCPP_INFO(get_logger(), "Own flight controller: motors from the drone's estimate only");
  }

private:
  void arm(bool on)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (on == armed_) {return;}
    if (on && !(now_ - odom_time_ < 0.3)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Not armed: no estimate yet");
      return;
    }
    armed_ = on;
    zeros_ = 0;
    cmd_ = geometry_msgs::msg::Twist();
    cmd_time_ = now_;
    controller_.reset();
    RCLCPP_INFO(get_logger(), on ? "Armed" : "Disarmed");
  }

  void estimate(const nav_msgs::msg::Odometry & m)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const double t = rclcpp::Time(m.header.stamp).seconds();
    const auto & q = m.pose.pose.orientation;
    const Matrix3d est = Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized().toRotationMatrix();
    // What the gyroscope added since then
    while (past_.size() > 1 && past_[1].first <= t + 1e-6) {past_.pop_front();}
    if (past_.empty()) {
      rot_ = est;
    } else {
      const Matrix3d fix = est * past_.front().second.transpose();
      for (auto & p : past_) {p.second = fix * p.second;}
      rot_ = fix * rot_;
    }
    rot_ = Eigen::Quaterniond(rot_).normalized().toRotationMatrix();
    const double dt = std::clamp(t - odom_time_, 0.0, 0.1);
    odom_time_ = t;
    const auto & v = m.twist.twist.linear;
    const Vector3d velocity = est * Vector3d(v.x, v.y, v.z);
    if (armed_) {
      const double yaw = std::atan2(est(1, 0), est(0, 0));
      Vector3d wanted = Vector3d::Zero();
      if (now_ - cmd_time_ < 1.0) {
        const auto & c = cmd_.linear;
        wanted = Vector3d(
          std::cos(yaw) * c.x - std::sin(yaw) * c.y, std::sin(yaw) * c.x + std::cos(yaw) * c.y, c.z);
      }
      controller_.velocity(wanted, velocity, dt);
    }
  }

  void imu(const ignition::msgs::IMU & m)  // in a thread of ignition-transport
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const double t = m.header().stamp().sec() + 1e-9 * m.header().stamp().nsec();
    const double dt = t - now_;
    now_ = t;
    if (dt <= 0.0 || dt > 0.1) {return;}
    const auto & w = m.angular_velocity();
    const Vector3d rate(w.x(), w.y(), w.z());
    rot_ = rot_ * turn(rate * dt);
    past_.emplace_back(t, rot_);
    if (past_.size() > 200) {past_.pop_front();}
    if (!armed_) {
      if (zeros_++ < 50) {send(Eigen::Vector4d::Zero());}
      return;
    }
    const double age = t - odom_time_;
    if (age > 3.0) {
      RCLCPP_ERROR(get_logger(), "No estimate for 3 s: motors off");
      armed_ = false;
      zeros_ = 0;
      return;
    }
    if (age > 0.3) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 500, "The estimate is %.1f s old: level, sinking", age);
      controller_.level(0.97);
    }
    const double yaw_rate = now_ - cmd_time_ < 1.0 ? cmd_.angular.z : 0.0;
    send(controller_.attitude(rot_, rate, yaw_rate, dt).rotors);
  }

  void send(const Eigen::Vector4d & speed)
  {
    ignition::msgs::Actuators m;
    for (int i = 0; i < 4; ++i) {m.add_velocity(speed[i]);}
    motors_.Publish(m);
  }

  std::mutex mutex_;
  Controller controller_;
  bool armed_ = false;
  int zeros_ = 0;
  double now_ = 0.0, odom_time_ = -1e9, cmd_time_ = -1e9;
  geometry_msgs::msg::Twist cmd_;
  Matrix3d rot_ = Matrix3d::Identity();
  std::deque<std::pair<double, Matrix3d>> past_;  // attitude at the last gyroscope samples
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  ignition::transport::Node::Publisher motors_;
  ignition::transport::Node gz_;  // last: its thread ends before the rest is gone
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FlightController>());
  rclcpp::shutdown();
}
