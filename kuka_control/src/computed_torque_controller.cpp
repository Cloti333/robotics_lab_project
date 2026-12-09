#include "kuka_control/computed_torque_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>
#include <utility>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "std_msgs/msg/string.hpp"

namespace kuka_control
{

using controller_interface::CallbackReturn;
using controller_interface::InterfaceConfiguration;
using controller_interface::interface_configuration_type;

namespace
{

Eigen::VectorXd to_eigen(const std::vector<double> & v)
{
  return Eigen::Map<const Eigen::VectorXd>(v.data(), static_cast<Eigen::Index>(v.size()));
}

// Quintic Hermite interpolation of one coordinate on [0, h].
void quintic(
  double p0, double v0, double a0, double p1, double v1, double a1, double h, double s,
  double & p, double & v, double & a)
{
  const double h2 = h * h, h3 = h2 * h, h4 = h3 * h, h5 = h4 * h;
  const double c0 = p0, c1 = v0, c2 = 0.5 * a0;
  const double c3 = (20.0 * (p1 - p0) - (8.0 * v1 + 12.0 * v0) * h - (3.0 * a0 - a1) * h2) /
    (2.0 * h3);
  const double c4 = (30.0 * (p0 - p1) + (14.0 * v1 + 16.0 * v0) * h + (3.0 * a0 - 2.0 * a1) * h2) /
    (2.0 * h4);
  const double c5 = (12.0 * (p1 - p0) - 6.0 * (v1 + v0) * h - (a0 - a1) * h2) / (2.0 * h5);
  p = c0 + s * (c1 + s * (c2 + s * (c3 + s * (c4 + s * c5))));
  v = c1 + s * (2.0 * c2 + s * (3.0 * c3 + s * (4.0 * c4 + s * 5.0 * c5)));
  a = 2.0 * c2 + s * (6.0 * c3 + s * (12.0 * c4 + s * 20.0 * c5));
}

}  // namespace

CallbackReturn ComputedTorqueController::on_init()
{
  try {
    auto_declare<std::vector<std::string>>("joints", std::vector<std::string>{});
    auto_declare<std::string>("base_link", "base_link");
    auto_declare<std::string>("tip_link", "tcp");
    auto_declare<std::vector<double>>("kp", std::vector<double>{});
    auto_declare<std::vector<double>>("kd", std::vector<double>{});
    auto_declare<std::vector<double>>("ki", std::vector<double>{});
    auto_declare<std::vector<double>>("gravity", std::vector<double>{0.0, 0.0, -9.81});
    auto_declare<double>("effort_limit_scale", 1.0);
    auto_declare<double>("integral_limit", 0.2);
    auto_declare<std::string>("robot_description", "");
    auto_declare<std::string>("robot_description_topic", "robot_description");
    auto_declare<double>("robot_description_timeout", 20.0);
    auto_declare<int>("state_publish_decimation", 10);
  } catch (const std::exception & e) {
    fprintf(stderr, "Exception during init: %s\n", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

InterfaceConfiguration ComputedTorqueController::command_interface_configuration() const
{
  InterfaceConfiguration config{interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & joint : joint_names_) {
    config.names.push_back(joint + "/" + hardware_interface::HW_IF_EFFORT);
  }
  return config;
}

InterfaceConfiguration ComputedTorqueController::state_interface_configuration() const
{
  // Order: all positions first, then all velocities.
  InterfaceConfiguration config{interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & joint : joint_names_) {
    config.names.push_back(joint + "/" + hardware_interface::HW_IF_POSITION);
  }
  for (const auto & joint : joint_names_) {
    config.names.push_back(joint + "/" + hardware_interface::HW_IF_VELOCITY);
  }
  return config;
}

bool ComputedTorqueController::read_robot_description(std::string & urdf)
{
  urdf = get_node()->get_parameter("robot_description").as_string();
  if (!urdf.empty()) {
    return true;
  }
  // Humble controllers do not receive the URDF, so read the latched topic published by
  // robot_state_publisher with a private node + executor (safe inside on_configure).
  const auto topic = get_node()->get_parameter("robot_description_topic").as_string();
  const double timeout = get_node()->get_parameter("robot_description_timeout").as_double();
  auto options = rclcpp::NodeOptions()
    .use_global_arguments(false)
    .start_parameter_services(false)
    .start_parameter_event_publisher(false);
  auto reader = std::make_shared<rclcpp::Node>(
    std::string(get_node()->get_name()) + "_description_reader", get_node()->get_namespace(),
    options);
  std::string received;
  auto sub = reader->create_subscription<std_msgs::msg::String>(
    topic, rclcpp::QoS(1).transient_local().reliable(),
    [&received](const std_msgs::msg::String::SharedPtr msg) {received = msg->data;});
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(reader);
  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::duration<double>(timeout);
  while (received.empty() && rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
    executor.spin_some(std::chrono::milliseconds(100));
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  executor.remove_node(reader);
  urdf = received;
  return !urdf.empty();
}

CallbackReturn ComputedTorqueController::on_configure(const rclcpp_lifecycle::State &)
{
  auto node = get_node();
  joint_names_ = node->get_parameter("joints").as_string_array();
  n_ = joint_names_.size();
  if (n_ == 0) {
    RCLCPP_ERROR(node->get_logger(), "Parameter 'joints' is empty");
    return CallbackReturn::ERROR;
  }

  auto gain = [&](const std::string & name, Eigen::VectorXd & out) {
      auto v = node->get_parameter(name).as_double_array();
      if (v.size() == 1) {v.assign(n_, v[0]);}
      if (v.empty()) {v.assign(n_, 0.0);}
      if (v.size() != n_) {
        RCLCPP_ERROR(node->get_logger(), "Parameter '%s' needs %zu values", name.c_str(), n_);
        return false;
      }
      out = to_eigen(v);
      return true;
    };
  if (!gain("kp", kp_) || !gain("kd", kd_) || !gain("ki", ki_)) {
    return CallbackReturn::ERROR;
  }

  std::string urdf;
  if (!read_robot_description(urdf)) {
    RCLCPP_ERROR(node->get_logger(), "No robot_description received");
    return CallbackReturn::ERROR;
  }
  std::vector<JointLimits> limits;
  std::string error;
  if (!build_chain(
      urdf, node->get_parameter("base_link").as_string(),
      node->get_parameter("tip_link").as_string(), chain_, limits, error))
  {
    RCLCPP_ERROR(node->get_logger(), "KDL model: %s", error.c_str());
    return CallbackReturn::ERROR;
  }
  const auto chain_joints = chain_joint_names(chain_);
  if (chain_joints != joint_names_) {
    RCLCPP_ERROR(
      node->get_logger(), "The 'joints' parameter does not match the KDL chain joints");
    return CallbackReturn::ERROR;
  }

  const double scale = node->get_parameter("effort_limit_scale").as_double();
  effort_limit_.resize(n_);
  for (std::size_t i = 0; i < n_; ++i) {
    effort_limit_[i] = scale * limits[i].effort;
  }

  const auto g = node->get_parameter("gravity").as_double_array();
  if (g.size() != 3) {
    RCLCPP_ERROR(node->get_logger(), "Parameter 'gravity' needs 3 values");
    return CallbackReturn::ERROR;
  }
  dyn_ = std::make_unique<KDL::ChainDynParam>(chain_, KDL::Vector(g[0], g[1], g[2]));
  q_kdl_.resize(n_);
  qd_kdl_.resize(n_);
  coriolis_kdl_.resize(n_);
  gravity_kdl_.resize(n_);
  mass_kdl_.resize(n_);
  integral_ = Eigen::VectorXd::Zero(n_);
  hold_q_ = Eigen::VectorXd::Zero(n_);

  integral_limit_ = node->get_parameter("integral_limit").as_double();
  publish_decimation_ = std::max<int>(1, node->get_parameter("state_publish_decimation").as_int());

  trajectory_sub_ = node->create_subscription<trajectory_msgs::msg::JointTrajectory>(
    "~/joint_trajectory", rclcpp::SystemDefaultsQoS(),
    std::bind(&ComputedTorqueController::trajectory_callback, this, std::placeholders::_1));
  state_pub_ = node->create_publisher<StateMsg>("~/state", rclcpp::SystemDefaultsQoS());
  rt_state_pub_ = std::make_unique<realtime_tools::RealtimePublisher<StateMsg>>(state_pub_);
  rt_state_pub_->lock();
  auto & msg = rt_state_pub_->msg_;
  msg.joint_names = joint_names_;
  for (auto * p : {&msg.desired, &msg.actual, &msg.error}) {
    p->positions.assign(n_, 0.0);
    p->velocities.assign(n_, 0.0);
    p->accelerations.assign(n_, 0.0);
    p->effort.assign(n_, 0.0);
  }
  rt_state_pub_->unlock();

  RCLCPP_INFO(
    node->get_logger(), "Computed-torque controller configured on %zu joints (%u segments)",
    n_, chain_.getNrOfSegments());
  return CallbackReturn::SUCCESS;
}

CallbackReturn ComputedTorqueController::on_activate(const rclcpp_lifecycle::State &)
{
  if (command_interfaces_.size() != n_ || state_interfaces_.size() != 2 * n_) {
    RCLCPP_ERROR(get_node()->get_logger(), "Unexpected number of loaned interfaces");
    return CallbackReturn::ERROR;
  }
  for (std::size_t i = 0; i < n_; ++i) {
    hold_q_[i] = state_interfaces_[i].get_value();
  }
  integral_.setZero();
  active_reference_.reset();
  reference_buffer_.writeFromNonRT(std::shared_ptr<JointReference>());
  reference_started_ = false;
  RCLCPP_INFO(get_node()->get_logger(), "Holding the current configuration");
  return CallbackReturn::SUCCESS;
}

CallbackReturn ComputedTorqueController::on_deactivate(const rclcpp_lifecycle::State &)
{
  for (auto & cmd : command_interfaces_) {
    cmd.set_value(0.0);
  }
  return CallbackReturn::SUCCESS;
}

void ComputedTorqueController::trajectory_callback(
  const trajectory_msgs::msg::JointTrajectory::SharedPtr msg)
{
  if (msg->points.empty()) {
    RCLCPP_WARN(get_node()->get_logger(), "Ignoring an empty trajectory");
    return;
  }
  // Map message joint order to the controller joint order.
  std::vector<std::size_t> index(n_);
  if (msg->joint_names.empty()) {
    for (std::size_t i = 0; i < n_; ++i) {index[i] = i;}
  } else {
    for (std::size_t i = 0; i < n_; ++i) {
      auto it = std::find(msg->joint_names.begin(), msg->joint_names.end(), joint_names_[i]);
      if (it == msg->joint_names.end()) {
        RCLCPP_ERROR(
          get_node()->get_logger(), "Trajectory misses joint '%s'", joint_names_[i].c_str());
        return;
      }
      index[i] = static_cast<std::size_t>(std::distance(msg->joint_names.begin(), it));
    }
  }

  auto ref = std::make_shared<JointReference>();
  double last_t = -1.0;
  for (const auto & point : msg->points) {
    if (point.positions.size() < msg->joint_names.size() || point.positions.size() < n_) {
      RCLCPP_ERROR(get_node()->get_logger(), "Trajectory point without all positions");
      return;
    }
    TrajectorySample s;
    s.t = rclcpp::Duration(point.time_from_start).seconds();
    if (s.t <= last_t) {
      RCLCPP_ERROR(get_node()->get_logger(), "Trajectory times must be strictly increasing");
      return;
    }
    last_t = s.t;
    s.q = Eigen::VectorXd::Zero(n_);
    s.qd = Eigen::VectorXd::Zero(n_);
    s.qdd = Eigen::VectorXd::Zero(n_);
    for (std::size_t i = 0; i < n_; ++i) {
      s.q[i] = point.positions[index[i]];
      if (point.velocities.size() > index[i]) {s.qd[i] = point.velocities[index[i]];}
      if (point.accelerations.size() > index[i]) {s.qdd[i] = point.accelerations[index[i]];}
    }
    ref->samples.push_back(std::move(s));
  }
  reference_buffer_.writeFromNonRT(ref);
  RCLCPP_INFO(
    get_node()->get_logger(), "New trajectory: %zu points, %.2f s", ref->samples.size(), last_t);
}

void ComputedTorqueController::sample_reference(
  double t, Eigen::VectorXd & q, Eigen::VectorXd & qd, Eigen::VectorXd & qdd)
{
  const auto & s = active_reference_->samples;
  if (t <= s.front().t) {
    q = s.front().q; qd = s.front().qd; qdd = s.front().qdd;
    return;
  }
  if (t >= s.back().t) {
    q = s.back().q; qd.setZero(); qdd.setZero();
    return;
  }
  // Linear search is fine: trajectories have a few hundred samples at most, but keep
  // it cheap by starting from the previous segment.
  std::size_t & k = segment_;
  if (k >= s.size() - 1 || s[k].t > t) {k = 0;}
  while (k + 1 < s.size() - 1 && s[k + 1].t <= t) {++k;}
  const auto & a = s[k];
  const auto & b = s[k + 1];
  const double h = b.t - a.t;
  const double tau = t - a.t;
  for (Eigen::Index i = 0; i < q.size(); ++i) {
    quintic(a.q[i], a.qd[i], a.qdd[i], b.q[i], b.qd[i], b.qdd[i], h, tau, q[i], qd[i], qdd[i]);
  }
}

controller_interface::return_type ComputedTorqueController::update(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  // New reference from the planner?
  auto latest = *reference_buffer_.readFromRT();
  if (latest && latest != active_reference_) {
    active_reference_ = latest;
    reference_start_ = time;
    reference_started_ = true;
    segment_ = 0;
    integral_.setZero();
  }

  Eigen::VectorXd q(n_), qd(n_);
  for (std::size_t i = 0; i < n_; ++i) {
    q[i] = state_interfaces_[i].get_value();
    qd[i] = state_interfaces_[n_ + i].get_value();
  }
  if (!q.allFinite() || !qd.allFinite()) {
    return controller_interface::return_type::OK;  // state not ready yet
  }

  Eigen::VectorXd q_d = hold_q_, qd_d = Eigen::VectorXd::Zero(n_), qdd_d = Eigen::VectorXd::Zero(n_);
  if (active_reference_ && reference_started_) {
    sample_reference((time - reference_start_).seconds(), q_d, qd_d, qdd_d);
    if ((time - reference_start_).seconds() >= active_reference_->samples.back().t) {
      hold_q_ = active_reference_->samples.back().q;  // keep the final pose
    }
  }

  const Eigen::VectorXd e = q_d - q;
  const Eigen::VectorXd ed = qd_d - qd;
  const double dt = period.seconds();
  if (dt > 0.0 && ki_.cwiseAbs().maxCoeff() > 0.0) {
    integral_ = (integral_ + e * dt).cwiseMax(-integral_limit_).cwiseMin(integral_limit_);
  }

  // Inverse dynamics with KDL.
  for (std::size_t i = 0; i < n_; ++i) {
    q_kdl_(i) = q[i];
    qd_kdl_(i) = qd[i];
  }
  dyn_->JntToMass(q_kdl_, mass_kdl_);
  dyn_->JntToCoriolis(q_kdl_, qd_kdl_, coriolis_kdl_);
  dyn_->JntToGravity(q_kdl_, gravity_kdl_);

  const Eigen::VectorXd y = qdd_d + kd_.cwiseProduct(ed) + kp_.cwiseProduct(e) +
    ki_.cwiseProduct(integral_);
  Eigen::VectorXd tau = mass_kdl_.data * y + coriolis_kdl_.data + gravity_kdl_.data;
  tau = tau.cwiseMax(-effort_limit_).cwiseMin(effort_limit_);

  for (std::size_t i = 0; i < n_; ++i) {
    command_interfaces_[i].set_value(tau[i]);
  }

  if (++cycle_ >= publish_decimation_ && rt_state_pub_ && rt_state_pub_->trylock()) {
    cycle_ = 0;
    auto & msg = rt_state_pub_->msg_;
    msg.header.stamp = time;
    for (std::size_t i = 0; i < n_; ++i) {
      msg.desired.positions[i] = q_d[i];
      msg.desired.velocities[i] = qd_d[i];
      msg.desired.accelerations[i] = qdd_d[i];
      msg.actual.positions[i] = q[i];
      msg.actual.velocities[i] = qd[i];
      msg.actual.effort[i] = tau[i];
      msg.error.positions[i] = e[i];
      msg.error.velocities[i] = ed[i];
    }
    rt_state_pub_->unlockAndPublish();
  }
  return controller_interface::return_type::OK;
}

}  // namespace kuka_control

PLUGINLIB_EXPORT_CLASS(
  kuka_control::ComputedTorqueController, controller_interface::ControllerInterface)
