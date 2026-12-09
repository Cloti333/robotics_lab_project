// Joint-space inverse dynamics (computed-torque) controller for ros2_control.
//
//   tau = M(q) (qdd_d + Kd (qd_d - qd) + Kp (q_d - q) + Ki int(q_d - q)) + C(q, qd) qd + g(q)
//
// The reference is a trajectory_msgs/JointTrajectory (positions, velocities and
// accelerations) received on ~/joint_trajectory. It is interpolated with quintic
// Hermite polynomials inside the real-time loop, so the planner can send samples at a
// much lower rate than the 1 kHz control loop. Without a trajectory the controller
// holds the configuration measured at activation (gravity compensation + PD).
#pragma once

#include <memory>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <kdl/chain.hpp>
#include <kdl/chaindynparam.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/jntspaceinertiamatrix.hpp>

#include "control_msgs/msg/joint_trajectory_controller_state.hpp"
#include "controller_interface/controller_interface.hpp"
#include "kuka_control/kdl_model.hpp"
#include "rclcpp/rclcpp.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

namespace kuka_control
{

struct TrajectorySample
{
  double t{0.0};
  Eigen::VectorXd q;
  Eigen::VectorXd qd;
  Eigen::VectorXd qdd;
};

struct JointReference
{
  std::vector<TrajectorySample> samples;  // sorted by t, t relative to trajectory start
};

class ComputedTorqueController : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  bool read_robot_description(std::string & urdf);
  void trajectory_callback(const trajectory_msgs::msg::JointTrajectory::SharedPtr msg);
  void sample_reference(double t, Eigen::VectorXd & q, Eigen::VectorXd & qd, Eigen::VectorXd & qdd);

  std::vector<std::string> joint_names_;
  std::size_t n_{0};

  Eigen::VectorXd kp_, kd_, ki_;
  Eigen::VectorXd effort_limit_;
  Eigen::VectorXd integral_;

  KDL::Chain chain_;
  std::unique_ptr<KDL::ChainDynParam> dyn_;
  KDL::JntArray q_kdl_, qd_kdl_, coriolis_kdl_, gravity_kdl_;
  KDL::JntSpaceInertiaMatrix mass_kdl_;

  Eigen::VectorXd hold_q_;  // reference when no trajectory is active

  realtime_tools::RealtimeBuffer<std::shared_ptr<JointReference>> reference_buffer_;
  std::shared_ptr<JointReference> active_reference_;
  rclcpp::Time reference_start_;
  bool reference_started_{false};

  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr trajectory_sub_;

  using StateMsg = control_msgs::msg::JointTrajectoryControllerState;
  rclcpp::Publisher<StateMsg>::SharedPtr state_pub_;
  std::unique_ptr<realtime_tools::RealtimePublisher<StateMsg>> rt_state_pub_;
  int publish_decimation_{10};
  double integral_limit_{0.2};
  std::size_t segment_{0};
  int cycle_{0};
};

}  // namespace kuka_control
