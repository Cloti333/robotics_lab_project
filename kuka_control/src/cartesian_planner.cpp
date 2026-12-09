// Cartesian planner: action server that moves the TCP along a straight line.
//
// For each goal it builds a straight-line position path with SLERP orientation, applies
// a quintic (or trapezoidal) time law s(t), and converts every sample to joint space:
//   q    : KDL Levenberg-Marquardt IK, seeded with the previous sample
//   qd   = J(q)^-1 [v; w]
//   qdd  = J(q)^-1 ([a; alpha] - Jdot(q, qd) qd)
// The joint trajectory (q, qd, qdd) is sent to the computed-torque controller, which
// interpolates it at 1 kHz. Feedback and the final error come from forward kinematics
// of the measured joint states.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Dense>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainiksolverpos_lma.hpp>
#include <kdl/chainjnttojacdotsolver.hpp>
#include <kdl/chainjnttojacsolver.hpp>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "kuka_control/kdl_model.hpp"
#include "kuka_interfaces/action/move_to_pose.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

namespace kuka_control
{

using MoveToPose = kuka_interfaces::action::MoveToPose;
using GoalHandle = rclcpp_action::ServerGoalHandle<MoveToPose>;

namespace
{

Eigen::Vector3d to_eigen(const KDL::Vector & v) {return {v.x(), v.y(), v.z()};}
KDL::Vector to_kdl(const Eigen::Vector3d & v) {return {v.x(), v.y(), v.z()};}

Eigen::Matrix3d to_eigen(const KDL::Rotation & r)
{
  Eigen::Matrix3d m;
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {m(i, j) = r(i, j);}
  }
  return m;
}

KDL::Rotation to_kdl(const Eigen::Matrix3d & m)
{
  return KDL::Rotation(
    m(0, 0), m(0, 1), m(0, 2), m(1, 0), m(1, 1), m(1, 2), m(2, 0), m(2, 1), m(2, 2));
}

// Damped least-squares solve of J x = b (robust close to singularities).
Eigen::VectorXd dls_solve(const Eigen::MatrixXd & J, const Eigen::VectorXd & b, double lambda)
{
  const Eigen::MatrixXd JJt = J * J.transpose() +
    lambda * lambda * Eigen::MatrixXd::Identity(J.rows(), J.rows());
  return J.transpose() * JJt.ldlt().solve(b);
}

}  // namespace

class CartesianPlanner : public rclcpp::Node
{
public:
  CartesianPlanner()
  : Node("cartesian_planner")
  {
    declare_parameter<std::string>("robot_description", "");
    declare_parameter<std::string>("base_link", "base_link");
    declare_parameter<std::string>("tip_link", "tcp");
    declare_parameter<std::string>("trajectory_topic", "/arm_controller/joint_trajectory");
    declare_parameter<std::string>("joint_states_topic", "/joint_states");
    declare_parameter<std::string>("time_law", "quintic");  // quintic | trapezoidal
    declare_parameter<double>("trapezoid_acc_fraction", 0.25);
    declare_parameter<double>("max_linear_speed", 0.15);     // m/s
    declare_parameter<double>("max_angular_speed", 0.4);     // rad/s
    declare_parameter<double>("min_duration", 1.0);          // s
    declare_parameter<double>("sample_period", 0.01);        // s
    declare_parameter<double>("settle_time", 0.6);           // s after the trajectory
    declare_parameter<double>("goal_position_tolerance", 0.01);
    declare_parameter<double>("goal_orientation_tolerance", 0.05);
    declare_parameter<double>("max_joint_step", 0.15);       // rad per sample (branch flips)
    declare_parameter<double>("dls_damping", 0.01);

    std::string error;
    std::vector<JointLimits> limits;
    if (!build_chain(
        get_parameter("robot_description").as_string(),
        get_parameter("base_link").as_string(), get_parameter("tip_link").as_string(),
        chain_, limits, error))
    {
      throw std::runtime_error("cartesian_planner: " + error);
    }
    joint_names_ = chain_joint_names(chain_);
    limits_ = limits;
    n_ = joint_names_.size();
    fk_ = std::make_unique<KDL::ChainFkSolverPos_recursive>(chain_);
    jac_ = std::make_unique<KDL::ChainJntToJacSolver>(chain_);
    jacdot_ = std::make_unique<KDL::ChainJntToJacDotSolver>(chain_);
    ik_ = std::make_unique<KDL::ChainIkSolverPos_LMA>(chain_, 1e-6, 500, 1e-12);

    traj_pub_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
      get_parameter("trajectory_topic").as_string(), 10);
    path_pub_ = create_publisher<nav_msgs::msg::Path>("~/planned_path", rclcpp::QoS(1).transient_local());
    tcp_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("~/tcp_pose", 10);
    js_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      get_parameter("joint_states_topic").as_string(), rclcpp::SensorDataQoS(),
      std::bind(&CartesianPlanner::joint_state_callback, this, std::placeholders::_1));

    server_ = rclcpp_action::create_server<MoveToPose>(
      this, "move_to_pose",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const MoveToPose::Goal>) {
        return busy_ ? rclcpp_action::GoalResponse::REJECT :
        rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](const std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](const std::shared_ptr<GoalHandle> goal) {
        busy_ = true;
        std::thread([this, goal]() {execute(goal); busy_ = false;}).detach();
      });

    RCLCPP_INFO(
      get_logger(), "Cartesian planner ready: %zu joints, %s -> %s", n_,
      get_parameter("base_link").as_string().c_str(), get_parameter("tip_link").as_string().c_str());
  }

private:
  void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    KDL::JntArray q(n_);
    for (std::size_t i = 0; i < n_; ++i) {
      auto it = std::find(msg->name.begin(), msg->name.end(), joint_names_[i]);
      if (it == msg->name.end()) {return;}
      q(i) = msg->position[std::distance(msg->name.begin(), it)];
    }
    KDL::Frame tcp;
    fk_->JntToCart(q, tcp);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      q_ = q;
      have_q_ = true;
    }
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = msg->header.stamp;
    pose.header.frame_id = get_parameter("base_link").as_string();
    pose.pose.position.x = tcp.p.x();
    pose.pose.position.y = tcp.p.y();
    pose.pose.position.z = tcp.p.z();
    tcp.M.GetQuaternion(
      pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z,
      pose.pose.orientation.w);
    tcp_pub_->publish(pose);
  }

  bool current_q(KDL::JntArray & q)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!have_q_) {return false;}
    q = q_;
    return true;
  }

  // Normalized time law: s, ds/dt, d2s/dt2 at time t for total duration T.
  void time_law(double t, double T, double & s, double & sd, double & sdd) const
  {
    t = std::clamp(t, 0.0, T);
    if (get_parameter("time_law").as_string() == "trapezoidal") {
      const double tc = std::clamp(get_parameter("trapezoid_acc_fraction").as_double(), 0.05, 0.5) * T;
      const double acc = 1.0 / (tc * (T - tc));
      if (t <= tc) {
        s = 0.5 * acc * t * t; sd = acc * t; sdd = acc;
      } else if (t <= T - tc) {
        s = acc * tc * (t - 0.5 * tc); sd = acc * tc; sdd = 0.0;
      } else {
        const double r = T - t;
        s = 1.0 - 0.5 * acc * r * r; sd = acc * r; sdd = -acc;
      }
      return;
    }
    const double tau = t / T;
    s = tau * tau * tau * (10.0 - 15.0 * tau + 6.0 * tau * tau);
    sd = 30.0 * tau * tau * (1.0 - tau) * (1.0 - tau) / T;
    sdd = 60.0 * tau * (1.0 - tau) * (1.0 - 2.0 * tau) / (T * T);
  }

  void abort(const std::shared_ptr<GoalHandle> & goal, const std::string & why)
  {
    auto result = std::make_shared<MoveToPose::Result>();
    result->success = false;
    result->message = why;
    RCLCPP_WARN(get_logger(), "Goal aborted: %s", why.c_str());
    goal->abort(result);
  }

  void send_hold(const KDL::JntArray & q)
  {
    trajectory_msgs::msg::JointTrajectory traj;
    traj.joint_names = joint_names_;
    trajectory_msgs::msg::JointTrajectoryPoint p;
    p.positions.assign(q.data.data(), q.data.data() + n_);
    p.velocities.assign(n_, 0.0);
    p.accelerations.assign(n_, 0.0);
    traj.points.push_back(p);
    traj_pub_->publish(traj);
  }

  void execute(const std::shared_ptr<GoalHandle> goal_handle)
  {
    const auto goal = goal_handle->get_goal();
    const std::string base = get_parameter("base_link").as_string();
    if (!goal->target.header.frame_id.empty() && goal->target.header.frame_id != base &&
      goal->target.header.frame_id != "world")
    {
      return abort(goal_handle, "target frame must be '" + base + "' (or world)");
    }

    KDL::JntArray q0(n_);
    if (!current_q(q0)) {return abort(goal_handle, "no joint states received");}

    KDL::Frame start;
    fk_->JntToCart(q0, start);
    const auto & tp = goal->target.pose;
    const KDL::Frame target(
      KDL::Rotation::Quaternion(tp.orientation.x, tp.orientation.y, tp.orientation.z, tp.orientation.w),
      KDL::Vector(tp.position.x, tp.position.y, tp.position.z));

    const Eigen::Vector3d p0 = to_eigen(start.p), p1 = to_eigen(target.p);
    const Eigen::Vector3d dp = p1 - p0;
    const Eigen::Matrix3d R0 = to_eigen(start.M), R1 = to_eigen(target.M);
    const Eigen::AngleAxisd rel(R0.transpose() * R1);  // rotation expressed in the start frame
    const double angle = rel.angle();
    const Eigen::Vector3d axis_base = R0 * rel.axis();

    double T = goal->duration;
    if (T <= 0.0) {
      // Quintic peak speed is 1.875 * mean speed.
      T = std::max(
        {get_parameter("min_duration").as_double(),
          1.875 * dp.norm() / get_parameter("max_linear_speed").as_double(),
          1.875 * angle / get_parameter("max_angular_speed").as_double()});
    }
    const double dt = get_parameter("sample_period").as_double();
    const std::size_t steps = static_cast<std::size_t>(std::ceil(T / dt));
    const double max_step = get_parameter("max_joint_step").as_double();
    const double lambda = get_parameter("dls_damping").as_double();

    trajectory_msgs::msg::JointTrajectory traj;
    traj.joint_names = joint_names_;
    nav_msgs::msg::Path path;
    path.header.frame_id = base;
    path.header.stamp = now();

    KDL::JntArray q_prev = q0, q(n_);
    KDL::Jacobian J(n_);
    for (std::size_t k = 0; k <= steps; ++k) {
      const double t = std::min(T, k * dt);
      double s, sd, sdd;
      time_law(t, T, s, sd, sdd);

      const Eigen::Vector3d p = p0 + s * dp;
      const Eigen::Matrix3d R = R0 * Eigen::AngleAxisd(s * angle, rel.axis()).toRotationMatrix();
      Eigen::VectorXd xd(6), xdd(6);
      xd << sd * dp, sd * angle * axis_base;
      xdd << sdd * dp, sdd * angle * axis_base;

      const KDL::Frame frame(to_kdl(R), to_kdl(p));
      if (k == 0) {
        q = q0;  // start exactly from the measured configuration
      } else if (ik_->CartToJnt(q_prev, frame, q) < 0) {
        return abort(goal_handle, "IK failed at t=" + std::to_string(t));
      }
      KDL::Frame check;
      fk_->JntToCart(q, check);
      if (k > 0 && (check.p - frame.p).Norm() > 1e-3) {
        return abort(goal_handle, "target not reachable (IK residual) at t=" + std::to_string(t));
      }
      for (std::size_t i = 0; i < n_; ++i) {
        if (q(i) < limits_[i].lower || q(i) > limits_[i].upper) {
          return abort(goal_handle, "joint limit of " + joint_names_[i] + " at t=" + std::to_string(t));
        }
        if (std::abs(q(i) - q_prev(i)) > max_step) {
          return abort(goal_handle, "IK branch jump on " + joint_names_[i]);
        }
      }

      jac_->JntToJac(q, J);
      const Eigen::VectorXd qd = dls_solve(J.data, xd, lambda);
      KDL::JntArrayVel qqd(q);
      qqd.qdot.data = qd;
      KDL::Twist jdot_qdot;
      jacdot_->JntToJacDot(qqd, jdot_qdot);
      Eigen::VectorXd bias(6);
      bias << jdot_qdot.vel.x(), jdot_qdot.vel.y(), jdot_qdot.vel.z(),
        jdot_qdot.rot.x(), jdot_qdot.rot.y(), jdot_qdot.rot.z();
      const Eigen::VectorXd qdd = dls_solve(J.data, xdd - bias, lambda);

      trajectory_msgs::msg::JointTrajectoryPoint point;
      point.positions.assign(q.data.data(), q.data.data() + n_);
      point.velocities.assign(qd.data(), qd.data() + n_);
      point.accelerations.assign(qdd.data(), qdd.data() + n_);
      point.time_from_start = rclcpp::Duration::from_seconds(t);
      traj.points.push_back(point);

      if (k % 5 == 0 || k == steps) {
        geometry_msgs::msg::PoseStamped ps;
        ps.header = path.header;
        ps.pose.position.x = p.x(); ps.pose.position.y = p.y(); ps.pose.position.z = p.z();
        const Eigen::Quaterniond quat(R);
        ps.pose.orientation.x = quat.x(); ps.pose.orientation.y = quat.y();
        ps.pose.orientation.z = quat.z(); ps.pose.orientation.w = quat.w();
        path.poses.push_back(ps);
      }
      q_prev = q;
      if (t >= T) {break;}
    }

    path_pub_->publish(path);
    traj_pub_->publish(traj);
    RCLCPP_INFO(
      get_logger(), "Executing a %.3f m / %.2f rad Cartesian move in %.2f s (%zu samples)",
      dp.norm(), angle, T, traj.points.size());

    // Monitor execution with forward kinematics of the measured joints.
    const auto start_time = now();
    const double settle = get_parameter("settle_time").as_double();
    auto feedback = std::make_shared<MoveToPose::Feedback>();
    while (rclcpp::ok()) {
      const double elapsed = (now() - start_time).seconds();
      if (goal_handle->is_canceling()) {
        KDL::JntArray qc(n_);
        if (current_q(qc)) {send_hold(qc);}
        auto result = std::make_shared<MoveToPose::Result>();
        result->success = false;
        result->message = "canceled";
        goal_handle->canceled(result);
        return;
      }
      double s, sd, sdd;
      time_law(elapsed, T, s, sd, sdd);
      KDL::JntArray qm(n_);
      current_q(qm);
      KDL::Frame meas;
      fk_->JntToCart(qm, meas);
      feedback->progress = std::clamp(elapsed / T, 0.0, 1.0);
      feedback->position_error = (to_eigen(meas.p) - (p0 + s * dp)).norm();
      goal_handle->publish_feedback(feedback);
      if (elapsed >= T + settle) {break;}
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    KDL::JntArray qf(n_);
    current_q(qf);
    KDL::Frame final_pose;
    fk_->JntToCart(qf, final_pose);
    auto result = std::make_shared<MoveToPose::Result>();
    result->position_error = (final_pose.p - target.p).Norm();
    result->orientation_error =
      Eigen::AngleAxisd(to_eigen(final_pose.M).transpose() * R1).angle();
    result->success =
      result->position_error <= get_parameter("goal_position_tolerance").as_double() &&
      result->orientation_error <= get_parameter("goal_orientation_tolerance").as_double();
    result->message = result->success ? "reached" : "tolerance not met";
    RCLCPP_INFO(
      get_logger(), "Move finished: %s (position error %.4f m, orientation error %.4f rad)",
      result->message.c_str(), result->position_error, result->orientation_error);
    if (result->success) {
      goal_handle->succeed(result);
    } else {
      goal_handle->abort(result);
    }
  }

  KDL::Chain chain_;
  std::vector<std::string> joint_names_;
  std::vector<JointLimits> limits_;
  std::size_t n_{0};
  std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_;
  std::unique_ptr<KDL::ChainJntToJacSolver> jac_;
  std::unique_ptr<KDL::ChainJntToJacDotSolver> jacdot_;
  std::unique_ptr<KDL::ChainIkSolverPos_LMA> ik_;

  std::mutex mutex_;
  KDL::JntArray q_;
  bool have_q_{false};
  std::atomic<bool> busy_{false};

  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr traj_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr tcp_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
  rclcpp_action::Server<MoveToPose>::SharedPtr server_;
};

}  // namespace kuka_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<kuka_control::CartesianPlanner>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
