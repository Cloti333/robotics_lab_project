// Cascaded flight controller of the quadcopter, without ROS (tested in test/test_controller.cpp).
//
//   wanted velocity -> [velocity PI] -> acceleration -> direction and size of the thrust
//                   -> [attitude P]  -> turning rate
//                   -> [rate PI]     -> torques -> [mixer] -> speed of the four rotors
//
// Every loop is several times faster than the one before it. Inputs: the drone's own estimate
// and its gyroscope. World: z up. Body: x forward, y left, z up.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>

#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace drone_control
{
using Eigen::Matrix3d;
using Eigen::Vector3d;
using Eigen::Vector4d;

constexpr double GRAVITY = 9.8;

struct Config
{
  // The drone, from quadcopter_macro.xacro
  double mass = 1.19;
  Vector3d inertia{0.0098, 0.0112, 0.0200};
  double motor_radius = 0.2365, motor_constant = 8.54858e-06, moment_constant = 0.016;
  double max_speed = 1000.0, min_speed = 150.0;  // rotor [rad/s]
  // Gains
  Vector3d kv{3.0, 3.0, 4.0}, kvi{0.8, 0.8, 2.0};  // velocity [1/s], [1/s^2]
  double max_acc_xy = 3.5, max_acc_z = 4.0, max_tilt = 0.45;  // m/s^2, rad
  Vector3d ka{8.0, 8.0, 3.0};                      // attitude [1/s]
  double max_rate = 3.5, max_yaw_rate = 1.5;       // rad/s
  Vector3d kr{22.0, 22.0, 10.0}, kri{40.0, 40.0, 10.0};  // rate [1/s], [1/s^2]
};

struct Output
{
  Vector4d rotors = Vector4d::Zero();  // rad/s
  bool saturated = false;
};

class Controller
{
public:
  explicit Controller(const Config & c = Config())
  : c_(c)
  {
    // Rotors 0 front right and 1 back left turn ccw, 2 front left and 3 back right cw
    const std::array<double, 4> angle{-M_PI / 4, 3 * M_PI / 4, M_PI / 4, -3 * M_PI / 4};
    const std::array<double, 4> turn{1, 1, -1, -1};
    Eigen::Matrix4d m;
    for (int i = 0; i < 4; ++i) {
      m(0, i) = 1.0;                                         // thrust
      m(1, i) = c.motor_radius * std::sin(angle[i]);         // torque x = y F
      m(2, i) = -c.motor_radius * std::cos(angle[i]);        // torque y = -x F
      m(3, i) = -turn[i] * c.moment_constant;                // the air turns the body back
    }
    mix_ = m;
    unmix_ = m.inverse();
  }

  const Eigen::Matrix4d & mixer() const {return mix_;}
  const Config & config() const {return c_;}

  void reset()
  {
    vel_i_.setZero();
    rate_i_.setZero();
  }

  // wanted: velocity in the world frame; velocity: the estimate. Call at the estimate's pace.
  void velocity(const Vector3d & wanted, const Vector3d & velocity, double dt)
  {
    const Vector3d e = wanted - velocity;
    Vector3d a = c_.kv.cwiseProduct(e) + vel_i_;
    const double xy = a.head<2>().norm();
    const bool full_xy = xy > c_.max_acc_xy, full_z = std::abs(a.z()) > c_.max_acc_z;
    if (full_xy) {a.head<2>() *= c_.max_acc_xy / xy;}
    a.z() = std::clamp(a.z(), -c_.max_acc_z, c_.max_acc_z);
    // Integrate only within the limits, or it would overshoot after a long acceleration
    if (!full_xy) {vel_i_.head<2>() += c_.kvi.head<2>().cwiseProduct(e.head<2>()) * dt;}
    if (!full_z) {vel_i_.z() += c_.kvi.z() * e.z() * dt;}
    vel_i_ = vel_i_.cwiseMax(-2.0).cwiseMin(2.0);
    acc_ = a;
  }

  // Level, and a thrust of `share` of the weight: what is left without an estimate.
  void level(double share) {acc_ = Vector3d(0, 0, (share - 1.0) * GRAVITY);}

  // rot: body -> world; rate: gyroscope without its bias; yaw_rate: wanted. At the gyro's pace.
  Output attitude(const Matrix3d & rot, const Vector3d & rate, double yaw_rate, double dt)
  {
    Vector3d f = acc_ + Vector3d(0, 0, GRAVITY);
    const double tilt = std::atan2(f.head<2>().norm(), f.z());
    if (tilt > c_.max_tilt) {f.head<2>() *= std::tan(c_.max_tilt) / std::tan(tilt);}
    const Vector3d up = rot.col(2);
    // Enough thrust to carry the weight while it leans, not more than 30 % extra
    const double thrust = std::max(
      0.1 * c_.mass * GRAVITY,
      c_.mass * f.norm() * std::clamp(up.dot(f.normalized()), 0.5, 1.0));
    // Shortest turn that points the body's z axis along f, in the body frame
    const Vector3d wanted = rot.transpose() * f.normalized();
    Vector3d axis = Vector3d::UnitZ().cross(wanted);
    const double s = axis.norm(), angle = std::atan2(s, wanted.z());
    if (s > 1e-6) {axis *= angle / s;} else {axis.setZero();}
    Vector3d w = c_.ka.cwiseProduct(axis);
    const double lean = w.head<2>().norm();
    if (lean > c_.max_rate) {w.head<2>() *= c_.max_rate / lean;}
    w += std::clamp(yaw_rate, -c_.max_yaw_rate, c_.max_yaw_rate) * rot.row(2).transpose();

    const Vector3d e = w - rate;
    const Vector3d j = c_.inertia;
    Vector3d torque = j.cwiseProduct(c_.kr.cwiseProduct(e) + rate_i_) + rate.cross(j.cwiseProduct(rate));
    Output out = mix(thrust, torque);
    if (!out.saturated) {
      rate_i_ += c_.kri.cwiseProduct(e) * dt;
      rate_i_ = rate_i_.cwiseMax(-15.0).cwiseMin(15.0);
    }
    return out;
  }

private:
  // Roll and pitch keep the drone in the air: if a rotor is at its limit, first yaw gives way,
  // then the height.
  Output mix(double thrust, Vector3d torque) const
  {
    const double lo = c_.motor_constant * c_.min_speed * c_.min_speed;
    const double hi = c_.motor_constant * c_.max_speed * c_.max_speed;
    Output out;
    Vector4d f = unmix_ * Vector4d(thrust, torque.x(), torque.y(), torque.z());
    if (f.minCoeff() < lo || f.maxCoeff() > hi) {
      out.saturated = true;
      f = unmix_ * Vector4d(thrust, torque.x(), torque.y(), 0.3 * torque.z());
      const double shift = f.maxCoeff() > hi ? hi - f.maxCoeff() :
        (f.minCoeff() < lo ? lo - f.minCoeff() : 0.0);
      f.array() += shift;
    }
    f = f.cwiseMax(lo).cwiseMin(hi);
    out.rotors = (f / c_.motor_constant).cwiseSqrt();
    return out;
  }

  Config c_;
  Eigen::Matrix4d mix_, unmix_;
  Vector3d vel_i_ = Vector3d::Zero(), rate_i_ = Vector3d::Zero(), acc_ = Vector3d::Zero();
};
}  // namespace drone_control
