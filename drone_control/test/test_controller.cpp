// The controller flies a small physics model: rigid body, motors with the time constants of the
// Gazebo plugin, rotor drag, centre of mass 4 mm behind the middle, noisy and late sensors.
#include <gtest/gtest.h>

#include <deque>
#include <random>

#include "drone_control/controller.hpp"

using namespace drone_control;

struct Drone
{
  Config c;
  double mass = 1.19, delay = 0.008, imu_dt = 0.004, est_dt = 0.016;
  Vector3d com{-0.004, 0, 0.005};
  Vector3d p = Vector3d::Zero(), v = Vector3d::Zero(), w = Vector3d::Zero();
  Matrix3d r = Matrix3d::Identity();
  Vector4d rotors = Vector4d::Constant(584.0), command = Vector4d::Constant(584.0);
  std::deque<std::pair<double, Vector4d>> late;
  std::mt19937 rng{1};
  double t = 0, max_tilt = 0;
  Vector3d ev = Vector3d::Zero();

  double noise(double s) {return std::normal_distribution<double>(0, s)(rng);}
  Vector3d noise3(double s) {return {noise(s), noise(s), noise(s)};}

  template<class F>
  void run(Controller & k, double seconds, F wanted, double yaw_rate = 0)
  {
    const double h = 0.001;
    const int imu = std::lround(imu_dt / h), est = std::lround(est_dt / h);
    for (int i = 0; i < std::lround(seconds / h); ++i, t += h) {
      if (i % est == 0) {ev = v + noise3(0.01); k.velocity(wanted(*this), ev, est_dt);}
      if (i % imu == 0) {
        late.emplace_back(t + delay, k.attitude(r, w + noise3(0.002), yaw_rate, imu_dt).rotors);
      }
      while (!late.empty() && late.front().first <= t) {
        command = late.front().second;
        late.pop_front();
      }
      for (int m = 0; m < 4; ++m) {
        const double tc = command[m] > rotors[m] ? 0.0125 : 0.025;
        rotors[m] += (command[m] - rotors[m]) * (1 - std::exp(-h / tc));
      }
      const Vector4d f = c.motor_constant * rotors.cwiseAbs2();
      Vector4d u = k.mixer() * f;
      Vector3d torque = u.tail<3>() - com.cross(Vector3d(0, 0, u[0]));
      const Vector3d drag = -8.06e-5 * rotors.sum() * v;
      const Vector3d a = (r * Vector3d(0, 0, u[0]) + drag) / mass - Vector3d(0, 0, GRAVITY);
      const Vector3d j = c.inertia;
      w += (torque - w.cross(j.cwiseProduct(w))).cwiseQuotient(j) * h;
      v += a * h;
      p += v * h;
      const double n = w.norm() * h;
      if (n > 1e-12) {r = r * Eigen::AngleAxisd(n, w.normalized()).toRotationMatrix();}
      max_tilt = std::max(max_tilt, std::acos(std::clamp(r(2, 2), -1.0, 1.0)));
    }
  }
};

auto hold(Vector3d at)
{
  return [at](Drone & d) -> Vector3d {
           return (1.2 * (at - d.p)).cwiseMax(-1.5).cwiseMin(1.5);
         };
}

TEST(Controller, Hover)
{
  Drone d; Controller k(d.c);
  d.run(k, 8, hold({0, 0, 1}));
  EXPECT_LT((d.p - Vector3d(0, 0, 1)).norm(), 0.03);
  EXPECT_LT(d.v.norm(), 0.03);
}

TEST(Controller, VelocityStep)
{
  Drone d; Controller k(d.c);
  d.run(k, 5, hold({0, 0, 0}));
  double top = 0, reach = -1;
  const double t0 = d.t;
  d.run(k, 4, [&](Drone & x) -> Vector3d {
      top = std::max(top, x.v.x());
      if (reach < 0 && x.v.x() > 1.8) {reach = x.t - t0;}
      return {2, 0, 0};
    });
  printf("step to 2 m/s: 90 %% after %.2f s, top %.2f m/s, tilt %.1f deg, height %.3f m\n",
    reach, top, d.max_tilt * 57.3, d.p.z());
  EXPECT_NEAR(d.v.x(), 2.0, 0.05);
  EXPECT_LT(top, 2.3);
  EXPECT_LT(std::abs(d.p.z()), 0.1);
}

TEST(Controller, HeavierAndLater)
{
  for (double delay : {0.004, 0.012, 0.020}) {
    for (double mass : {1.1, 1.24, 1.4}) {
      Drone d; Controller k(d.c);
      d.mass = mass; d.delay = delay;
      d.run(k, 6, hold({2, -1, 1}));
      d.run(k, 6, hold({0, 0, 1}));
      printf("delay %.0f ms mass %.2f: off %.3f m, speed %.3f, rate %.3f\n", delay * 1e3, mass,
        (d.p - Vector3d(0, 0, 1)).norm(), d.v.norm(), d.w.norm());
      EXPECT_LT((d.p - Vector3d(0, 0, 1)).norm(), 0.05);
      EXPECT_LT(d.w.norm(), 0.15);
    }
  }
}

TEST(Controller, RecoversFromATilt)
{
  Drone d; Controller k(d.c);
  d.r = Eigen::AngleAxisd(0.7, Vector3d(1, 1, 0).normalized()).toRotationMatrix();
  d.run(k, 8, hold({0, 0, 0}), 0.0);
  EXPECT_LT(d.p.norm(), 0.05);
}

TEST(Controller, Yaw)
{
  Drone d; Controller k(d.c);
  d.run(k, 4, hold({0, 0, 0}), 0.5);
  EXPECT_NEAR(d.w.z(), 0.5, 0.05);
  EXPECT_LT(d.p.norm(), 0.05);
}
