#pragma once
#include <chrono>
#include <cmath>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>
#include "tasks/auto_aim/target.hpp"
#include "tools/math_tools.hpp"

namespace fixture
{
using Clock = std::chrono::steady_clock;
using Time = Clock::time_point;
using namespace std::chrono_literals;
using auto_aim::Target;
inline constexpr double radius = 0.2765;
inline constexpr double drag = 0.01903;
inline void require(bool condition, const std::string & message)
{
  if (!condition) throw std::runtime_error(message);
}
inline void near(double value, double expected, double tolerance, const std::string & message)
{
  require(std::isfinite(value) && std::abs(value - expected) <= tolerance,
          message + ": actual=" + std::to_string(value) + ", expected=" + std::to_string(expected));
}
inline auto_aim::Armor observation(double yaw, double z = 0.3,
                                  Eigen::Vector2d center = {3.0, 0.0})
{
  auto_aim::Armor a(18, 0.99f, cv::Rect(0, 0, 20, 10),
                    {{0, 0}, {20, 0}, {20, 10}, {0, 10}});
  a.name = auto_aim::ArmorName::outpost;
  a.type = auto_aim::ArmorType::small;
  a.priority = auto_aim::ArmorPriority::first;
  a.xyz_in_world = a.xyz_in_gimbal =
    {center[0] - radius * std::cos(yaw), center[1] - radius * std::sin(yaw), z};
  a.ypr_in_world = a.ypr_in_gimbal = {tools::limit_rad(yaw), 0, 0};
  a.ypd_in_world = tools::xyz2ypd(a.xyz_in_world);
  return a;
}
inline Target seed(const auto_aim::Armor & first, Time time)
{
  Eigen::VectorXd covariance = Eigen::VectorXd::Constant(11, 0.1);
  covariance[1] = covariance[3] = 1.0;
  covariance[8] = covariance[9] = covariance[10] = 1e-6;
  return Target(first, time, radius, 3, covariance);
}
inline Target trained(double speed, Time latest, double final_phase = 0.0,
                      double distance = 3.0, bool all_heights = false, int frames = 100)
{
  const Time start = latest - (frames - 1) * 10ms;
  auto sample = [&](int frame, int id) {
    const double angle = final_phase + speed * (frame - frames + 1) * 0.01 + id * 2 * CV_PI / 3;
    const double z[] = {0.3, 0.402, 0.198};
    return observation(angle, z[id], {distance, 0});
  };
  auto target = seed(sample(0, 0), start);
  for (int frame = 0; frame < frames; ++frame) {
    target.predict(start + frame * 10ms);
    for (int id = 0; id < (all_heights ? 3 : 1); ++id) target.update(sample(frame, id));
  }
  // Commit the final height observation without advancing its capture timestamp.
  target.predict(latest + 1us);
  return target;
}
inline void positive_covariance(const Target & target)
{
  const auto & p = target.ekf().P;
  require(p.allFinite() && target.ekf_x().allFinite(), "state and covariance must remain finite");
  near((p - p.transpose()).norm(), 0, 1e-8, "covariance symmetry");
  Eigen::LDLT<Eigen::MatrixXd> decomposition(p);
  require(decomposition.info() == Eigen::Success && decomposition.isPositive() &&
          decomposition.vectorD().minCoeff() > 0,
          "the complete EKF covariance must stay positive definite");
  require(p.inverse().allFinite(), "existing inverse-based EKF diagnostics must remain finite");
  require(p(6, 6) > 0, "phase uncertainty must be retained");
}
inline int run(const std::vector<std::pair<std::string, std::function<void()>>> & tests)
{
  int failed = 0;
  for (const auto & test : tests) {
    try { test.second(); std::cout << "[PASS] " << test.first << '\n'; }
    catch (const std::exception & error) {
      ++failed; std::cerr << "[FAIL] " << test.first << ": " << error.what() << '\n';
    }
  }
  std::cout << tests.size() - failed << '/' << tests.size() << " regression groups passed\n";
  return failed ? 1 : 0;
}
}  // namespace fixture
