#ifndef TOOLS__TRAJECTORY_HPP
#define TOOLS__TRAJECTORY_HPP

#include <limits>

namespace tools
{
struct Trajectory
{
  bool unsolvable = true;
  double fly_time = std::numeric_limits<double>::infinity();
  double pitch = std::numeric_limits<double>::quiet_NaN();  // 抬头为正

  // pitch 和 fly_time 来自同一次弹道求解。阻力加速度为 -k * |v| * v。
  // v0 子弹初速度大小，单位：m/s
  // d 目标水平距离，单位：m
  // h 目标竖直高度，单位：m
  // drag_coefficient 为标定的 k，单位：1/m；默认 0 保持既有调用的无阻力行为。
  Trajectory(double v0, double d, double h, double drag_coefficient = 0.0);
};

}  // namespace tools

#endif  // TOOLS__TRAJECTORY_HPP