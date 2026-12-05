#ifndef AUTO_AIM__OUTPOST_MOTION_HPP
#define AUTO_AIM__OUTPOST_MOTION_HPP

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <deque>
#include <stdexcept>
#include <vector>

namespace auto_aim
{
// Only the mode is discrete. Phase is still corrected by Target's continuous filter.
class OutpostMotion
{
public:
  using Time = std::chrono::steady_clock::time_point;
  enum class Mode { undecided, stationary, positive, negative };
  static constexpr double DEFAULT_SPEED = 0.8 * 3.14159265358979323846;
  static constexpr double YAW_NOISE = 0.035;
  static constexpr double WINDOW_SECONDS = 0.4;

  explicit OutpostMotion(double speed = DEFAULT_SPEED, int min_samples = 3,
                         double min_span = 0.04)
  : speed_(speed), min_samples_(min_samples), min_span_(min_span)
  {
    if (!std::isfinite(speed_) || speed_ <= 0)
      throw std::invalid_argument("outpost_spin_speed must be finite and positive (rad/s)");
  }

  Mode mode() const { return mode_; }
  bool decided() const { return mode_ != Mode::undecided; }
  double speed() const { return speed_; }
  double omega() const { return omega(mode_); }
  std::size_t sample_count() const { return samples_.size(); }

  // At most one vote per independent camera timestamp, even for different plate ids.
  // Plate yaw is periodic by 2*pi/3, so a wrong EKF association cannot lock in a wrong mode.
  void observe(double yaw, Time t)
  {
    if (!std::isfinite(yaw) || (has_time_ && t <= last_t_)) return;
    if (has_time_ && seconds(t - last_t_) > WINDOW_SECONDS) {
      samples_.clear();
      conflicts_ = 0;
    }
    has_time_ = true;
    last_t_ = t;
    samples_.push_back({t, yaw});
    while (!samples_.empty() && seconds(t - samples_.front().t) > WINDOW_SECONDS)
      samples_.pop_front();
    if (samples_.size() < static_cast<std::size_t>(min_samples_) ||
        seconds(t - samples_.front().t) < min_span_) return;

    constexpr std::array<Mode, 3> modes{Mode::stationary, Mode::positive, Mode::negative};
    std::array<double, 3> cost{}, latest_residual{};
    for (int k = 0; k < 3; ++k) {
      double sine = 0, cosine = 0;
      for (const auto & s : samples_) {
        const double phase = 3 * (s.yaw - omega(modes[k]) * seconds(s.t - t));
        sine += std::sin(phase);
        cosine += std::cos(phase);
      }
      double phase = std::atan2(sine, cosine) / 3;
      // Refine the circular seed by a median: one isolated yaw spike must not
      // move the phase reference and be counted as several later conflicts.
      std::vector<double> residuals;
      residuals.reserve(samples_.size());
      for (const auto & s : samples_)
        residuals.push_back(std::remainder(
          s.yaw - omega(modes[k]) * seconds(s.t - t) - phase, PERIOD));
      const auto middle = residuals.begin() + residuals.size() / 2;
      std::nth_element(residuals.begin(), middle, residuals.end());
      phase += residuals.size() % 2 ? *middle :
               0.5 * (*middle + *std::max_element(residuals.begin(), middle));
      latest_residual[k] = std::remainder(yaw - phase, PERIOD);
      for (const auto & s : samples_) {
        const double residual = std::remainder(
          s.yaw - omega(modes[k]) * seconds(s.t - t) - phase, PERIOD);
        cost[k] += residual * residual;
      }
    }
    std::array<int, 3> order{0, 1, 2};
    std::sort(order.begin(), order.end(), [&](int a, int b) { return cost[a] < cost[b]; });
    const double n = static_cast<double>(samples_.size());
    const double variance = YAW_NOISE * YAW_NOISE;
    const bool confident = cost[order[0]] / n <= 9 * variance &&
                          cost[order[1]] - cost[order[0]] >= 3 * n * variance;
    if (decided()) {
      int current = 0;
      while (modes[current] != mode_) ++current;
      // Each conflict needs support from this new timestamp, not just a bad
      // overlapping window that still contains an old isolated outlier.
      const bool inconsistent = std::abs(latest_residual[current]) > 3 * YAW_NOISE &&
        (cost[current] / n > 9 * variance ||
         (confident && modes[order[0]] != mode_ &&
          std::abs(latest_residual[order[0]]) < std::abs(latest_residual[current])));
      conflicts_ = inconsistent ? conflicts_ + 1 : 0;
      if (conflicts_ >= 3) {
        mode_ = Mode::undecided;
        conflicts_ = 0;
        // Rebuild evidence after withdrawal; never silently switch a firing solution.
        samples_.clear();
        samples_.push_back({t, yaw});
      }
    } else if (confident && std::abs(latest_residual[order[0]]) <= 3 * YAW_NOISE) {
      mode_ = modes[order[0]];
      conflicts_ = 0;
    }
  }

private:
  static constexpr double PERIOD = 2 * 3.14159265358979323846 / 3;
  struct Sample { Time t; double yaw; };
  template<typename Duration> static double seconds(Duration d)
  { return std::chrono::duration<double>(d).count(); }
  double omega(Mode mode) const
  {
    if (mode == Mode::positive) return speed_;
    if (mode == Mode::negative) return -speed_;
    return 0;  // An undecided mode is gated explicitly, never interpreted as stationary.
  }
  double speed_;
  int min_samples_;
  double min_span_;
  Mode mode_ = Mode::undecided;
  int conflicts_ = 0;
  bool has_time_ = false;
  Time last_t_{};
  std::deque<Sample> samples_;
};
}  // namespace auto_aim

#endif
