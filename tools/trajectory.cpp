#include "trajectory.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace tools
{
namespace
{
constexpr double g = 9.7833;
constexpr double HEIGHT_TOLERANCE = 1e-5;
constexpr double MAX_FLIGHT_TIME = 10.0;

// Integrate in horizontal distance, so height and time are evaluated at exactly d.
// State: height, slope vz/vx, horizontal speed, elapsed time.
using FlightState = std::array<double, 4>;

bool derivative(const FlightState & state, double drag, FlightState & change)
{
  for (double value : state) {
    if (!std::isfinite(value)) return false;
  }
  if (state[2] <= 1e-6 || state[3] > MAX_FLIGHT_TIME) return false;
  change = {state[1], -g / (state[2] * state[2]),
            -drag * state[2] * std::hypot(1.0, state[1]), 1.0 / state[2]};
  return true;
}

FlightState advance(const FlightState & state, const FlightState & change, double step)
{
  FlightState next;
  for (int i = 0; i < 4; ++i) next[i] = state[i] + step * change[i];
  return next;
}

bool integrate(double speed, double distance, double pitch, double drag, FlightState & state)
{
  state = {0.0, std::tan(pitch), speed * std::cos(pitch), 0.0};
  const int steps = static_cast<int>(std::clamp(std::ceil(distance / 0.05), 64.0, 2048.0));
  const double dx = distance / steps;
  for (int step = 0; step < steps; ++step) {
    FlightState k1, k2, k3, k4;
    if (!derivative(state, drag, k1) ||
        !derivative(advance(state, k1, dx * 0.5), drag, k2) ||
        !derivative(advance(state, k2, dx * 0.5), drag, k3) ||
        !derivative(advance(state, k3, dx), drag, k4)) return false;
    for (int i = 0; i < 4; ++i)
      state[i] += dx / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
  }
  FlightState unused;
  return derivative(state, drag, unused) && state[3] > 0.0;
}
}  // namespace

Trajectory::Trajectory(double v0, double d, double h, double drag_coefficient)
{
  if (!std::isfinite(v0) || !std::isfinite(d) || !std::isfinite(h) ||
      !std::isfinite(drag_coefficient) || v0 <= 0.0 || d <= 1e-6 || drag_coefficient < 0.0)
    return;

  const double a = g * d * d / (2.0 * v0 * v0);
  const double c = a + h;
  const double delta = d * d - 4.0 * a * c;
  if (!std::isfinite(delta) || delta < 0.0) return;

  // Stable form of the lower root, including targets below the muzzle.
  const double vacuum_pitch = std::atan(2.0 * c / (d + std::sqrt(delta)));
  if (drag_coefficient == 0.0) {
    const double time = d / (v0 * std::cos(vacuum_pitch));
    if (!std::isfinite(vacuum_pitch) || !std::isfinite(time) || time <= 0.0) return;
    pitch = vacuum_pitch;
    fly_time = time;
    unsolvable = false;
    return;
  }

  // Positive drag needs at least the vacuum low-arc elevation. Find a bracket
  // before bisecting; failed integration or absent convergence stays unsolvable.
  double lower = vacuum_pitch;
  FlightState state;
  if (!integrate(v0, d, lower, drag_coefficient, state)) return;
  if (std::abs(state[0] - h) <= HEIGHT_TOLERANCE) {
    pitch = lower;
    fly_time = state[3];
    unsolvable = false;
    return;
  }
  if (state[0] > h) return;

  constexpr double MAX_PITCH = 1.4835298641951802;  // 85 degrees, forward low-arc solver.
  double lower_error = state[0] - h;
  double upper = lower;
  double upper_error = lower_error;
  bool bracketed = false;
  while (upper < MAX_PITCH) {
    upper = std::min(upper + 0.04, MAX_PITCH);
    if (!integrate(v0, d, upper, drag_coefficient, state)) return;
    upper_error = state[0] - h;
    if (upper_error >= 0.0) {
      bracketed = true;
      break;
    }
    lower = upper;
    lower_error = upper_error;
  }
  if (!bracketed) return;

  for (int iteration = 0; iteration < 40; ++iteration) {
    // A bracketed secant usually needs only a few integrations. A bisection
    // every fourth iteration prevents stagnation near the maximum range.
    double candidate = (lower * upper_error - upper * lower_error) / (upper_error - lower_error);
    if (iteration % 4 == 3 || !std::isfinite(candidate) || candidate <= lower || candidate >= upper)
      candidate = (lower + upper) * 0.5;
    if (!integrate(v0, d, candidate, drag_coefficient, state)) return;
    const double residual = state[0] - h;
    if (std::abs(residual) <= HEIGHT_TOLERANCE) {
      pitch = candidate;
      fly_time = state[3];
      unsolvable = false;
      return;
    }
    if (residual < 0.0) {
      lower = candidate;
      lower_error = residual;
    } else {
      upper = candidate;
      upper_error = residual;
    }
  }
}

}  // namespace tools
