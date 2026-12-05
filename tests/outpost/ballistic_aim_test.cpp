#include "fixture.hpp"
#include <array>
#include <limits>
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/outpost_intercept.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tools/trajectory.hpp"

namespace
{
using namespace fixture;
// Time-domain RK4 oracle, independent of the production distance-domain solver.
Eigen::Vector4d projectile(double speed, double pitch, double duration, double coefficient)
{
  Eigen::Vector4d state(0, 0, speed * std::cos(pitch), speed * std::sin(pitch));
  auto derivative = [&](const Eigen::Vector4d & s) {
    const double v = s.tail<2>().norm();
    return Eigen::Vector4d(s[2], s[3], -coefficient * v * s[2], -9.7833 - coefficient * v * s[3]);
  };
  const int steps = std::max(1000, static_cast<int>(std::ceil(duration / 0.0001)));
  const double dt = duration / steps;
  for (int i = 0; i < steps; ++i) {
    const auto k1 = derivative(state);
    const auto k2 = derivative(state + dt * k1 / 2);
    const auto k3 = derivative(state + dt * k2 / 2);
    const auto k4 = derivative(state + dt * k3);
    state += dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4);
  }
  return state;
}
void trajectory_pitch_time_consistency()
{
  for (double distance : {2.0, 4.0, 8.0, 12.0}) {
    for (double height : {-0.3, 0.0, 0.5, 1.2}) {
      for (double coefficient : {0.0, drag}) {
        const tools::Trajectory shot(22, distance, height, coefficient);
        require(!shot.unsolvable && shot.fly_time > 0, "reachable ballistic must solve");
        const auto impact = projectile(22, shot.pitch, shot.fly_time, coefficient);
        near(impact[0], distance, 2e-5, "pitch and time must reach horizontal range together");
        near(impact[1], height, 2e-5, "pitch and time must reach target height together");
      }
    }
    const tools::Trajectory vacuum(22, distance, 0.3), resisted(22, distance, 0.3, drag);
    require(resisted.fly_time > vacuum.fly_time && resisted.pitch > vacuum.pitch,
            "positive drag must increase time and elevation for these low arcs");
  }
  for (const auto & shot : {tools::Trajectory(0, 3, 0.3, drag),
                            tools::Trajectory(22, 0, 0.3, drag),
                            tools::Trajectory(22, 3, 0.3, -0.1),
                            tools::Trajectory(22, 200, 0.3, drag),
                            tools::Trajectory(std::numeric_limits<double>::quiet_NaN(), 3, 0.3, drag)})
    require(shot.unsolvable, "invalid and unreachable inputs must fail closed");
}
void fixed_plate_interception()
{
  const Time capture{20s};
  const double spin = Target::OUTPOST_SPIN_SPEED;
  for (double speed : {-spin, 0.0, spin}) {
    for (double distance : {2.0, 4.0, 8.0}) {
      auto target = trained(speed, capture, -speed * distance / 22, distance);
      const auto result = auto_aim::solve_outpost_intercept(target, 22, drag);
      require(result.has_value(), "confirmed impact-facing plate must yield an intercept");
      require(result->id == 0, "unknown plates cannot replace a confirmed physical plate");
      auto impact = target;
      impact.predict(result->flight);
      near((impact.armor_xyza_list()[result->id] - result->point).norm(), 0, 1e-5,
           "physical plate must match prediction at returned flight time");
      const tools::Trajectory shot(22, result->point.head<2>().norm(), result->point[2], drag);
      near(shot.fly_time, result->flight, 1e-9, "interception uses the same ballistic flight time");
      near(shot.pitch, result->pitch, 1e-9, "interception uses the same ballistic pitch");
      const auto reached = projectile(22, result->pitch, result->flight, drag);
      near(reached[1], result->point[2], 2e-5, "intercept height agrees with independent oracle");
    }
  }
  const auto entering = trained(spin, capture, -1.3);
  require(!entering.outpost_armor_usable(0), "entering fixture starts outside facing window");
  require(auto_aim::solve_outpost_intercept(entering, 22, drag).has_value(),
          "facing only at impact may provide a valid intercept");
  const auto leaving = trained(spin, capture, 0.95);
  require(leaving.outpost_armor_usable(0), "leaving fixture starts inside facing window");
  require(!auto_aim::solve_outpost_intercept(leaving, 22, drag),
          "leaving before impact must invalidate the intercept");
  auto multi = trained(spin, capture, 0.9, 3, true);
  const auto selected = auto_aim::solve_outpost_intercept(multi, 22, drag);
  require(selected && selected->id == 2, "candidate must retain physical ID through convergence");
  near(selected->point[2], 0.198, 1e-9, "candidate retains its own fixed layer height");
}
void aim_and_fixed_state_occlusion(const std::string & config)
{
  const Time capture{20s};
  const double spin = Target::OUTPOST_SPIN_SPEED;
  auto_aim::Aimer aimer(config);
  auto unknown = seed(observation(0), capture);
  require(!aimer.aim({unknown}, capture, 22, false).control,
          "unconfirmed mode/height must prohibit aim");
  for (double speed : {-spin, 0.0, spin}) {
    const auto target = trained(speed, capture, -speed * 0.2, 3, true);
    require(target.outpost_mode_decided(), "occlusion begins after fixed-mode confirmation");
    for (auto age : {0ms, 100ms, 299ms, 300ms}) {
      require(target.outpost_observation_fresh(capture + age), "capture age through 300 ms remains fresh");
      require(aimer.aim({target}, capture + age, 22, false).control,
              "confirmed fixed-state aim remains available through the freshness boundary");
      auto prediction = target;
      prediction.predict(std::chrono::duration<double>(age).count());
      near(prediction.ekf_x()[7], speed, 1e-12, "mode stays fixed throughout occlusion");
    }
    const auto c = aimer.aim({target}, capture, 22, false);
    require(c.control && aimer.debug_aim_point.valid, "fresh confirmed fixed-mode aim must be valid");
    const auto & point = aimer.debug_aim_point;
    const tools::Trajectory shot(22, point.xyza.head<2>().norm(), point.xyza[2], drag);
    near(c.pitch, shot.pitch, 1e-9, "Aimer pitch includes configured drag");
    near(point.fly_time, shot.fly_time, 1e-9, "Aimer flight uses the same drag solution");
    const auto expiry = capture + Target::OUTPOST_OBSERVATION_MAX_AGE + 1us;
    require(!target.outpost_observation_fresh(expiry), "over 300 ms is stale");
    require(!aimer.aim({target}, expiry, 22, false).control && !aimer.debug_aim_point.valid,
            "stale fixed-mode target must not provide aim control");
    require(!aimer.aim({target}, capture - 1us, 22, false).control,
            "capture timestamp from the future must be rejected");
    auto resumed = target;
    const double heights[] = {0.3, 0.402, 0.198};
    for (int frame = 0; frame < 30; ++frame) {
      const auto resumed_time = capture + 600ms + frame * 10ms;
      resumed.predict(resumed_time);
      for (int id = 0; id < 3; ++id)
        resumed.update(observation(-speed * 0.2 + speed * (0.6 + frame * 0.01) +
                                   id * 2 * CV_PI / 3, heights[id]));
    }
    const auto resumed_time = capture + 890ms;
    resumed.predict(resumed_time + 1us);
    near(resumed.ekf_x()[7], speed, 1e-12, "resumed observations retain the same physical speed");
    require(resumed.outpost_observation_fresh(resumed_time) &&
            aimer.aim({resumed}, resumed_time, 22, false).control,
            "observations after fixed-state occlusion must restore freshness and aiming");
  }
}
void planner_gates(const std::string & config)
{
  auto_aim::Planner planner(config);
  const auto now = Clock::now();
  auto undecided = seed(observation(0), now);
  require(!planner.plan(undecided, 22).control, "Planner must reject undecided modes");
  require(!planner.plan(std::optional<Target>{}, 22).control, "Planner must reject absent targets");
  const auto stale = trained(0, now - 1s);
  require(!planner.plan(stale, 22).control, "Planner must retain observation-age gate");
  const auto stationary = trained(0, Clock::now());
  const auto plan_begin = Clock::now();
  const auto plan = planner.plan(stationary, 22);
  std::cout << "Planner call (this machine, microseconds): "
            << std::chrono::duration<double, std::micro>(Clock::now() - plan_begin).count() << '\n';
  require(plan.control, "fresh stationary target must reach existing planner");
  for (float value : {plan.target_yaw, plan.target_pitch, plan.yaw, plan.yaw_vel,
                     plan.yaw_acc, plan.pitch, plan.pitch_vel, plan.pitch_acc})
    require(std::isfinite(value), "Planner output must remain finite");
  const tools::Trajectory shot(22, 3 - radius, 0.3, drag);
  near(plan.target_pitch, shot.pitch, 1e-5, "Planner reference uses drag and existing pitch sign");
}
}  // namespace
int main(int argc, char ** argv)
{
  if (argc != 2) return 2;
  const std::string config = argv[1];
  return run({{"drag pitch/time versus independent RK4 oracle", trajectory_pitch_time_consistency},
              {"fixed physical plate interception and impact facing", fixed_plate_interception},
              {"fixed-state occlusion and Aimer gates", [&] { aim_and_fixed_state_occlusion(config); }},
              {"Planner integration and mode/freshness gates", [&] { planner_gates(config); }}});
}


