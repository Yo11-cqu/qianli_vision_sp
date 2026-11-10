#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "tasks/auto_aim/target/outpost_height.hpp"
#include "tasks/auto_aim/target/target.hpp"
#include "tools/math_tools/math_tools.hpp"

namespace
{
using auto_aim::Armor;
using auto_aim::ArmorName;
using auto_aim::OutpostHeight;
using auto_aim::Target;
using namespace std::chrono_literals;
using Time = std::chrono::steady_clock::time_point;

// Exceptions deliberately remain active in Release/NDEBUG builds.
void require(bool condition, const std::string & message)
{
  if (!condition) throw std::runtime_error(message);
}

void near(double actual, double expected, double tolerance, const std::string & message)
{
  require(std::isfinite(actual) && std::abs(actual - expected) <= tolerance,
          message + ": actual=" + std::to_string(actual) +
            ", expected=" + std::to_string(expected));
}

struct Heights
{
  OutpostHeight value{5, 7, 0.025, 0.018, 120ms};
  Time time{10s};

  void frame(std::initializer_list<std::pair<int, double>> observations)
  {
    for (const auto & observation : observations)
      value.observe(observation.first, observation.second, time, 0.9);
    value.advance(time + 1ms);
    time += 10ms;
  }
};

Armor observation(ArmorName name, const Eigen::Vector3d & xyz, double yaw)
{
  Armor armor(18, 0.95f, cv::Rect(0, 0, 20, 10),
              {{0.f, 0.f}, {20.f, 0.f}, {20.f, 10.f}, {0.f, 10.f}});
  armor.name = name;
  armor.type = auto_aim::ArmorType::small;
  armor.priority = auto_aim::ArmorPriority::first;
  armor.xyz_in_world = xyz;
  armor.xyz_in_gimbal = xyz;
  armor.ypr_in_world = {yaw, 0.0, 0.0};
  armor.ypr_in_gimbal = armor.ypr_in_world;
  armor.ypd_in_world = tools::xyz2ypd(xyz);
  return armor;
}

Armor observation_for(const Target & target, int id, double height)
{
  const auto plate = target.armor_xyza_list().at(id);
  Eigen::Vector3d xyz = plate.head<3>();
  xyz[2] = height;
  return observation(target.name, xyz, plate[3]);
}

Target outpost(Time time)
{
  return Target(observation(ArmorName::outpost, {3.0, 0.0, 0.8}, 0.0), time,
                0.276, 3, Eigen::VectorXd::Constant(11, 0.1));
}

void height_confirmation_and_frame_boundaries()
{
  Heights h;
  for (int frame = 0; frame < 4; ++frame) {
    h.frame({{0, 0.8}, {0, 0.8}, {0, 0.8}});
    require(!h.value.known(0), "duplicate detections must not count as extra frames");
  }
  h.value.observe(0, 0.8, h.time, 0.9);
  h.value.advance(h.time);
  require(!h.value.known(0), "current frame must remain pending until the next timestamp");
  h.value.advance(h.time + 1ms);
  require(h.value.known(0), "five distinct consistent frames must confirm a height");
  near(h.value.prior_height(0), 0.8, 1e-12, "confirmed height");
  require(!h.value.known(-1) && !h.value.known(3), "invalid plate ids must stay unknown");
  require(std::isnan(h.value.prior_height(3)), "unmapped height must not be fabricated");

  // Replaying already committed frames cannot retroactively block or move a plate.
  for (int frame = 0; frame < 10; ++frame)
    h.value.observe(0, 1.2, h.time - 1ms, 1.0);
  h.value.advance(h.time + 2ms);
  require(h.value.known(0), "out-of-order observations must be ignored");
  near(h.value.prior_height(0), 0.8, 1e-12, "old frames must not shift the height");
}

void same_frame_conflicts_and_observation_gaps()
{
  Heights conflict;
  for (int frame = 0; frame < 8; ++frame)
    conflict.frame({{0, 0.8}, {0, 0.9}});
  require(!conflict.value.known(0), "inconsistent detections in one frame must not confirm");
  for (int frame = 0; frame < 5; ++frame) conflict.frame({{0, 0.8}});
  require(conflict.value.known(0), "consistent frames must recover after conflicting frames");

  Heights gap;
  for (int frame = 0; frame < 4; ++frame) gap.frame({{0, 0.8}});
  gap.time += 200ms;
  for (int frame = 0; frame < 4; ++frame) gap.frame({{0, 0.8}});
  require(!gap.value.known(0), "a long observation gap must reset pending confirmation");
  gap.frame({{0, 0.8}});
  require(gap.value.known(0), "five fresh observations after a gap must confirm");

  Heights invalid;
  for (int frame = 0; frame < 8; ++frame)
    invalid.frame({{-1, 0.8}, {3, 0.8}, {0, std::numeric_limits<double>::quiet_NaN()}});
  require(!invalid.value.known(0), "invalid ids and nonfinite measurements must not initialize");
}

void fixed_levels_and_anomaly_recovery()
{
  Heights h;
  // First-seen plate is the middle level; measurement noise does not change 102 mm spacing.
  for (int frame = 0; frame < 5; ++frame)
    h.frame({{0, 0.800}, {1, 0.904}, {2, 0.700}});
  for (int id = 0; id < 3; ++id) require(h.value.known(id), "all three levels must initialize");
  near(h.value.prior_height(1) - h.value.prior_height(0), 0.102, 1e-12,
       "high/middle spacing");
  near(h.value.prior_height(0) - h.value.prior_height(2), 0.102, 1e-12,
       "middle/low spacing");
  const double original = h.value.prior_height(0);

  for (int frame = 0; frame < 2; ++frame) {
    h.frame({{0, 0.9}});
    require(h.value.known(0), "fewer than three outliers must not block a confirmed plate");
  }
  h.frame({{0, 0.9}});
  require(!h.value.known(0), "three consistent outliers must block a plate");
  near(h.value.prior_height(0), original, 0.003, "outliers must not move the fixed level beyond measurement noise");
  for (int frame = 0; frame < 2; ++frame) {
    h.frame({{0, 0.8}});
    require(!h.value.known(0), "recovery must also require three good frames");
  }
  h.frame({{0, 0.8}});
  require(h.value.known(0), "three good frames must restore a transiently blocked plate");

  for (int frame = 0; frame < 7; ++frame) h.frame({{0, 0.9}});
  require(!h.value.known(0), "persistent single-plate anomaly must not remap a fixed level");
  near(h.value.prior_height(1) - h.value.prior_height(0), 0.102, 1e-12,
       "anomaly must preserve mapped layer spacing");
  require(std::abs(h.value.prior_height(0) - original) < 0.005,
          "one anomalous plate must not drag the common height baseline");
  for (int frame = 0; frame < 7; ++frame) h.frame({{0, 0.8}});
  require(h.value.known(0), "the original layer must recover after sustained valid observations");
}

void independent_height_age()
{
  Heights h;
  for (int frame = 0; frame < 5; ++frame) h.frame({{0, 0.8}, {1, 0.902}});
  h.time += 500s;
  for (int frame = 0; frame < 5; ++frame) h.frame({{0, 0.8}});
  require(h.value.sigma(0, h.time) < 0.020, "recently observed plate must retain usable uncertainty");
  require(h.value.sigma(1, h.time) > 0.020,
          "refreshing the common baseline must not refresh an unobserved plate");
}

void target_height_gating_and_freshness()
{
  const Time start{10s};
  auto target = outpost(start);
  target.set_fixed_geometry(0.25, 0.35, 0.12);
  require(!target.fixed_geometry_enabled(), "ordinary fixed geometry must not override outpost geometry");
  near(target.ekf_x()[8], 0.276, 1e-12, "outpost radius must retain its own prior");
  near(target.ekf().P(8, 8), 0.1, 1e-12, "outpost radius covariance must not inherit ordinary fixed geometry");
  require(target.outpost_aim_id() == -1 && target.outpost_aim_id(false) == -1,
          "unconfirmed outpost must not provide an aim plate");
  require(!target.armor_height_known(0) && !target.outpost_armor_usable(0, false),
          "initial observation must not bypass height confirmation");

  for (int frame = 0; frame < 5; ++frame) {
    target.predict(start + frame * 10ms);
    require(!target.armor_height_known(0), "height must remain unknown before five frame commits");
    target.update(observation_for(target, 0, 0.8));
  }
  target.predict(start + 50ms);
  require(target.armor_height_known(0), "Target must expose confirmed OutpostHeight estimates");
  require(target.outpost_aim_id() == 0 && target.outpost_aim_id(false) == 0,
          "the confirmed facing plate must be selectable");
  require(!target.outpost_armor_usable(1, false) && !target.outpost_armor_usable(2, false),
          "unseen plates must remain unavailable even with facing checks disabled");
  require(!target.outpost_armor_usable(-1, false) && !target.outpost_armor_usable(3, false),
          "invalid outpost plate ids must be rejected");
  require(target.outpost_observation_fresh(start + 160ms), "120 ms age boundary must be accepted");
  require(!target.outpost_observation_fresh(start + 161ms), "observations older than 120 ms are stale");
  require(!target.outpost_observation_fresh(start + 39ms), "freshness must reject time reversal");

  target.predict(start + 100ms);
  const auto before = target.ekf_x();
  auto invalid = observation_for(target, 0, 0.8);
  invalid.xyz_in_world[2] = std::numeric_limits<double>::quiet_NaN();
  target.update(invalid);
  near((target.ekf_x() - before).norm(), 0.0, 1e-12, "NaN observations must not contaminate the EKF");
  require(!target.outpost_observation_fresh(start + 161ms),
          "rejected observations must not refresh the observation timestamp");

  target.predict(start + 500s);
  require(!target.armor_height_known(0) && target.outpost_aim_id(false) == -1,
          "aged height uncertainty must eventually prohibit aiming");
}

void target_three_levels_and_planar_updates()
{
  const Time start{10s};
  auto target = outpost(start);
  const std::array<double, 3> heights{0.8, 0.902, 0.698};
  for (int frame = 0; frame < 5; ++frame) {
    target.predict(start + frame * 10ms);
    for (int id = 0; id < 3; ++id) {
      target.update(observation_for(target, id, heights[id]));
      require(target.last_id == id, "planar matching must preserve each outpost plate id");
    }
  }
  target.predict(start + 50ms);
  const auto plates = target.armor_xyza_list();
  require(plates.size() == 3 && target.ekf_x().allFinite(), "three-plate target must remain finite");
  for (int id = 0; id < 3; ++id) {
    require(target.armor_height_known(id), "all observed outpost plates must become known");
    near(plates[id][2], heights[id], 1e-9, "Target must expose each individual layer height");
  }
  near(target.ekf_x()[5], 0.0, 1e-12, "independent plate heights must not create vertical velocity");
  require(!target.outpost_armor_usable(1) && target.outpost_armor_usable(1, false),
          "facing filter must remain independent of height confirmation");
}

void two_plate_matching_and_fixed_geometry()
{
  const Time start{10s};
  auto seed = observation(ArmorName::three, {3.0, 0.0, 0.8}, 0.0);
  Target two(seed, start, 0.25, 2, Eigen::VectorXd::Constant(11, 0.1));
  for (int frame = 0; frame < 12; ++frame) {
    two.predict(start + frame * 10ms);
    const int id = frame % 2;
    two.update(observation_for(two, id, 0.8));
    require(two.last_id == id && two.ekf_x().allFinite(),
            "two-plate matching must inspect only available candidates");
  }

  Target fixed(seed, start, 0.25, 4, Eigen::VectorXd::Constant(11, 0.1), 0.25, 0.35, 0.12);
  require(fixed.fixed_geometry_enabled(), "ordinary vehicle fixed geometry must remain enabled");
  for (int frame = 0; frame < 12; ++frame) {
    fixed.predict(start + frame * 10ms);
    const int id = frame % 2;
    const auto predicted = fixed.armor_xyza_list().at(id);
    fixed.update(observation_for(fixed, id, predicted[2] + 0.001));
    require(fixed.last_id == id && fixed.ekf_x().allFinite(),
            "ordinary vehicle high/low plate matching must remain functional");
    const auto state = fixed.ekf_x();
    near(state[8], 0.25, 1e-12, "fixed low radius must survive measurement updates");
    near(state[8] + state[9], 0.35, 1e-12, "fixed high radius must survive measurement updates");
    near(state[10], 0.12, 1e-12, "fixed height difference must survive measurement updates");
    const auto plates = fixed.armor_xyza_list();
    near(plates[1][2] - plates[0][2], 0.12, 1e-12, "ordinary alternating plate heights");
  }
}

void simulation_constructor_and_continuous_angle()
{
  Target simulated(3.0, 2.0, 0.25, 0.12);
  require(simulated.armor_xyza_list().size() == 4, "simulation constructor must retain four plates");
  near(simulated.ekf_x()[7], 2.0, 1e-12, "simulation angular velocity");
  simulated.predict(2.0);
  near(simulated.ekf_x()[6], 4.0, 1e-12, "internal yaw must stay continuous beyond pi");
  near(simulated.armor_xyza_list()[0][3], tools::limit_rad(4.0), 1e-12,
       "public armor yaw must remain normalized");
  require(simulated.ekf_x().allFinite(), "simulation prediction must initialize all tracking state");
}
}  // namespace

int main()
{
  const std::vector<std::pair<std::string, std::function<void()>>> tests{
    {"height confirmation and frame boundaries", height_confirmation_and_frame_boundaries},
    {"same-frame conflicts and observation gaps", same_frame_conflicts_and_observation_gaps},
    {"fixed 102 mm levels and anomaly recovery", fixed_levels_and_anomaly_recovery},
    {"independent per-plate age", independent_height_age},
    {"Target height gating and observation freshness", target_height_gating_and_freshness},
    {"Target three-level geometry and planar matching", target_three_levels_and_planar_updates},
    {"two-plate matching and ordinary fixed geometry", two_plate_matching_and_fixed_geometry},
    {"simulation constructor and continuous yaw", simulation_constructor_and_continuous_angle}};
  int failures = 0;
  for (const auto & test : tests) {
    try {
      test.second();
      std::cout << "[PASS] " << test.first << '\n';
    } catch (const std::exception & error) {
      ++failures;
      std::cerr << "[FAIL] " << test.first << ": " << error.what() << '\n';
    }
  }
  std::cout << tests.size() - failures << '/' << tests.size() << " regression groups passed\n";
  return failures == 0 ? 0 : 1;
}
