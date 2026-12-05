#include "fixture.hpp"
#include <algorithm>
#include <array>
#include <limits>
#include "tasks/auto_aim/outpost_height.hpp"

namespace
{
using namespace fixture;
struct Heights
{
  auto_aim::OutpostHeight value{5, 7, 0.025, 0.018, 120ms};
  Time time{10s};
  void frame(std::initializer_list<std::pair<int, double>> samples)
  {
    for (const auto & sample : samples) value.observe(sample.first, sample.second, time, 0.9);
    value.advance(time + 1ms);
    time += 10ms;
  }
};
void independent_confirmation()
{
  Heights h;
  for (int frame = 0; frame < 4; ++frame) {
    h.frame({{0, 0.8}, {0, 0.8}, {0, 0.8}});
    require(!h.value.known(0), "duplicates must not count as independent height observations");
  }
  h.value.observe(0, 0.8, h.time, 0.9);
  h.value.advance(h.time);
  require(!h.value.known(0), "the current height frame must remain pending");
  h.value.advance(h.time + 1ms);
  require(h.value.known(0), "five independent committed frames must confirm");
  near(h.value.prior_height(0), 0.8, 1e-12, "confirmed height");
  for (int frame = 0; frame < 10; ++frame) h.value.observe(0, 1.2, h.time - 1ms, 1);
  h.value.advance(h.time + 2ms);
  near(h.value.prior_height(0), 0.8, 1e-12, "older observations must not alter confirmed height");

  Heights conflict;
  for (int frame = 0; frame < 8; ++frame) conflict.frame({{0, 0.8}, {0, 0.9}});
  require(!conflict.value.known(0), "same-frame conflicting heights must not confirm");
  Heights gap;
  for (int frame = 0; frame < 4; ++frame) gap.frame({{0, 0.8}});
  gap.time += 200ms;
  for (int frame = 0; frame < 4; ++frame) gap.frame({{0, 0.8}});
  require(!gap.value.known(0), "a long gap must reset pending height evidence");
  gap.frame({{0, 0.8}});
  require(gap.value.known(0), "fresh independent height observations must recover");
}
void fixed_layers_and_isolation()
{
  std::array<double, 3> order{0.698, 0.8, 0.902};
  do {
    Heights h;
    for (int frame = 0; frame < 5; ++frame) h.frame({{0, order[0]}, {1, order[1]}, {2, order[2]}});
    for (int id = 0; id < 3; ++id) {
      require(h.value.known(id), "all six first-seen level orders must initialize");
      near(h.value.prior_height(id), order[id], 1e-10, "fixed layer mapping");
    }
  } while (std::next_permutation(order.begin(), order.end()));
  Heights h;
  for (int frame = 0; frame < 5; ++frame) h.frame({{0, 0.8}, {1, 0.904}, {2, 0.700}});
  const double original = h.value.prior_height(0);
  near(h.value.prior_height(1) - original, 0.102, 1e-12, "high/middle 102 mm");
  near(original - h.value.prior_height(2), 0.102, 1e-12, "middle/low 102 mm");
  for (int frame = 0; frame < 7; ++frame) h.frame({{0, 0.9}});
  require(!h.value.known(0) && h.value.known(1) && h.value.known(2),
          "persistent single-plate anomalies must isolate only that plate");
  near(h.value.prior_height(0), original, 0.005, "anomaly must not drag the common baseline");
  near(h.value.prior_height(1) - h.value.prior_height(0), 0.102, 1e-12,
       "anomaly must not alter fixed layer spacing");
  for (int frame = 0; frame < 7; ++frame) h.frame({{0, 0.8}});
  require(h.value.known(0), "consistent observations must restore a blocked plate");
}
void target_geometry_and_rejection()
{
  const Time capture{20s};
  auto target = trained(0, capture, 0, 3, true);
  const auto plates = target.armor_xyza_list();
  near(plates[1][2] - plates[0][2], 0.102, 1e-12, "Target high/middle spacing");
  near(plates[0][2] - plates[2][2], 0.102, 1e-12, "Target middle/low spacing");
  for (int id = 0; id < 3; ++id) require(target.armor_height_known(id), "all trained heights known");
  target.predict(capture + 10ms);
  auto invalid = observation(0);
  invalid.xyz_in_world[2] = std::numeric_limits<double>::quiet_NaN();
  const auto before = target.ekf_x();
  target.update(invalid);
  near((target.ekf_x() - before).norm(), 0, 1e-12, "nonfinite observations must not alter state");
  require(!target.outpost_observation_fresh(capture + Target::OUTPOST_OBSERVATION_MAX_AGE + 1us),
          "rejected observations must not refresh the capture time");
}
}  // namespace
int main()
{
  return run({{"independent frames, conflicts and height gaps", independent_confirmation},
              {"fixed 102 mm layers and anomaly isolation", fixed_layers_and_isolation},
              {"Target geometry and invalid observation rejection", target_geometry_and_rejection}});
}
