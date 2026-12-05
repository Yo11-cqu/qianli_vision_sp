#include "fixture.hpp"
#include <array>
#include "tasks/auto_aim/outpost_motion.hpp"

namespace
{
using namespace fixture;
using auto_aim::OutpostMotion;
using Mode = OutpostMotion::Mode;
Mode mode_for(double speed)
{
  return speed > 0 ? Mode::positive : speed < 0 ? Mode::negative : Mode::stationary;
}
void independent_mode_evidence()
{
  const Time start{10s};
  OutpostMotion motion;
  auto target = seed(observation(0), start);
  for (int frame = 0; frame < 2; ++frame) {
    const auto time = start + frame * 80ms;
    target.predict(time);
    for (int repeat = 0; repeat < 20; ++repeat) {
      for (int id = 0; id < 3; ++id) {
        const double yaw = Target::OUTPOST_SPIN_SPEED * frame * 0.08 + id * 2 * CV_PI / 3;
        motion.observe(yaw, time);
        target.update(observation(yaw, 0.3 + id * 0.102));
      }
    }
    require(motion.sample_count() == static_cast<std::size_t>(frame + 1),
            "different plates and duplicates at one timestamp count only once");
    require(!motion.decided() && !target.outpost_mode_decided(),
            "fewer than three capture timestamps must remain undecided");
    require(!target.outpost_armor_usable(0, false), "undecided cannot be treated as stationary");
  }
  motion.observe(0, start);
  motion.observe(std::numeric_limits<double>::quiet_NaN(), start + 90ms);
  require(motion.sample_count() == 2, "old and invalid evidence must be ignored");
  motion.observe(Target::OUTPOST_SPIN_SPEED * 0.16, start + 160ms);
  require(motion.mode() == Mode::positive, "third well-separated timestamp resolves the mode");
}
void duplicates_and_three_fixed_modes()
{
  const Time start{10s};
  const double spin = Target::OUTPOST_SPIN_SPEED;
  for (double speed : {-spin, 0.0, spin}) {
    auto plain = seed(observation(0), start);
    auto duplicated = plain;
    for (int frame = 0; frame < 150; ++frame) {
      const auto time = start + frame * 10ms;
      const double angle = speed * frame * 0.01 + 0.006 * std::sin(frame * 0.43);
      const auto sample = observation(angle);
      plain.predict(time);
      duplicated.predict(time);
      plain.update(sample);
      duplicated.update(sample);
      for (int repeat = 0; repeat < 12; ++repeat) duplicated.update(sample);
      near((plain.ekf_x() - duplicated.ekf_x()).norm(), 0, 1e-12,
           "duplicate detections must not alter the state");
      near((plain.ekf().P - duplicated.ekf().P).norm(), 0, 1e-12,
           "duplicate detections must not manufacture covariance confidence");
      if (plain.outpost_mode_decided()) near(plain.ekf_x()[7], speed, 1e-12, "confirmed speed is fixed");
      positive_covariance(plain);
    }
    require(plain.outpost_mode() == mode_for(speed), "all three physical modes must be identified");
    const auto phase = plain.ekf_x()[6];
    plain.predict(0.25);
    near(plain.ekf_x()[7], speed, 1e-12, "prediction cannot change fixed angular velocity");
    near(plain.ekf_x()[6] - phase, speed * 0.25, 1e-12, "phase propagation uses fixed angular velocity");
    positive_covariance(plain);
  }
}
void correction_after_misleading_initial_observations()
{
  const Time start{10s};
  const double spin = Target::OUTPOST_SPIN_SPEED;
  // Ground-truth angular velocity never changes. The initial observations have
  // a decaying angular bias whose derivative falsely suggests a different mode.
  for (const auto & speeds : std::array<std::pair<double, double>, 3>{{
         {spin, -spin}, {spin, 0.0}, {0.0, spin}}}) {
    const double truth = speeds.first, misleading = speeds.second;
    constexpr int biased_frames = 25;
    constexpr double end_bias = (biased_frames - 1) * 0.01;
    auto yaw = [&](int frame) {
      const double time = frame * 0.01;
      const double bias = frame < biased_frames ? (misleading - truth) * (time - end_bias) : 0;
      return truth * time + bias;
    };
    OutpostMotion motion;
    auto target = seed(observation(yaw(0)), start);
    bool was_wrong = false, withdrawn = false, recovered = false;
    for (int frame = 0; frame < 200; ++frame) {
      const auto time = start + frame * 10ms;
      motion.observe(yaw(frame), time);
      target.predict(time);
      target.update(observation(yaw(frame)));
      if (frame < biased_frames && target.outpost_mode() == mode_for(misleading)) was_wrong = true;
      if (was_wrong && frame >= biased_frames && !target.outpost_mode_decided()) withdrawn = true;
      if (withdrawn && target.outpost_mode() == mode_for(truth)) recovered = true;
      if (withdrawn && !target.outpost_mode_decided())
        require(!target.outpost_armor_usable(0, false), "withdrawn mode must prohibit aiming");
      positive_covariance(target);
    }
    require(was_wrong, "fixture must actually induce an incorrect initial classification");
    require(withdrawn && recovered, "persistent inconsistency must withdraw and correct the mode");
    require(motion.mode() == mode_for(truth) && target.outpost_mode() == mode_for(truth),
            "final classification must match the unchanged physical mode");
    near(target.ekf_x()[7], truth, 1e-12, "corrected mode must impose exact angular velocity");
  }
}
void recovery_beyond_association_gate()
{
  const Time start{10s};
  const double truth = Target::OUTPOST_SPIN_SPEED;
  // Physical truth remains +omega. A biased initial detector stream implies -omega;
  // an observation gap lets that wrong prediction drift outside the matching gate.
  auto initial = [&](int frame) { return truth * frame * 0.01 - 2 * truth * (frame * 0.01 - 0.24); };
  auto target = seed(observation(initial(0)), start);
  for (int frame = 0; frame < 25; ++frame) {
    target.predict(start + frame * 10ms);
    target.update(observation(initial(frame)));
  }
  require(target.outpost_mode() == Mode::negative, "gate recovery fixture must first choose the wrong direction");
  target.predict(start + 440ms);
  const auto actual = observation(truth * 0.44);
  double minimum_cost = std::numeric_limits<double>::infinity();
  for (const auto & plate : target.armor_xyza_list()) {
    const auto ypd = tools::xyz2ypd(plate.head<3>());
    const double cost = std::abs(tools::limit_rad(actual.ypr_in_world[0] - plate[3])) +
                        std::abs(tools::limit_rad(actual.ypd_in_world[0] - ypd[0]));
    minimum_cost = std::min(minimum_cost, cost);
  }
  require(minimum_cost > 0.9, "fixture must drift beyond the original planar association gate");
  for (int frame = 44; frame < 160; ++frame) {
    target.predict(start + frame * 10ms);
    target.update(observation(truth * frame * 0.01));
    positive_covariance(target);
  }
  require(target.outpost_mode() == Mode::positive, "raw independent yaw evidence must recover beyond association gate");
  near(target.ekf_x()[7], truth, 1e-12, "gate recovery restores fixed physical speed");
}
void phase_correction_and_translation()
{
  const Time start{10s};
  const double spin = Target::OUTPOST_SPIN_SPEED;
  for (double speed : {-spin, 0.0, spin}) {
    auto phase_target = seed(observation(0.12), start);
    double before = 0;
    for (int frame = 0; frame < 200; ++frame) {
      const double truth = speed * frame * 0.01;
      const double observed = truth + (frame < 100 ? 0.12 : 0.0);
      phase_target.predict(start + frame * 10ms);
      phase_target.update(observation(observed));
      if (frame == 99) before = std::abs(tools::limit_rad(phase_target.ekf_x()[6] - truth));
    }
    const double after = std::abs(tools::limit_rad(phase_target.ekf_x()[6] - speed * 1.99));
    require(before > 0.06 && after < before * 0.6,
            "observation correction must reduce phase error with fixed angular velocity");
    near(phase_target.ekf_x()[7], speed, 1e-12, "phase correction must not estimate a new speed");
    positive_covariance(phase_target);

    auto moving = seed(observation(0), start);
    const Eigen::Vector2d velocity(0.4, -0.2);
    for (int frame = 0; frame < 250; ++frame) {
      const double seconds = frame * 0.01;
      moving.predict(start + frame * 10ms);
      moving.update(observation(speed * seconds, 0.3, Eigen::Vector2d(3, 0) + velocity * seconds));
    }
    near(moving.ekf_x()[1], velocity[0], 0.12, "relative center x velocity remains estimable");
    near(moving.ekf_x()[3], velocity[1], 0.12, "relative center y velocity remains estimable");
    const auto before_prediction = moving.ekf_x();
    moving.predict(0.1);
    near(moving.ekf_x()[0] - before_prediction[0], before_prediction[1] * 0.1, 1e-10,
         "mode must not clear center translation on prediction");
  }
}
void tracker_covariance_and_outliers()
{
  const Time start{10s};
  Eigen::VectorXd p(11);
  p << 1, 64, 1, 64, auto_aim::OutpostHeight::MEASUREMENT_VARIANCE, 0, 0.4, 9, 1e-4, 0, 0;
  Target target(observation(0), start, radius, 3, p);
  positive_covariance(target);
  for (int frame = 0; frame < 100; ++frame) {
    target.predict(start + frame * 10ms);
    const double yaw = frame == 60 ? 0.4 : 0;
    target.update(observation(yaw));
    positive_covariance(target);
    if (frame > 60) require(target.outpost_mode() == Mode::stationary,
                            "one isolated yaw anomaly must not revoke the supported mode");
    for (const auto & entry : target.ekf().data)
      require(std::isfinite(entry.second), "inverse-based diagnostics must remain finite");
  }
  const auto before = target.ekf_x();
  const auto covariance = target.ekf().P;
  target.predict(start + 10ms);
  target.update(observation(0.5));
  near((target.ekf_x() - before).norm(), 0, 1e-12, "old camera timestamps must not alter state");
  near((target.ekf().P - covariance).norm(), 0, 1e-12, "old camera timestamps must not alter confidence");
}
void sparse_frame_outlier_resistance()
{
  const Time start{10s};
  for (int spacing_ms : {83, 125}) {
    for (double pulse : {0.6, 0.9}) {
      OutpostMotion motion;
      for (int frame = 0; frame < 20; ++frame) {
        motion.observe(frame == 10 ? pulse : 0, start + std::chrono::milliseconds(frame * spacing_ms));
        if (frame >= 4) require(motion.mode() == Mode::stationary,
          "one isolated yaw pulse at 8/12 Hz must not withdraw a supported stationary mode");
      }
    }
  }
}
void calibrated_speed()
{
  const Time start{10s};
  constexpr double configured = 2.2;
  Target target(observation(0), start, radius, 3, Eigen::VectorXd::Constant(11, 0.1),
                0, 0, 0, configured);
  for (int frame = 0; frame < 100; ++frame) {
    target.predict(start + frame * 10ms);
    target.update(observation(configured * frame * 0.01));
  }
  require(target.outpost_mode() == Mode::positive, "nondefault configured speed must identify the mode");
  near(target.ekf_x()[7], configured, 1e-12, "configured magnitude replaces the historical default");
}
}  // namespace
int main()
{
  return run({{"independent timestamps and undecided mode", independent_mode_evidence},
              {"duplicates and exact three-mode propagation", duplicates_and_three_fixed_modes},
              {"correct initial misclassification with unchanged truth", correction_after_misleading_initial_observations},
              {"misclassification recovery outside association gate", recovery_beyond_association_gate},
              {"phase correction and independent center translation", phase_correction_and_translation},
              {"real Tracker covariance, isolated outlier and old frames", tracker_covariance_and_outliers},
              {"sparse-frame isolated yaw pulses", sparse_frame_outlier_resistance},
              {"configured fixed angular speed", calibrated_speed}});
}


