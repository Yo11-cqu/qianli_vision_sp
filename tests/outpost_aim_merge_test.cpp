#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>

#include "tasks/auto_aim/aimer/aimer.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tools/math_tools/math_tools.hpp"

namespace
{
using Clock = std::chrono::steady_clock;
using Time = Clock::time_point;
using namespace std::chrono_literals;

void require(bool condition, const std::string & message)
{
  // Explicit checks remain active in Release/NDEBUG builds.
  if (!condition) throw std::runtime_error(message);
}

class TemporaryConfig
{
public:
  explicit TemporaryConfig(const std::string & solver)
  {
    const auto stamp = Clock::now().time_since_epoch().count();
    path_ = std::filesystem::temp_directory_path() /
            ("qianli_outpost_aim_" + solver + "_" + std::to_string(stamp) + ".yaml");
    std::ofstream file(path_);
    if (!file) throw std::runtime_error("Cannot create temporary test configuration");
    file << R"(yaw_offset: 0
pitch_offset: 0
comming_angle: 90
leaving_angle: 0
decision_speed: 7
high_speed_delay_time: 0
low_speed_delay_time: 0
center_aim_speed_thresh: 0.1
default_bullet_speed: 22
fire_thresh: 0.2
max_yaw_acc: 100
max_pitch_acc: 100
max_yaw_vel: 100
max_pitch_vel: 100
Q_yaw: [9000000, 0]
Q_pitch: [9000000, 0]
R_yaw: [1]
R_pitch: [1]
jump_threshold: 0.5
solver_type: )" << solver << '\n';
    if (!file) throw std::runtime_error("Cannot write temporary test configuration");
  }

  ~TemporaryConfig()
  {
    std::error_code error;
    std::filesystem::remove(path_, error);
  }

  std::string path() const { return path_.string(); }

private:
  std::filesystem::path path_;
};

auto_aim::Armor observation(double angle)
{
  auto_aim::Armor armor(
    0, 0.99f, cv::Rect(0, 0, 20, 10),
    {{0, 0}, {20, 0}, {20, 10}, {0, 10}});
  armor.name = auto_aim::ArmorName::outpost;
  armor.type = auto_aim::ArmorType::small;
  armor.xyz_in_world = {3.0 - 0.2765 * std::cos(angle), -0.2765 * std::sin(angle), 0.3};
  armor.ypr_in_world = {angle, 0.0, 0.0};
  armor.ypd_in_world = tools::xyz2ypd(armor.xyz_in_world);
  return armor;
}

auto_aim::Target outpost(
  int frames, Time latest, double angular_speed = 0.0, double final_angle = 0.0)
{
  const auto step = 5ms;
  const auto first = latest - step * (frames - 1);
  const auto angle_at = [&](int frame) {
    return final_angle + angular_speed * 0.005 * (frame - frames + 1);
  };
  Eigen::VectorXd covariance = Eigen::VectorXd::Ones(11);
  covariance[7] = 100.0;
  covariance[8] = covariance[9] = covariance[10] = 1e-6;
  auto_aim::Target target(observation(angle_at(0)), first, 0.2765, 3, covariance);
  for (int frame = 1; frame < frames; ++frame) {
    target.predict(first + step * frame);
    target.update(observation(angle_at(frame)));
  }
  // Height samples are committed when the next frame timestamp is reached.
  target.predict(latest + 1us);
  return target;
}

void check_command(const io::Command & command, const std::string & context)
{
  require(command.control, context + ": control should be enabled");
  require(std::isfinite(command.yaw) && std::isfinite(command.pitch), context + ": non-finite aim");
}

void check_plan(const auto_aim::Plan & plan, const std::string & context)
{
  require(plan.control, context + ": control should be enabled");
  for (float value : {plan.target_yaw, plan.target_pitch, plan.yaw, plan.yaw_vel, plan.yaw_acc,
                      plan.pitch, plan.pitch_vel, plan.pitch_acc})
    require(std::isfinite(value), context + ": non-finite planned state");
}

void check_aimer(const std::string & config)
{
  auto_aim::Aimer aimer(config);

  auto unknown = outpost(4, Clock::now() - 1ms, 6.0);
  require(!unknown.armor_height_known(0), "Unknown-height fixture accidentally confirmed");
  require(std::abs(unknown.ekf_x()[7]) > 0.1, "Rotating fixture must exceed center-aim threshold");
  require(!aimer.aim({unknown}, Clock::now(), 22.0, false).control,
          "Aimer must reject unknown outpost height, including at center-aim speeds");
  require(!aimer.debug_aim_point.valid, "Rejected outpost must not leave a valid debug point");

  auto stale = outpost(8, Clock::now() - 500ms);
  require(stale.armor_height_known(0), "Stale fixture must have confirmed height");
  require(!aimer.aim({stale}, Clock::now(), 22.0, false).control,
          "Aimer must reject an observation older than 120 ms");

  auto known = outpost(8, Clock::now() - 1ms);
  require(known.outpost_armor_usable(0), "Visible fixture must have a confirmed usable plate");
  check_command(aimer.aim({known}, Clock::now(), 22.0, false), "Visible outpost Aimer");
  require(!aimer.debug_aim_point.center_aim && aimer.debug_aim_point.locked_id == 0,
          "Outpost Aimer must aim at its confirmed plate");

  auto rotating = outpost(8, Clock::now() - 1ms, 6.0);
  require(std::abs(rotating.ekf_x()[7]) > 0.1, "Confirmed fixture must be rotating");
  check_command(aimer.aim({rotating}, Clock::now(), 22.0, false), "Rotating outpost Aimer");
  require(!aimer.debug_aim_point.center_aim, "Outpost must retain plate gates at center-aim speeds");

  auto back_facing = outpost(8, Clock::now() - 1ms, 0.0, 2.0);
  require(back_facing.armor_height_known(0), "Back-facing fixture must have confirmed height");
  require(!aimer.aim({back_facing}, Clock::now(), 22.0, false).control,
          "Confirmed height must not bypass the outpost facing gate");

  auto_aim::Target ordinary(3.0, 6.0, 0.2, 0.1);
  check_command(aimer.aim({ordinary}, Clock::now(), 22.0, false), "Ordinary rotating car Aimer");
  require(aimer.debug_aim_point.center_aim, "Ordinary rotating cars must retain upstream center aim");
}

void check_planner(const std::string & config, const std::string & solver)
{
  auto_aim::Planner planner(config);
  auto unknown = outpost(4, Clock::now() - 1ms);
  require(!planner.plan(unknown, 22.0).control, solver + ": unknown outpost height was accepted");

  auto stale = outpost(8, Clock::now() - 500ms);
  require(!planner.plan(stale, 22.0).control, solver + ": stale outpost observation was accepted");

  auto known = outpost(8, Clock::now() - 1ms);
  require(known.outpost_armor_usable(0), solver + ": confirmed fixture is not usable");
  check_plan(planner.plan(known, 22.0), solver + " visible outpost");

  auto rotating = outpost(8, Clock::now() - 1ms, 6.0);
  require(rotating.armor_height_known(0) && !rotating.armor_height_known(1),
          solver + ": rotating fixture should have only one confirmed plate");
  check_plan(planner.plan(std::optional<auto_aim::Target>{rotating}, 22.0),
             solver + " rotating single-plate outpost");
  require(std::abs(planner.debug_xyza[2] - 0.3) < 1e-5,
          solver + ": reference trajectory lost the confirmed plate height");

  auto back_facing = outpost(8, Clock::now() - 1ms, 0.0, 2.0);
  require(!planner.plan(back_facing, 22.0).control,
          solver + ": confirmed height bypassed the outpost facing gate");
}
}  // namespace

int main()
{
  try {
    TemporaryConfig mpc("mpc");
    TemporaryConfig quintic("quintic_poly");
    check_aimer(mpc.path());
    check_planner(mpc.path(), "MPC");
    check_planner(quintic.path(), "Quintic");
    std::cout << "PASS: Aimer and both Planner merge boundaries\n";
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    return 1;
  }
}
