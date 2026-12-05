#include "fixture.hpp"
#include <iomanip>
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/planner/planner.hpp"

int main(int argc, char ** argv)
{
  using namespace fixture;
  require(argc == 2, "usage: ordinary_probe config.yaml");
  std::cout << std::setprecision(17);
  auto emit = [](double value) {
    require(std::isfinite(value), "ordinary probe must remain finite");
    std::cout << "VALUE " << value << '\n';
  };
  for (int count : {3, 4}) {
    for (double spin : {-4.0, 0.0, 4.0}) {
      auto_aim::Aimer aimer(argv[1]);
      auto_aim::Planner planner(argv[1]);
      const Time start{10s};
      auto measured = [&](int frame) {
        const double t = frame * 0.01;
        const int id = (frame / 8) % count;
        const double yaw = 0.15 + spin * t + id * 2 * CV_PI / count;
        auto a = observation(yaw);
        a.name = count == 3 ? auto_aim::ArmorName::base : auto_aim::ArmorName::three;
        const double r = count == 4 && id % 2 ? 0.32 : 0.25;
        a.xyz_in_world = a.xyz_in_gimbal = {4 + 0.15 * t - r * std::cos(yaw),
          0.2 - 0.1 * t - r * std::sin(yaw), 0.4 + 0.01 * t + (count == 4 && id % 2 ? 0.08 : 0)};
        a.ypd_in_world = tools::xyz2ypd(a.xyz_in_world);
        return a;
      };
      Target target(measured(0), start, 0.25, count, Eigen::VectorXd::Constant(11, 0.1));
      for (int frame = 1; frame <= 48; ++frame) {
        const auto time = start + frame * 10ms;
        target.predict(time);
        target.update(measured(frame));
        for (double value : target.ekf_x()) emit(value);
        const auto & p = target.ekf().P;
        for (int row = 0; row < p.rows(); ++row)
          for (int col = 0; col < p.cols(); ++col) emit(p(row, col));
        emit(target.last_id);
        emit(target.jumped);
        emit(target.convergened());
        for (const auto & plate : target.armor_xyza_list())
          for (double value : plate) emit(value);
        const auto command = aimer.aim({target}, time, 22, false);
        emit(command.control); emit(command.shoot); emit(command.yaw); emit(command.pitch);
        emit(aimer.debug_aim_point.valid);
        if (aimer.debug_aim_point.valid)
          for (double value : aimer.debug_aim_point.xyza) emit(value);
        if (frame % 8 == 0) {
          const auto plan = planner.plan(target, 22);
          emit(plan.control); emit(plan.fire);
          if (plan.control)
            for (double value : {plan.target_yaw, plan.target_pitch, plan.yaw, plan.yaw_vel,
                                 plan.yaw_acc, plan.pitch, plan.pitch_vel, plan.pitch_acc}) emit(value);
        }
      }
    }
  }
}
