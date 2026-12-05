#include "target.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
namespace
{
// 将 z 误差转换成“可与角误差同量纲”的代价（无量纲）。
// 直觉：当高低差可用时（fixed_height_diff 或已观测到足够 z 范围），错误选高/低板会产生接近 1 个 height_diff 的 z 偏差，
// 这个偏差应该对匹配有强约束。
inline double z_cost(double dz, double height_scale_m)
{
  const double s = std::max(1e-3, height_scale_m);
  return std::abs(dz) / s;
}
}  // namespace

Target::Target(
  const Armor & armor, std::chrono::steady_clock::time_point t, double radius, int armor_num,
  Eigen::VectorXd P0_dig, double fixed_low_armor_distance, double fixed_high_armor_distance,
  double fixed_height_diff, double outpost_spin_speed)
: name(armor.name),
  armor_type(armor.type),
  jumped(false),
  last_id(0),
  armor_num_(armor_num),
  switch_count_(0),
  update_count_(0),
  is_switch_(false),
  is_converged_(false),
  is_outpost_(armor.name == ArmorName::outpost),
  outpost_motion_(outpost_spin_speed, OUTPOST_DIR_MIN_SAMPLES, OUTPOST_DIR_MIN_SPAN),
  t_(t)
{
  auto r = radius;
  priority = armor.priority;
  const Eigen::VectorXd & xyz = armor.xyz_in_world;
  const Eigen::VectorXd & ypr = armor.ypr_in_world;

  // 旋转中心的坐标
  auto center_x = xyz[0] + r * std::cos(ypr[0]);
  auto center_y = xyz[1] + r * std::sin(ypr[0]);
  auto center_z = xyz[2];

  // x vx y vy z vz a w r l h
  // a: angle
  // w: angular velocity
  // l: r2 - r1
  // h: z2 - z1
  Eigen::VectorXd x0{{center_x, 0, center_y, 0, center_z, 0, ypr[0], 0, r, 0, 0}};  // 初始化预测量

  if (is_outpost_) {
    // w is a discrete-mode output, not an estimated continuous velocity.
    // Keep the 11-state API. Independent positive numerical variances in unused
    // slots keep the shared EKF full-P inverse diagnostic valid. P(7,7) is NOT
    // physical speed uncertainty and never propagates into phase.
    x0[7] = 0.0;
    P0_dig = P0_dig.cwiseMax(1e-6);
    P0_dig[7] = 1e-6;
  }

  // 将 r / dr / dh 的初始协方差锁死为极小值，结合 Q 中这三维过程噪声为 0，
  // 使得 EKF 几乎不会更新这三个状态量（等效于定死）
  if (!is_outpost_ && P0_dig.size() == 11) {
    P0_dig[8] = 1e-6;
    P0_dig[9] = 1e-6;
    P0_dig[10] = 1e-6;
  }
  Eigen::MatrixXd P0 = P0_dig.asDiagonal();

  // 防止夹角求和出现异常值
  auto x_add = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) -> Eigen::VectorXd {
    Eigen::VectorXd c = a + b;
    // 状态角保持“连续角”（不在这里做 wrap），避免跨 ±pi 时出现回绕跳变。
    // 若增量角过大，则先 wrap 增量以避免数值异常；结果角不 wrap。
    c[6] = a[6] + tools::limit_rad(b[6]);
    return c;
  };

  ekf_ = tools::ExtendedKalmanFilter(x0, P0, x_add);  //初始化滤波器（预测量、预测量协方差）
  set_fixed_geometry(fixed_low_armor_distance, fixed_high_armor_distance, fixed_height_diff);

  if (is_outpost_) {
    outpost_observed_t_ = t;
    has_outpost_observation_ = true;
    outpost_initial_z_ = xyz[2];
    outpost_height_.observe(0, xyz[2], t, armor.confidence);
    outpost_motion_.observe(ypr[0], t);
    outpost_has_planar_[0] = true;
    outpost_planar_t_[0] = t;
  }
}

Target::Target(double x, double vyaw, double radius, double h)
: name(ArmorName::three), armor_num_(4), t_(std::chrono::steady_clock::now())
{
  Eigen::VectorXd x0{{x, 0, 0, 0, 0, 0, 0, vyaw, radius, 0, h}};
  Eigen::VectorXd P0_dig{{0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}};
  Eigen::MatrixXd P0 = P0_dig.asDiagonal();

  // 防止夹角求和出现异常值
  auto x_add = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) -> Eigen::VectorXd {
    Eigen::VectorXd c = a + b;
    // 状态角保持“连续角”，避免跨 ±pi 时回绕。
    c[6] = a[6] + tools::limit_rad(b[6]);
    return c;
  };

  ekf_ = tools::ExtendedKalmanFilter(x0, P0, x_add);  //初始化滤波器（预测量、预测量协方差）
}

void Target::set_fixed_geometry(
  double fixed_low_armor_distance, double fixed_high_armor_distance, double fixed_height_diff)
{
  fixed_low_armor_distance_ = fixed_low_armor_distance;
  fixed_high_armor_distance_ = fixed_high_armor_distance;
  fixed_height_diff_ = fixed_height_diff;

  auto non_zero = [](double v) { return std::abs(v) > 1e-9; };
  fixed_geometry_enabled_ =
    !is_outpost_ && non_zero(fixed_low_armor_distance_) && non_zero(fixed_high_armor_distance_) &&
    non_zero(fixed_height_diff_);

  apply_fixed_geometry();
}

bool Target::fixed_geometry_enabled() const { return fixed_geometry_enabled_; }

void Target::apply_fixed_geometry()
{
  if (!fixed_geometry_enabled_) return;

  // x[8] : low-armor distance
  // x[9] : high-low difference (r_high - r_low)
  // x[10]: height difference (z_long - z_short)
  ekf_.x[8] = fixed_low_armor_distance_;
  ekf_.x[9] = fixed_high_armor_distance_ - fixed_low_armor_distance_;
  ekf_.x[10] = fixed_height_diff_;
}

void Target::predict(std::chrono::steady_clock::time_point t)
{
  // Do not rewind the filter for an out-of-order camera frame.
  if (is_outpost_) {
    outpost_reject_update_ = t < t_;
    if (outpost_reject_update_) return;
  }
  if (is_outpost_) outpost_height_.advance(t);
  auto dt = tools::delta_time(t, t_);
  predict(dt);
  t_ = t;
}

void Target::predict(double dt)
{
  // 状态转移矩阵
  // clang-format off
  Eigen::MatrixXd F{
    {1, dt,  0,  0,  0,  0,  0,  0,  0,  0,  0},
    {0,  1,  0,  0,  0,  0,  0,  0,  0,  0,  0},
    {0,  0,  1, dt,  0,  0,  0,  0,  0,  0,  0},
    {0,  0,  0,  1,  0,  0,  0,  0,  0,  0,  0},
    {0,  0,  0,  0,  1, dt,  0,  0,  0,  0,  0},
    {0,  0,  0,  0,  0,  1,  0,  0,  0,  0,  0},
    {0,  0,  0,  0,  0,  0,  1, dt,  0,  0,  0},
    {0,  0,  0,  0,  0,  0,  0,  1,  0,  0,  0},
    {0,  0,  0,  0,  0,  0,  0,  0,  1,  0,  0},
    {0,  0,  0,  0,  0,  0,  0,  0,  0,  1,  0},
    {0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  1}
  };
  // clang-format on

  // Piecewise White Noise Model
  // https://github.com/rlabbe/Kalman-and-Bayesian-Filters-in-Python/blob/master/07-Kalman-Filter-Math.ipynb
  double v1, v2;
  if (name == ArmorName::outpost) {
    v1 = 4;  // 前哨站加速度方差
    v2 = 0;  // Fixed modes have no angular acceleration process noise.
  } else {
    v1 = 100;  // 加速度方差
    v2 = 400;  // 角加速度方差
  }
  auto a = dt * dt * dt * dt / 4;
  auto b = dt * dt * dt / 2;
  auto c = dt * dt;
  // 预测过程噪声偏差的方差
  // clang-format off
  Eigen::MatrixXd Q{
    {a * v1, b * v1,      0,      0,      0,      0,      0,      0, 0, 0, 0},
    {b * v1, c * v1,      0,      0,      0,      0,      0,      0, 0, 0, 0},
    {     0,      0, a * v1, b * v1,      0,      0,      0,      0, 0, 0, 0},
    {     0,      0, b * v1, c * v1,      0,      0,      0,      0, 0, 0, 0},
    {     0,      0,      0,      0, a * v1, b * v1,      0,      0, 0, 0, 0},
    {     0,      0,      0,      0, b * v1, c * v1,      0,      0, 0, 0, 0},
    {     0,      0,      0,      0,      0,      0, a * v2, b * v2, 0, 0, 0},
    {     0,      0,      0,      0,      0,      0, b * v2, c * v2, 0, 0, 0},
    {     0,      0,      0,      0,      0,      0,      0,      0, 0, 0, 0},
    {     0,      0,      0,      0,      0,      0,      0,      0, 0, 0, 0},
    {     0,      0,      0,      0,      0,      0,      0,      0, 0, 0, 0}
  };
  // clang-format on

  if (is_outpost_) {
    F(6, 7) = 0.0;
    // Phase remains uncertain and observable even with an exactly fixed mode speed.
    Q(6, 6) = 0.005 * 0.005 * std::abs(dt);
    F(4, 5) = 0.0;
    Q.block<2, 2>(4, 4).setZero();
    sync_outpost_height();
  }

  // 防止夹角求和出现异常值
  auto f = [&](const Eigen::VectorXd & x) -> Eigen::VectorXd {
    Eigen::VectorXd x_prior = F * x;
    if (is_outpost_) {
      x_prior[6] += outpost_motion_.omega() * dt;
      x_prior[7] = outpost_motion_.omega();
    }
    // 预测阶段同样保持连续角；wrap 只应发生在对外输出/残差计算中。
    return x_prior;
  };

  this->convergened();

  ekf_.predict(F, Q, f);
  if (is_outpost_) sync_outpost_height();
  apply_fixed_geometry();
}

void Target::update_outpost_motion(const Armor & armor)
{
  const auto previous = outpost_motion_.mode();
  outpost_motion_.observe(armor.ypr_in_world[0], t_);
  if (previous == outpost_motion_.mode()) return;

  ekf_.x[7] = outpost_motion_.omega();
  // Mode changes invalidate old phase confidence, not the center velocity.
  ekf_.P(6, 6) += 0.1 * 0.1;
  if (outpost_motion_.decided()) {
    const double yaw = armor.ypr_in_world[0];
    const double step = 2 * CV_PI / OUTPOST_ARMOR_NUM;
    double correction = std::remainder(yaw - ekf_.x[6], step);
    // A known height identifies the physical plate, preserving its height map even
    // if an initially wrong mode has accumulated over half a plate spacing.
    for (int id = 0; id < OUTPOST_ARMOR_NUM; ++id) {
      if (outpost_height_.known(id) &&
          std::abs(armor.xyz_in_world[2] - outpost_height_.prior_height(id)) <=
            OUTPOST_HEIGHT_RESIDUAL_TOLERANCE) {
        correction = tools::limit_rad(yaw - id * step - ekf_.x[6]);
        break;
      }
    }
    ekf_.x[6] += correction;
  }
  tools::logger()->info("[Target] outpost mode={}, omega={:.3f} rad/s",
                        static_cast<int>(outpost_motion_.mode()), ekf_.x[7]);
}

void Target::update(const Armor & armor)
{
  if (is_outpost_ && outpost_reject_update_) return;
  if (
    is_outpost_ &&
    (!armor.xyz_in_world.allFinite() || !armor.ypr_in_world.allFinite() ||
     !armor.ypd_in_world.allFinite()))
    return;

  if (is_outpost_) {
    if (std::abs(armor.xyz_in_world[2] - outpost_initial_z_) > OUTPOST_MAX_HEIGHT_OFFSET ||
        std::hypot(armor.xyz_in_world[0], armor.xyz_in_world[1]) < 0.1) return;
    // Collect mode evidence before phase-dependent association gates, so an
    // initially wrong mode cannot prevent its own correction.
    update_outpost_motion(armor);
  }

  // 装甲板匹配
  int id = 0;
  auto min_angle_error = 1e10;
  auto second_angle_error = 1e10;
  const std::vector<Eigen::Vector4d> & xyza_list = armor_xyza_list();

  std::vector<std::pair<Eigen::Vector4d, int>> xyza_i_list;
  for (int i = 0; i < armor_num_; i++) {
    xyza_i_list.push_back({xyza_list[i], i});
  }

  std::sort(
    xyza_i_list.begin(), xyza_i_list.end(),
    [](const std::pair<Eigen::Vector4d, int> & a, const std::pair<Eigen::Vector4d, int> & b) {
      Eigen::Vector3d ypd1 = tools::xyz2ypd(a.first.head(3));
      Eigen::Vector3d ypd2 = tools::xyz2ypd(b.first.head(3));
      return ypd1[2] < ypd2[2];
    });

  // 用 z 约束消除高/低板互认：
  // - 当 fixed geometry 可用时，height_diff 是可信先验
  // - 否则当观测到的 z 振幅足够大时，也可以使用观测范围做软约束
  const double z_obs = armor.xyz_in_world[2];
  if (!is_outpost_) update_observed_z_extrema(z_obs);
  const bool z_class_ok = !is_outpost_ && can_classify_high_low();
  const double height_scale =
    fixed_geometry_enabled() ? std::abs(fixed_height_diff_) : std::max(0.02, observed_z_max_ - observed_z_min_);
  const double z_lambda = z_class_ok ? 0.8 : 0.0;  // 代价权重：让 z 在可判别时主导消歧

  // 取距离最近的前 3 个候选；对于双板目标等情况，候选数可能小于 3
  const int candidate_count = std::min<int>(3, xyza_i_list.size());
  if (candidate_count == 0) return;
  for (int i = 0; i < candidate_count; i++) {
    const auto & xyza = xyza_i_list[i].first;
    int cand_id = xyza_i_list[i].second;
    Eigen::Vector3d ypd = tools::xyz2ypd(xyza.head(3));
    auto angle_error = std::abs(tools::limit_rad(armor.ypr_in_world[0] - xyza[3])) +
                       std::abs(tools::limit_rad(armor.ypd_in_world[0] - ypd[0]));

    // 额外引入 z 匹配代价：观测 z 与该候选装甲板预测 z 的差
    const double dz = z_obs - xyza[2];
    const double total_cost = angle_error + z_lambda * z_cost(dz, height_scale);

    if (total_cost < min_angle_error) {
      second_angle_error = min_angle_error;
      id = cand_id;
      min_angle_error = total_cost;
    } else if (total_cost < second_angle_error) {
      second_angle_error = total_cost;
    }
  }

  if (is_outpost_) {
    if (min_angle_error > 0.9 || second_angle_error - min_angle_error < 0.15) return;
    outpost_height_.observe(id, armor.xyz_in_world[2], t_, armor.confidence);

    if (outpost_has_planar_[id] && t_ <= outpost_planar_t_[id]) return;
    outpost_has_planar_[id] = true;
    outpost_planar_t_[id] = t_;
    outpost_observed_t_ = t_;
    has_outpost_observation_ = true;
  }

  if (id != 0) jumped = true;

  if (id != last_id) {
    is_switch_ = true;
  } else {
    is_switch_ = false;
  }

  if (is_switch_) switch_count_++;

  last_id = id;
  update_count_++;

  if (is_outpost_) {
    update_outpost_planar(armor, id);
    sync_outpost_height();
  } else {
    update_ypda(armor, id);
  }
  apply_fixed_geometry();
}

void Target::sync_outpost_height()
{
  ekf_.x[5] = 0.0;
  if (!outpost_height_.initialized(0)) return;
  ekf_.x[4] = outpost_height_.prior_height(0);
  ekf_.P.row(4).setZero();
  ekf_.P.col(4).setZero();
  ekf_.P(4, 4) = outpost_height_.variance(0);
}

void Target::update_outpost_planar(const Armor & armor, int id)
{
  const double angle = ekf_.x[6] + id * 2 * CV_PI / OUTPOST_ARMOR_NUM;
  const auto xyz = h_armor_xyz(ekf_.x, id);
  const double rho = std::hypot(xyz[0], xyz[1]);
  if (rho < 0.1) return;
  const double dx_da = ekf_.x[8] * std::sin(angle);
  const double dy_da = -ekf_.x[8] * std::cos(angle);
  const double dx_dr = -std::cos(angle);
  const double dy_dr = -std::sin(angle);
  // clang-format off
  Eigen::MatrixXd H_armor_xy{
    {1, 0, 0, 0, 0, 0, dx_da, 0, dx_dr, 0, 0},
    {0, 0, 1, 0, 0, 0, dy_da, 0, dy_dr, 0, 0}
  };
  // clang-format on

  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(4, 11);
  H.row(0) = (-xyz[1] * H_armor_xy.row(0) + xyz[0] * H_armor_xy.row(1)) / (rho * rho);
  H.row(2) = (xyz[0] * H_armor_xy.row(0) + xyz[1] * H_armor_xy.row(1)) / rho;
  H(3, 6) = 1.0;

  const double observed_rho = armor.xyz_in_world.head<2>().norm();
  const double observed_bearing = std::atan2(armor.xyz_in_world[1], armor.xyz_in_world[0]);
  const double facing = tools::limit_rad(armor.ypr_in_world[0] - observed_bearing);
  Eigen::Vector4d noise(4e-3, 1.0, std::log(std::abs(facing) + 1) + 1,
                        std::log(observed_rho + 1) / 200 + 9e-2);
  const auto h = [&](const Eigen::VectorXd & x) -> Eigen::VectorXd {
    const auto p = h_armor_xyz(x, id);
    return Eigen::Vector4d(std::atan2(p[1], p[0]), 0.0, p.head<2>().norm(),
                          tools::limit_rad(x[6] + id * 2 * CV_PI / OUTPOST_ARMOR_NUM));
  };
  const auto subtract = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) {
    Eigen::VectorXd residual = a - b;
    residual[0] = tools::limit_rad(residual[0]);
    residual[3] = tools::limit_rad(residual[3]);
    return residual;
  };

  ekf_.update(Eigen::Vector4d(observed_bearing, 0.0, observed_rho, armor.ypr_in_world[0]),
              H, noise.asDiagonal(), h, subtract);
}

void Target::update_ypda(const Armor & armor, int id)
{
  //观测jacobi
  Eigen::MatrixXd H = h_jacobian(ekf_.x, id);
  // Eigen::VectorXd R_dig{{4e-3, 4e-3, 1, 9e-2}};
  auto center_yaw = std::atan2(armor.xyz_in_world[1], armor.xyz_in_world[0]);
  auto delta_angle = tools::limit_rad(armor.ypr_in_world[0] - center_yaw);
  Eigen::VectorXd R_dig{
    {4e-3, 4e-3, log(std::abs(delta_angle) + 1) + 1,
     log(std::abs(armor.ypd_in_world[2]) + 1) / 200 + 9e-2}};

  //测量过程噪声偏差的方差
  Eigen::MatrixXd R = R_dig.asDiagonal();

  // 定义非线性转换函数h: x -> z
  auto h = [&](const Eigen::VectorXd & x) -> Eigen::Vector4d {
    Eigen::VectorXd xyz = h_armor_xyz(x, id);
    Eigen::VectorXd ypd = tools::xyz2ypd(xyz);
    auto angle = tools::limit_rad(x[6] + id * 2 * CV_PI / armor_num_);
    return {ypd[0], ypd[1], ypd[2], angle};
  };

  // 防止夹角求差出现异常值
  auto z_subtract = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) -> Eigen::VectorXd {
    Eigen::VectorXd c = a - b;
    c[0] = tools::limit_rad(c[0]);
    c[1] = tools::limit_rad(c[1]);
    c[3] = tools::limit_rad(c[3]);
    return c;
  };

  const Eigen::VectorXd & ypd = armor.ypd_in_world;
  const Eigen::VectorXd & ypr = armor.ypr_in_world;
  Eigen::VectorXd z{{ypd[0], ypd[1], ypd[2], ypr[0]}};  //获得观测量

  ekf_.update(z, H, R, h, z_subtract);
}

Eigen::VectorXd Target::ekf_x() const { return ekf_.x; }

const tools::ExtendedKalmanFilter & Target::ekf() const { return ekf_; }

std::vector<Eigen::Vector4d> Target::armor_xyza_list() const
{
  std::vector<Eigen::Vector4d> _armor_xyza_list;

  for (int i = 0; i < armor_num_; i++) {
    auto angle = tools::limit_rad(ekf_.x[6] + i * 2 * CV_PI / armor_num_);
    Eigen::Vector3d xyz = h_armor_xyz(ekf_.x, i);
    _armor_xyza_list.push_back({xyz[0], xyz[1], xyz[2], angle});
  }
  return _armor_xyza_list;
}

bool Target::diverged() const
{
  auto r_ok = ekf_.x[8] > 0.05 && ekf_.x[8] < 0.5;
  auto l_ok = ekf_.x[8] + ekf_.x[9] > 0.05 && ekf_.x[8] + ekf_.x[9] < 0.5;

  if (r_ok && l_ok) return false;

  tools::logger()->debug("[Target] r={:.3f}, l={:.3f}", ekf_.x[8], ekf_.x[9]);
  return true;
}

bool Target::convergened()
{
  if (this->name != ArmorName::outpost && update_count_ > 3 && !this->diverged()) {
    is_converged_ = true;
  }

  //前哨站特殊判断
  if (this->name == ArmorName::outpost && update_count_ > 10 && !this->diverged()) {
    is_converged_ = true;
  }

  return is_converged_;
}

bool Target::armor_height_known(int id) const
{
  if (!is_outpost_) return true;
  return outpost_height_.known(id) && outpost_height_.sigma(id, t_) <= 0.020;
}

bool Target::outpost_armor_usable(int id, bool require_facing) const
{
  if (!outpost_mode_decided() || !armor_height_known(id)) return false;
  if (!require_facing) return true;
  const double angle = tools::limit_rad(
    ekf_.x[6] + id * 2 * CV_PI / OUTPOST_ARMOR_NUM - std::atan2(ekf_.x[2], ekf_.x[0]));
  if (std::abs(angle) > 70 / 57.3) return false;
  if (outpost_motion_.mode() == OutpostMotion::Mode::stationary) return true;
  return ekf_.x[7] > 0 ? angle < 60 / 57.3 : angle > -60 / 57.3;
}

int Target::outpost_aim_id(bool require_facing) const
{
  int selected = -1;
  double distance = std::numeric_limits<double>::infinity();
  for (int id = 0; id < OUTPOST_ARMOR_NUM; ++id) {
    if (!outpost_armor_usable(id, require_facing)) continue;
    const double d = h_armor_xyz(ekf_.x, id).head<2>().squaredNorm();
    if (d < distance) { distance = d; selected = id; }
  }
  return selected;
}

bool Target::outpost_observation_fresh(std::chrono::steady_clock::time_point now) const
{
  if (!is_outpost_ || !has_outpost_observation_ || now < outpost_observed_t_) return false;
  return now - outpost_observed_t_ <= OUTPOST_OBSERVATION_MAX_AGE;
}

// 计算出装甲板中心的坐标（考虑长短轴）
Eigen::Vector3d Target::h_armor_xyz(const Eigen::VectorXd & x, int id) const
{
  auto angle = tools::limit_rad(x[6] + id * 2 * CV_PI / armor_num_);
  auto use_l_h = (armor_num_ == 4) && (id == 1 || id == 3);

  auto r = (use_l_h) ? x[8] + x[9] : x[8];
  auto armor_x = x[0] - r * std::cos(angle);
  auto armor_y = x[2] - r * std::sin(angle);
  auto armor_z = (use_l_h) ? x[4] + x[10] : x[4];
  if (is_outpost_ && outpost_height_.initialized(id))
    armor_z = outpost_height_.prior_height(id);

  return {armor_x, armor_y, armor_z};
}

Eigen::MatrixXd Target::h_jacobian(const Eigen::VectorXd & x, int id) const
{
  auto angle = tools::limit_rad(x[6] + id * 2 * CV_PI / armor_num_);
  auto use_l_h = (armor_num_ == 4) && (id == 1 || id == 3);

  auto r = (use_l_h) ? x[8] + x[9] : x[8];
  auto dx_da = r * std::sin(angle);
  auto dy_da = -r * std::cos(angle);

  auto dx_dr = -std::cos(angle);
  auto dy_dr = -std::sin(angle);
  auto dx_dl = (use_l_h) ? -std::cos(angle) : 0.0;
  auto dy_dl = (use_l_h) ? -std::sin(angle) : 0.0;

  auto dz_dh = (use_l_h) ? 1.0 : 0.0;

  // clang-format off
  Eigen::MatrixXd H_armor_xyza{
    {1, 0, 0, 0, 0, 0, dx_da, 0, dx_dr, dx_dl,     0},
    {0, 0, 1, 0, 0, 0, dy_da, 0, dy_dr, dy_dl,     0},
    {0, 0, 0, 0, 1, 0,     0, 0,     0,     0, dz_dh},
    {0, 0, 0, 0, 0, 0,     1, 0,     0,     0,     0}
  };
  // clang-format on

  Eigen::VectorXd armor_xyz = h_armor_xyz(x, id);
  Eigen::MatrixXd H_armor_ypd = tools::xyz2ypd_jacobian(armor_xyz);
  // clang-format off
  Eigen::MatrixXd H_armor_ypda{
    {H_armor_ypd(0, 0), H_armor_ypd(0, 1), H_armor_ypd(0, 2), 0},
    {H_armor_ypd(1, 0), H_armor_ypd(1, 1), H_armor_ypd(1, 2), 0},
    {H_armor_ypd(2, 0), H_armor_ypd(2, 1), H_armor_ypd(2, 2), 0},
    {                0,                 0,                 0, 1}
  };
  // clang-format on

  return H_armor_ypda * H_armor_xyza;
}

bool Target::checkinit() { return isinit; }

void Target::update_observed_z_extrema(double z)
{
  observed_z_min_ = std::min(observed_z_min_, z);
  observed_z_max_ = std::max(observed_z_max_, z);
}

bool Target::can_classify_high_low() const
{
  if (fixed_geometry_enabled()) {
    return std::abs(fixed_height_diff_) > 1e-3;
  }
  // 当观测到的 z 振幅明显大于噪声时，允许用作消歧（经验阈值：2cm）
  return (observed_z_max_ - observed_z_min_) > 0.02;
}

bool Target::classify_is_high(double z) const
{
  // 这里的“高/低”只是对 z 的二分，服务于候选消歧，不直接决定 armor_type。
  // - fixed geometry：用 z 与中值的相对关系判断（假设高板 z 更大）
  // - 非 fixed：用观测极值的中点阈值
  const double mid = 0.5 * (observed_z_min_ + observed_z_max_);
  return z > mid;
}

}  // namespace auto_aim
