/**
 * @file target.hpp
 * @brief 自动瞄准系统目标跟踪�? * @details 该文件定义了Target类，用于跟踪和预测装甲板目标的状�? */

#ifndef AUTO_AIM__TARGET_HPP
#define AUTO_AIM__TARGET_HPP

#include <Eigen/Dense>
#include <array>
#include <chrono>
#include <limits>
#include <optional>
#include <queue>
#include <string>
#include <vector>

#include "tasks/auto_aim/armor.hpp"
#include "outpost_height.hpp"
#include "tools/extended_kalman_filter.hpp"

namespace auto_aim
{

/**
 * @brief 目标跟踪�? * @details 使用扩展卡尔曼滤波器跟踪装甲板目标的状态，包括位置、速度、角度等
 */
class Target
{
public:
  static constexpr int OUTPOST_ARMOR_NUM = 3;
  static constexpr double OUTPOST_SPIN_SPEED = 0.8 * CV_PI;
  static constexpr int OUTPOST_DIR_MIN_SAMPLES = 6;
  static constexpr double OUTPOST_DIR_MIN_SPAN = 0.04;
  static constexpr double OUTPOST_YAW_NOISE = 0.035;
  static constexpr int OUTPOST_HEIGHT_CONFIRM_FRAMES = 3;
  static constexpr int OUTPOST_REMAP_CONFIRM_FRAMES = 5;
  static constexpr double OUTPOST_HEIGHT_RESIDUAL_TOLERANCE = 0.025;
  static constexpr double OUTPOST_PENDING_CONSISTENCY_TOLERANCE = 0.035;
  static constexpr double OUTPOST_MAX_HEIGHT_OFFSET = 0.65;
  static constexpr std::chrono::milliseconds OUTPOST_OBSERVATION_MAX_AGE{300};
  static constexpr std::chrono::milliseconds OUTPOST_HEIGHT_OBSERVATION_MAX_GAP{400};

  ArmorName name = ArmorName::not_armor;  /**< @brief 装甲板名�?*/
  ArmorType armor_type = ArmorType::small;  /**< @brief 装甲板类�?*/
  ArmorPriority priority = ArmorPriority::fifth;  /**< @brief 装甲板优先级 */
  bool jumped = false;      /**< @brief 是否发生跳跃 */
  int last_id = 0;          /**< @brief 最后更新的装甲板ID，仅用于调试 */

  /**
   * @brief 默认构造函�?   */
  Target() = default;

  /**
   * @brief 基于装甲板信息的构造函�?   * @param armor 装甲板对�?   * @param t 时间�?   * @param radius 装甲板半�?   * @param armor_num 装甲板数�?   * @param P0_dig 初始协方差对角线向量
   */
  Target(
    const Armor & armor, std::chrono::steady_clock::time_point t, double radius, int armor_num,
    Eigen::VectorXd P0_dig, double fixed_low_armor_distance = 0.0,
    double fixed_high_armor_distance = 0.0, double fixed_height_diff = 0.0);

  /**
   * @brief 简化的构造函�?   * @param x X坐标
   * @param vyaw Yaw角速度
   * @param radius 装甲板半�?   * @param h 高度
   */
  Target(double x, double vyaw, double radius, double h);

  void set_fixed_geometry(
    double fixed_low_armor_distance, double fixed_high_armor_distance, double fixed_height_diff);

  bool fixed_geometry_enabled() const;

  /**
   * @brief 根据时间戳进行状态预�?   * @param t 当前时间�?   */
  void predict(std::chrono::steady_clock::time_point t);

  /**
   * @brief 根据时间间隔进行状态预�?   * @param dt 时间间隔（秒�?   */
  void predict(double dt);

  /**
   * @brief 使用新的装甲板观测数据更新状�?   * @param armor 新的装甲板观测数�?   */
  void update(const Armor & armor);

  /**
   * @brief 获取扩展卡尔曼滤波器的状态向�?   * @return 当前状态向�?   */
  Eigen::VectorXd ekf_x() const;

  /**
   * @brief 获取扩展卡尔曼滤波器对象的常量引�?   * @return 扩展卡尔曼滤波器对象的常量引�?   */
  const tools::ExtendedKalmanFilter & ekf() const;

  /**
   * @brief 获取所有装甲板的XYZA坐标列表
   * @return 装甲板坐标向量列�?   */
  std::vector<Eigen::Vector4d> armor_xyza_list() const;

  /**
   * @brief 检查滤波器是否发散
   * @return 如果发散返回true，否则返回false
   */
  bool diverged() const;

  /**
   * @brief 检查滤波器是否收敛
   * @return 如果收敛返回true，否则返回false
   */
  bool convergened();

  bool outpost_armor_usable(int id, bool require_facing = true) const;
  int outpost_aim_id(bool require_facing = true) const;
  bool armor_height_known(int id) const;
  bool outpost_observation_fresh(std::chrono::steady_clock::time_point now) const;

  bool isinit = false;      /**< @brief 是否已初始化 */

  /**
   * @brief 检查初始化状�?   * @return 初始化状�?   */
  bool checkinit();

private:
  int armor_num_ = 0;       /**< @brief 装甲板数�?*/
  int switch_count_ = 0;    /**< @brief 切换计数 */
  int update_count_ = 0;    /**< @brief 更新计数 */

  bool is_switch_ = false;  /**< @brief 是否切换状�?*/
  bool is_converged_ = false;  /**< @brief 是否收敛 */
  bool is_outpost_ = false;

  std::chrono::steady_clock::time_point outpost_observed_t_{};
  bool has_outpost_observation_ = false;
  OutpostHeight outpost_height_{
    OUTPOST_HEIGHT_CONFIRM_FRAMES, OUTPOST_REMAP_CONFIRM_FRAMES,
    OUTPOST_HEIGHT_RESIDUAL_TOLERANCE, OUTPOST_PENDING_CONSISTENCY_TOLERANCE,
    OUTPOST_HEIGHT_OBSERVATION_MAX_GAP};
  double outpost_initial_z_ = 0.0;
  std::array<std::chrono::steady_clock::time_point, OUTPOST_ARMOR_NUM> outpost_planar_t_{};
  std::array<bool, OUTPOST_ARMOR_NUM> outpost_has_planar_{};

  // 前哨站转向判定：对 ±0.8π、 0 三个假设分别预测装甲板 yaw，比较累积残差
  bool outpost_dir_decided_ = false;
  int outpost_dir_n_ = 0;
  int outpost_dir_id0_ = 0;
  double outpost_dir_yaw0_ = 0.0;
  std::chrono::steady_clock::time_point outpost_dir_t0_{};
  std::array<double, 3> outpost_dir_sse_{0.0, 0.0, 0.0};
  std::array<double, 3> outpost_dir_sum_{0.0, 0.0, 0.0};
  void try_decide_outpost_direction(int id, double yaw, std::chrono::steady_clock::time_point t);

  tools::ExtendedKalmanFilter ekf_;     /**< @brief 扩展卡尔曼滤波器 */
  std::chrono::steady_clock::time_point t_{};  /**< @brief 最后更新时间戳 */

  bool fixed_geometry_enabled_{false};
  double fixed_low_armor_distance_{0.0};
  double fixed_high_armor_distance_{0.0};
  double fixed_height_diff_{0.0};

  void apply_fixed_geometry();

  double observed_z_min_{std::numeric_limits<double>::infinity()};
  double observed_z_max_{-std::numeric_limits<double>::infinity()};

  void update_observed_z_extrema(double z);
  bool can_classify_high_low() const;
  bool classify_is_high(double z) const;

  /**
   * @brief 使用YPDA算法更新装甲板观测（yaw, pitch, distance, angle�?   * @param armor 装甲板观测数�?   * @param id 装甲板ID
   */
  void update_ypda(const Armor & armor, int id);

  void update_outpost_planar(const Armor & armor, int id);
  void sync_outpost_height();

  /**
   * @brief 计算装甲板在世界坐标系下的XYZ坐标
   * @param x 状态向�?   * @param id 装甲板ID
   * @return 装甲板XYZ坐标
   */
  Eigen::Vector3d h_armor_xyz(const Eigen::VectorXd & x, int id) const;

  /**
   * @brief 计算观测函数的雅可比矩阵
   * @param x 状态向�?   * @param id 装甲板ID
   * @return 雅可比矩�?   */
  Eigen::MatrixXd h_jacobian(const Eigen::VectorXd & x, int id) const;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__TARGET_HPP