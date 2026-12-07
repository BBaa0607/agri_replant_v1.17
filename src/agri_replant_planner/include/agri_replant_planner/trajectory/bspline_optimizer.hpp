#pragma once

#include <vector>
#include <string>
#include <cmath>
#include <iostream>
#include <algorithm>
#include <limits>
#include <utility>
#include <Eigen/Dense>

namespace agri_planner
{

// 轨迹采样点结构体
struct TrajectoryPoint
{
  double t{0.0};
  double x{0.0}, y{0.0}, z{0.0};
  double vx{0.0}, vy{0.0}, vz{0.0};
  double ax{0.0}, ay{0.0}, az{0.0};
};

// 约束校验指标
struct TrajectoryMetrics
{
  double v_max{0.0};
  double a_max{0.0};
  double max_deviation{0.0};
  double total_time{0.0};
  double traj_length{0.0};
  bool all_passed{false};
};

// 规划参数配置
struct PlannerConfig
{
  double v_max{3.0};                    // 最大允许速度 m/s
  double a_max{5.0};                    // 最大允许加速度 m/s^2
  double cruise_speed{1.5};             // 巡航速度 m/s
  double sample_dt{0.02};               // 采样周期 s
  double speed_safety_factor{0.95};     // 速度安全裕度
  int max_speed_adjust_iter{5};         // 速度时间缩放最大迭代次数
  double deviation_tolerance{0.15};     // 允许偏差阈值 m
};

class BSplineOptimizer
{
public:
  explicit BSplineOptimizer(PlannerConfig config)
  : cfg_(std::move(config)) {}

  // 主接口：输入离散航点，输出带时间戳的光滑轨迹
  std::vector<TrajectoryPoint> optimize(
    const std::vector<Eigen::Vector2d> & waypoints,
    TrajectoryMetrics & metrics);

private:
  PlannerConfig cfg_;
  std::vector<Eigen::Vector2d> control_pts_;
  double total_time_{0.0};

  // 去除过近重复点
  std::vector<Eigen::Vector2d> removeDuplicates(
    const std::vector<Eigen::Vector2d> & pts,
    double eps = 1e-4);

  // 生成均匀 B 样条控制点
  void fitUniformBSpline(const std::vector<Eigen::Vector2d> & waypoints);

  // 时间重映射与速度边界压制
  std::vector<TrajectoryPoint> enforceSpeedLimit(double base_time, bool & converged);

  // 轨迹采样（0阶位置，1阶速度，2阶加速度）
  std::vector<TrajectoryPoint> sampleByTime(double total_time) const;

  // 单点 B 样条求值 (De Boor 矩阵形式)
  void evaluate(
    double u, Eigen::Vector2d & pos, Eigen::Vector2d & vel, Eigen::Vector2d & acc,
    double du_dt) const;

  // 约束与指标校验
  TrajectoryMetrics validate(
    const std::vector<TrajectoryPoint> & traj,
    const std::vector<Eigen::Vector2d> & waypoints) const;
};

} // namespace agri_planner
