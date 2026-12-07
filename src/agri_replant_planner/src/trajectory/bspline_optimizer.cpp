#include "agri_replant_planner/trajectory/bspline_optimizer.hpp"

namespace agri_planner
{

std::vector<Eigen::Vector2d> BSplineOptimizer::removeDuplicates(
  const std::vector<Eigen::Vector2d> & pts, double eps)
{
  if (pts.empty()) {
    return {};
  }
  std::vector<Eigen::Vector2d> cleaned;
  cleaned.reserve(pts.size());
  cleaned.push_back(pts.front());

  for (size_t i = 1; i < pts.size(); ++i) {
    if ((pts[i] - cleaned.back()).norm() > eps) {
      cleaned.push_back(pts[i]);
    }
  }
  return cleaned;
}

void BSplineOptimizer::fitUniformBSpline(const std::vector<Eigen::Vector2d> & waypoints)
{
  // 边界钳位扩展：首尾各复制两点以确保轨迹严格穿过首尾端点
  control_pts_.clear();
  if (waypoints.empty()) {return;}

  control_pts_.push_back(waypoints.front());
  control_pts_.push_back(waypoints.front());
  for (const auto & pt : waypoints) {
    control_pts_.push_back(pt);
  }
  control_pts_.push_back(waypoints.back());
  control_pts_.push_back(waypoints.back());
}

void BSplineOptimizer::evaluate(
  double u, Eigen::Vector2d & pos, Eigen::Vector2d & vel,
  Eigen::Vector2d & acc, double du_dt) const
{
  // 经典 3 次均匀 B 样条基函数矩阵形式 (C2 连续)
  static const Eigen::Matrix4d M = (Eigen::Matrix4d() <<
    -1.0, 3.0, -3.0, 1.0,
    3.0, -6.0, 3.0, 0.0,
    -3.0, 0.0, 3.0, 0.0,
    1.0, 4.0, 1.0, 0.0
  ).finished() / 6.0;

  int n_spans = static_cast<int>(control_pts_.size()) - 3;
  if (n_spans <= 0) {return;}

  // 计算当前参数 u 落在哪个样条跨度区间
  double scaled_u = std::clamp(u, 0.0, 1.0) * n_spans;
  int idx = static_cast<int>(scaled_u);
  if (idx >= n_spans) {idx = n_spans - 1;}
  double t = scaled_u - idx;

  Eigen::Vector4d T_pos(t * t * t, t * t, t, 1.0);
  Eigen::Vector4d T_vel(3.0 * t * t, 2.0 * t, 1.0, 0.0);
  Eigen::Vector4d T_acc(6.0 * t, 2.0, 0.0, 0.0);

  Eigen::Matrix<double, 2, 4> P;
  for (int i = 0; i < 4; ++i) {
    P.col(i) = control_pts_[idx + i];
  }

  // 样条微分平坦代数计算
  pos = P * (M * T_pos);
  vel = P * (M * T_vel) * (n_spans * du_dt);
  acc = P * (M * T_acc) * std::pow(n_spans * du_dt, 2);
}

std::vector<TrajectoryPoint> BSplineOptimizer::sampleByTime(double total_time) const
{
  std::vector<TrajectoryPoint> traj;
  if (total_time <= 1e-9 || control_pts_.empty()) {
    return traj;
  }
  int n_samples = static_cast<int>(std::ceil(total_time / cfg_.sample_dt)) + 1;
  traj.reserve(n_samples);

  double du_dt = 1.0 / total_time;
  for (int i = 0; i < n_samples; ++i) {
    double current_t = std::min(i * cfg_.sample_dt, total_time);
    double u = current_t / total_time;

    Eigen::Vector2d pos, vel, acc;
    evaluate(u, pos, vel, acc, du_dt);

    TrajectoryPoint pt;
    pt.t = current_t;
    pt.x = pos.x(); pt.y = pos.y(); pt.z = 0.0;
    pt.vx = vel.x(); pt.vy = vel.y(); pt.vz = 0.0;
    pt.ax = acc.x(); pt.ay = acc.y(); pt.az = 0.0;
    traj.push_back(pt);
  }
  return traj;
}

std::vector<TrajectoryPoint> BSplineOptimizer::enforceSpeedLimit(double base_time, bool & converged)
{
  double current_time = base_time;
  double target_v = cfg_.v_max * cfg_.speed_safety_factor;
  std::vector<TrajectoryPoint> traj;
  converged = false;

  for (int iter = 0; iter < cfg_.max_speed_adjust_iter; ++iter) {
    traj = sampleByTime(current_time);

    double max_v = 0.0;
    for (const auto & p : traj) {
      max_v = std::max(max_v, std::hypot(p.vx, p.vy));
    }

    if (max_v <= target_v) {
      converged = true;
      total_time_ = current_time;
      return traj;
    }

    // 根据反比例关系放大总运行时间 (v ∝ 1/T)
    double scale = max_v / target_v;
    current_time *= (scale * 1.05);     // 附带 5% 安全裕度
  }

  total_time_ = current_time;
  return traj;
}

TrajectoryMetrics BSplineOptimizer::validate(
  const std::vector<TrajectoryPoint> & traj,
  const std::vector<Eigen::Vector2d> & waypoints) const
{
  TrajectoryMetrics m;
  m.total_time = traj.back().t;

  // 1. 最大速度与加速度统计
  for (const auto & p : traj) {
    m.v_max = std::max(m.v_max, std::hypot(p.vx, p.vy));
    m.a_max = std::max(m.a_max, std::hypot(p.ax, p.ay));
  }

  // 2. 轨迹总长度
  for (size_t i = 1; i < traj.size(); ++i) {
    m.traj_length += std::hypot(traj[i].x - traj[i - 1].x, traj[i].y - traj[i - 1].y);
  }

  // 3. 航点跟踪最大误差
  for (const auto & wp : waypoints) {
    double min_dist = std::numeric_limits<double>::max();
    for (const auto & p : traj) {
      min_dist = std::min(min_dist, std::hypot(p.x - wp.x(), p.y - wp.y()));
    }
    m.max_deviation = std::max(m.max_deviation, min_dist);
  }

  m.all_passed = (m.v_max <= cfg_.v_max * 1.01) &&
    (m.a_max <= cfg_.a_max * 1.01) &&
    (m.max_deviation <= cfg_.deviation_tolerance);
  return m;
}

std::vector<TrajectoryPoint> BSplineOptimizer::optimize(
  const std::vector<Eigen::Vector2d> & waypoints,
  TrajectoryMetrics & metrics)
{
  auto cleaned = removeDuplicates(waypoints);
  if (cleaned.empty()) {
    metrics = TrajectoryMetrics{};
    return {};
  }
  if (cleaned.size() == 1) {
    TrajectoryPoint point;
    point.x = cleaned.front().x();
    point.y = cleaned.front().y();
    metrics.total_time = 0.0;
    metrics.traj_length = 0.0;
    metrics.max_deviation = 0.0;
    metrics.all_passed = true;
    return {point};
  }
  fitUniformBSpline(cleaned);

  // 估算路径总长与基准时间
  double raw_length = 0.0;
  for (size_t i = 1; i < cleaned.size(); ++i) {
    raw_length += (cleaned[i] - cleaned[i - 1]).norm();
  }
  double base_time = std::max(raw_length / cfg_.cruise_speed, cfg_.sample_dt);

  // 迭代时间缩放施加速度边界约束
  bool converged = false;
  auto traj = enforceSpeedLimit(base_time, converged);

  metrics = validate(traj, cleaned);
  return traj;
}

} // namespace agri_planner
