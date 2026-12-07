#pragma once

#include <vector>
#include <cmath>
#include <algorithm>
#include <limits>
#include <map>
#include <string>
#include <Eigen/Dense>

namespace agri_planner
{

// 原始农田缺苗点定义（包含垄号）
struct SeedlingPoint
{
  int id{0};
  int row_id{0};
  double x{0.0};    // 顺垄方向坐标 (m)
  double y{0.0};    // 跨垄方向坐标 (m)
  std::string node_id;
};

// 宏观规划单元类型
enum class UnitType
{
  POINT,
  LINE
};

// 几何压缩后的宏观决策单元
struct MacroUnit
{
  UnitType type{UnitType::POINT};
  int row_id{0};
  Eigen::Vector2d start{0.0, 0.0};
  Eigen::Vector2d end{0.0, 0.0};
  Eigen::Vector2d mid{0.0, 0.0};
  int count{1};
  std::vector<SeedlingPoint> members;
};

// 拓扑规划器配置参数
struct TSPRouterConfig
{
  double merge_dist_x{0.3};        // 保留给分段规划的距离阈值 (m)
  double row_penalty{3.0};         // 跨垄航程惩罚系数 (>= 1.0)
  Eigen::Vector2d depot{0.0, 0.0};   // 起飞/返回基准点 (ENU)
  bool rows_along_north{false};     // false: 东西向行；true: 南北向行
};

class TSPRouter
{
public:
  explicit TSPRouter(TSPRouterConfig config = TSPRouterConfig())
  : cfg_(std::move(config)) {}

  /**
   * @brief 求解全局有序农田航点
   * @param raw_points 原始散乱缺苗点列表
   * @return 消除交叉、顺垄优先的全局飞行有序航点
   */
  std::vector<Eigen::Vector2d> plan(const std::vector<SeedlingPoint> & raw_points);

  /** Ordered service targets, with every original node ID retained. */
  std::vector<SeedlingPoint> planOrdered(const std::vector<SeedlingPoint> & raw_points);

private:
  TSPRouterConfig cfg_;

  // 1. 数据压缩：同垄连续缺苗提取为宏观线段
  std::vector<MacroUnit> extractMacroUnits(const std::vector<SeedlingPoint> & raw_points);

  // 2. 带跨垄惩罚的各向异性代价函数
  inline double cost(const Eigen::Vector2d & p1, const Eigen::Vector2d & p2) const
  {
    double dx = p1.x() - p2.x();
    double dy = p1.y() - p2.y();
    return cfg_.rows_along_north ?
           std::sqrt(std::pow(cfg_.row_penalty * dx, 2) + dy * dy) :
           std::sqrt(dx * dx + std::pow(cfg_.row_penalty * dy, 2));
  }

  // 3. 求解宏观节点的访问顺序（NN + 2-Opt）
  std::vector<int> solveMacroTSP(const std::vector<MacroUnit> & units);

  // 4. 航迹自适应朝向展开
  std::vector<Eigen::Vector2d> expandPath(
    const std::vector<MacroUnit> & units,
    const std::vector<int> & route_indices);
  std::vector<SeedlingPoint> expandOrdered(
    const std::vector<MacroUnit> & units,
    const std::vector<int> & route_indices);
};

} // namespace agri_planner
