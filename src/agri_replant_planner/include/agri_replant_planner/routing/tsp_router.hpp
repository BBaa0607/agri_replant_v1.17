#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Dense>

namespace agri_planner
{

// 原始农田缺苗点定义（包含垄号）
struct SeedlingPoint
{
  int id{0};
  int row_id{0};
  double x{0.0};    // East (m)
  double y{0.0};    // North (m)
  std::string node_id;
};

// 宏观规划单元类型
enum class UnitType
{
  POINT,
  LINE
};

// 几何压缩后的宏观决策单元（通常对应一整条作业行，极端超长行时可为行内子段）
struct MacroUnit
{
  UnitType type{UnitType::POINT};
  int row_id{0};
  Eigen::Vector2d start{0.0, 0.0};
  Eigen::Vector2d end{0.0, 0.0};
  Eigen::Vector2d mid{0.0, 0.0};
  Eigen::Vector2d entry_fwd{0.0, 0.0};
  Eigen::Vector2d exit_fwd{0.0, 0.0};
  int count{1};
  int segment_count{1};
  double internal_time_s{0.0};
  std::vector<SeedlingPoint> members;
};

// 单个均衡架次的规划结果
struct SortiePlan
{
  int sortie_id{1};
  std::vector<SeedlingPoint> points;
  double estimated_time_s{0.0};
  int segment_count{0};
};

// 轨迹时间律类型（与执行层 agri_replant_bridge::RouteFollower 精确对齐）
enum class TrajectoryProfile
{
  QUINTIC,
  SCURVE7
};

// 动力学一致的拓扑与架次规划配置参数
struct TSPRouterConfig
{
  double merge_dist_x{0.3};          // 保留兼容字段
  double row_penalty{3.0};           // 保留兼容字段
  Eigen::Vector2d depot{0.0, 0.0};   // 起飞/返回基准点 (ENU)
  bool rows_along_north{false};      // false: 东西向行；true: 南北向行

  // 与执行层 RouteFollower 精确对齐的动力学与轨迹时间律参数
  TrajectoryProfile trajectory_profile{TrajectoryProfile::QUINTIC};
  double work_speed_mps{0.3};
  double transit_speed_mps{2.0};
  double work_accel_mps2{0.5};
  double transit_accel_mps2{2.0};
  double work_jerk_mps3{2.0};
  double transit_jerk_mps3{4.0};
  double work_lateral_accel_limit_mps2{0.0};  // <= 0 关闭弯行侧向限速
  double work_lead_distance_m{0.10};
  // 行内作业连续合并阈值 (m)；<= 0.0 时按动力学自动推导解析临界值 g*
  double work_gap_threshold_m{0.30};
  // 闭环入段稳态与起降固定开销（与 SITL/实机标定一致）
  double row_change_settle_s{1.30};
  double same_row_settle_s{0.65};
  double sortie_overhead_s{15.0};
};

class TSPRouter
{
public:
  explicit TSPRouter(TSPRouterConfig config = TSPRouterConfig())
  : cfg_(std::move(config)) {}

  /**
   * @brief 与执行层 RouteFollower 完全一致的五次平滑多项式运动时长 (s)
   */
  static double quinticDuration(
    double distance_m, double max_speed, double max_accel, double max_jerk);

  /**
   * @brief 与执行层 RouteFollower 完全一致的对称 7 段 S-Curve 恒速巡航运动时长 (s)
   */
  static double scurve7Duration(
    double distance_m, double max_speed, double max_accel, double max_jerk);

  /**
   * @brief 按选定轨迹律计算起止静止单段运动时长 (s)
   */
  static double legDuration(
    double distance_m, double max_speed, double max_accel, double max_jerk,
    TrajectoryProfile profile);

  /**
   * @brief 解析计算给定动力学包线下的行内作业/转场临界间隔 g* (m)
   *
   * 当行内相邻靶点间距 <= g* 时，连续低速作业比“刹车停稳-切转场-再稳态入行”
   * 更省时且消除高频启停冲击。
   */
  static double computeBreakevenGap(const TSPRouterConfig & cfg);

  /**
   * @brief 返回实际生效的行内合并阈值 (m)
   */
  double effectiveWorkGapThreshold() const;

  /**
   * @brief 求解全局有序农田航点（含首尾 depot）
   */
  std::vector<Eigen::Vector2d> plan(const std::vector<SeedlingPoint> & raw_points);

  /**
   * @brief 求解全局有序补苗靶点（保留全部原始 node_id）
   *
   * 使用动力学一致端点代价 + 2-状态 Viterbi DP + 2-Opt/Or-Opt 局部搜索。
   */
  std::vector<SeedlingPoint> planOrdered(const std::vector<SeedlingPoint> & raw_points);

  /**
   * @brief 动力学一致全局排序 + 精确动态规划（DP）均衡架次划分
   *
   * 字典序优化目标：
   *   1) 总架次数 K 最少；
   *   2) 最大单架次时长 max_k T_k 最小（均衡电池负载与抗风裕度）；
   *   3) 全田总航时 sum_k T_k 最短，且对每个独立架次以起降点为锚点局部精修。
   */
  std::vector<SortiePlan> planSorties(
    const std::vector<SeedlingPoint> & raw_points,
    double max_sortie_time_s,
    int max_points_per_sortie);

private:
  TSPRouterConfig cfg_;

  struct TransitTable
  {
    int count{0};
    std::vector<double> depot_to_entry;   // [2 * u + d]
    std::vector<double> exit_to_depot;    // [2 * u + d]
    std::vector<double> unit_to_unit;     // [(2 * u + du) * (2 * count) + (2 * v + dv)]

    double depotTo(int u, int dir) const {return depot_to_entry[2 * u + dir];}
    double toDepot(int u, int dir) const {return exit_to_depot[2 * u + dir];}
    double between(int u, int du, int v, int dv) const
    {
      return unit_to_unit[(2 * u + du) * (2 * count) + (2 * v + dv)];
    }
  };

  double alongCoord(const SeedlingPoint & pt) const
  {
    return cfg_.rows_along_north ? pt.y : pt.x;
  }

  double acrossCoord(const SeedlingPoint & pt) const
  {
    return cfg_.rows_along_north ? pt.x : pt.y;
  }

  Eigen::Vector2d makePoint(double along_v, double across_v) const
  {
    return cfg_.rows_along_north ?
           Eigen::Vector2d(across_v, along_v) :
           Eigen::Vector2d(along_v, across_v);
  }

  Eigen::Vector2d unitEntry(const MacroUnit & unit, int dir) const;
  Eigen::Vector2d unitExit(const MacroUnit & unit, int dir) const;

  MacroUnit buildUnitFromSorted(
    int row_id, const std::vector<SeedlingPoint> & sorted_members,
    double gap_threshold) const;

  std::vector<MacroUnit> extractMacroUnits(const std::vector<SeedlingPoint> & raw_points) const;

  std::vector<MacroUnit> splitOversizedUnits(
    const std::vector<MacroUnit> & units,
    double max_sortie_time_s,
    int max_points_per_sortie,
    double gap_threshold) const;

  double singleUnitSortieTime(const MacroUnit & unit) const;

  TransitTable buildTransitTable(const std::vector<MacroUnit> & units) const;

  double evalOrderDP(
    const std::vector<MacroUnit> & units,
    const std::vector<int> & order,
    const TransitTable & table) const;

  std::pair<double, std::vector<int>> solveOrientationsDP(
    const std::vector<MacroUnit> & units,
    const std::vector<int> & order,
    const TransitTable & table) const;

  std::vector<int> optimizeUnitOrder(
    const std::vector<MacroUnit> & units,
    const TransitTable & table) const;

  std::vector<SeedlingPoint> expandWithDirections(
    const std::vector<MacroUnit> & units,
    const std::vector<int> & order,
    const std::vector<int> & dirs) const;
};

}  // namespace agri_planner
