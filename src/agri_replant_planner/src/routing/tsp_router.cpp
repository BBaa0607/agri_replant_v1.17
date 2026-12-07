#include "agri_replant_planner/routing/tsp_router.hpp"
#include <iostream>

namespace agri_planner
{

std::vector<MacroUnit> TSPRouter::extractMacroUnits(const std::vector<SeedlingPoint> & raw_points)
{
  std::vector<MacroUnit> macro_units;
  if (raw_points.empty()) {return macro_units;}

  // 按 row_id 进行分组
  std::map<int, std::vector<SeedlingPoint>> row_groups;
  for (const auto & pt : raw_points) {
    row_groups[pt.row_id].push_back(pt);
  }

  // One unit per row keeps every service point in a single, contiguous pass.
  for (auto & [row_id, group] : row_groups) {
    // Sort along the explicitly selected row axis; ENU itself is not rotated.
    std::sort(
      group.begin(), group.end(), [this](const SeedlingPoint & a, const SeedlingPoint & b) {
        return cfg_.rows_along_north ? a.y < b.y : a.x < b.x;
      });

    Eigen::Vector2d s(group.front().x, group.front().y);
    Eigen::Vector2d e(group.back().x, group.back().y);
    macro_units.push_back(
      {group.size() > 1 ? UnitType::LINE : UnitType::POINT,
        row_id, s, e, (s + e) * 0.5, static_cast<int>(group.size()), group});
  }

  return macro_units;
}

std::vector<int> TSPRouter::solveMacroTSP(const std::vector<MacroUnit> & units)
{
  // 构造节点集合：第 0 个节点固定为起飞点 depot，后续为各单元 mid 中心点
  std::vector<Eigen::Vector2d> nodes;
  nodes.reserve(units.size() + 1);
  nodes.push_back(cfg_.depot);
  for (const auto & u : units) {
    nodes.push_back(u.mid);
  }

  int N = static_cast<int>(nodes.size());
  std::vector<int> path;
  path.reserve(N + 1);

  // 1. 最近邻（NN）初始化回路
  std::vector<bool> visited(N, false);
  path.push_back(0);   // 从 depot 出发
  visited[0] = true;
  int curr = 0;

  for (int step = 1; step < N; ++step) {
    int next_node = -1;
    double min_val = std::numeric_limits<double>::max();
    for (int i = 1; i < N; ++i) {
      if (!visited[i]) {
        double c = cost(nodes[curr], nodes[i]);
        if (c < min_val) {
          min_val = c;
          next_node = i;
        }
      }
    }
    path.push_back(next_node);
    visited[next_node] = true;
    curr = next_node;
  }
  path.push_back(0);   // 闭环回到起飞点

  // 2. 2-Opt 局部搜索消除各向异性交叉边
  bool improved = true;
  int max_iters = 1000;
  int iter = 0;

  while (improved && iter++ < max_iters) {
    improved = false;
    for (size_t i = 1; i < path.size() - 2; ++i) {
      for (size_t j = i + 1; j < path.size() - 1; ++j) {
        double d1 = cost(nodes[path[i - 1]], nodes[path[i]]) +
          cost(nodes[path[j]], nodes[path[j + 1]]);
        double d2 = cost(nodes[path[i - 1]], nodes[path[j]]) +
          cost(nodes[path[i]], nodes[path[j + 1]]);

        if (d2 < d1 - 1e-6) {
          std::reverse(path.begin() + i, path.begin() + j + 1);
          improved = true;
        }
      }
    }
  }

  return path;
}

std::vector<Eigen::Vector2d> TSPRouter::expandPath(
  const std::vector<MacroUnit> & units,
  const std::vector<int> & route_indices)
{
  std::vector<Eigen::Vector2d> flight_wps{cfg_.depot};
  for (const auto & point : expandOrdered(units, route_indices)) {
    flight_wps.emplace_back(point.x, point.y);
  }
  flight_wps.push_back(cfg_.depot);   // 返回起飞点
  return flight_wps;
}

std::vector<SeedlingPoint> TSPRouter::expandOrdered(
  const std::vector<MacroUnit> & units, const std::vector<int> & route_indices)
{
  std::vector<SeedlingPoint> ordered;
  Eigen::Vector2d current = cfg_.depot;
  for (size_t k = 1; k + 1 < route_indices.size(); ++k) {
    const auto & unit = units[route_indices[k] - 1];
    if ((current - unit.start).norm() <= (current - unit.end).norm()) {
      ordered.insert(ordered.end(), unit.members.begin(), unit.members.end());
      current = unit.end;
    } else {
      ordered.insert(ordered.end(), unit.members.rbegin(), unit.members.rend());
      current = unit.start;
    }
  }
  return ordered;
}

std::vector<SeedlingPoint> TSPRouter::planOrdered(
  const std::vector<SeedlingPoint> & raw_points)
{
  if (raw_points.empty()) {return {};}
  auto units = extractMacroUnits(raw_points);
  return expandOrdered(units, solveMacroTSP(units));
}

std::vector<Eigen::Vector2d> TSPRouter::plan(const std::vector<SeedlingPoint> & raw_points)
{
  if (raw_points.empty()) {
    return {cfg_.depot};
  }

  // 1. 几何压缩为宏观单元
  auto macro_units = extractMacroUnits(raw_points);

  // 2. 宏观 TSP 拓扑排序
  auto route_indices = solveMacroTSP(macro_units);

  // 3. 自适应顺向展开为最终航线
  return expandPath(macro_units, route_indices);
}

} // namespace agri_planner
