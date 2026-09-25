#include "agri_replant_planner/topology/tsp_router.hpp"
#include <iostream>

namespace agri_planner {

std::vector<MacroUnit> TSPRouter::extractMacroUnits(const std::vector<SeedlingPoint>& raw_points) {
    std::vector<MacroUnit> macro_units;
    if (raw_points.empty()) return macro_units;

    // 按 row_id 进行分组
    std::map<int, std::vector<SeedlingPoint>> row_groups;
    for (const auto& pt : raw_points) {
        row_groups[pt.row_id].push_back(pt);
    }

    // 遍历每一垄
    for (auto& [row_id, group] : row_groups) {
        // 顺垄沿 X 坐标升序排列
        std::sort(group.begin(), group.end(), [](const SeedlingPoint& a, const SeedlingPoint& b) {
            return a.x < b.x;
        });

        std::vector<SeedlingPoint> curr_seg;
        for (const auto& pt : group) {
            if (curr_seg.empty()) {
                curr_seg.push_back(pt);
            } else {
                // 判定是否属于同垄连续缺苗（X 距离差在阈值内）
                if (pt.x - curr_seg.back().x <= cfg_.merge_dist_x) {
                    curr_seg.push_back(pt);
                } else {
                    // 打包结算当前线段
                    Eigen::Vector2d s(curr_seg.front().x, curr_seg.front().y);
                    Eigen::Vector2d e(curr_seg.back().x, curr_seg.back().y);
                    macro_units.push_back({
                        curr_seg.size() > 1 ? UnitType::LINE : UnitType::POINT,
                        row_id, s, e, (s + e) * 0.5, static_cast<int>(curr_seg.size())
                    });
                    curr_seg = {pt};
                }
            }
        }

        if (!curr_seg.empty()) {
            Eigen::Vector2d s(curr_seg.front().x, curr_seg.front().y);
            Eigen::Vector2d e(curr_seg.back().x, curr_seg.back().y);
            macro_units.push_back({
                curr_seg.size() > 1 ? UnitType::LINE : UnitType::POINT,
                row_id, s, e, (s + e) * 0.5, static_cast<int>(curr_seg.size())
            });
        }
    }

    return macro_units;
}

std::vector<int> TSPRouter::solveMacroTSP(const std::vector<MacroUnit>& units) {
    // 构造节点集合：第 0 个节点固定为起飞点 depot，后续为各单元 mid 中心点
    std::vector<Eigen::Vector2d> nodes;
    nodes.reserve(units.size() + 1);
    nodes.push_back(cfg_.depot);
    for (const auto& u : units) {
        nodes.push_back(u.mid);
    }

    int N = static_cast<int>(nodes.size());
    std::vector<int> path;
    path.reserve(N + 1);

    // 1. 最近邻（NN）初始化回路
    std::vector<bool> visited(N, false);
    path.push_back(0); // 从 depot 出发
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
    path.push_back(0); // 闭环回到起飞点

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

std::vector<Eigen::Vector2d> TSPRouter::expandPath(const std::vector<MacroUnit>& units, 
                                                   const std::vector<int>& route_indices) {
    std::vector<Eigen::Vector2d> flight_wps;
    flight_wps.push_back(cfg_.depot);

    // route_indices 中首尾是 0 (depot)，中间元素为 units 的索引偏移 (idx - 1)
    for (size_t k = 1; k < route_indices.size() - 1; ++k) {
        int unit_idx = route_indices[k] - 1;
        const auto& u = units[unit_idx];
        const auto& last_pos = flight_wps.back();

        // 自适应选择切入端：比对到 start 和 end 的距离，优先进入最近端
        double dist_to_start = (last_pos - u.start).norm();
        double dist_to_end   = (last_pos - u.end).norm();

        if (dist_to_start <= dist_to_end) {
            flight_wps.push_back(u.start);
            if (u.type == UnitType::LINE) {
                flight_wps.push_back(u.end);
            }
        } else {
            flight_wps.push_back(u.end);
            if (u.type == UnitType::LINE) {
                flight_wps.push_back(u.start);
            }
        }
    }

    flight_wps.push_back(cfg_.depot); // 返回起飞点
    return flight_wps;
}

std::vector<Eigen::Vector2d> TSPRouter::plan(const std::vector<SeedlingPoint>& raw_points) {
    if (raw_points.empty()) return {cfg_.depot};

    // 1. 几何压缩为宏观单元
    auto macro_units = extractMacroUnits(raw_points);

    // 2. 宏观 TSP 拓扑排序
    auto route_indices = solveMacroTSP(macro_units);

    // 3. 自适应顺向展开为最终航线
    return expandPath(macro_units, route_indices);
}

} // namespace agri_planner