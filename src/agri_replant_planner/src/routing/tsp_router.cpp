#include "agri_replant_planner/routing/tsp_router.hpp"

#include <array>
#include <numeric>
#include <stdexcept>
#include <unordered_set>

namespace agri_planner
{

double TSPRouter::quinticDuration(
  double distance_m, double max_speed, double max_accel, double max_jerk)
{
  if (distance_m <= 1.0e-9) {
    return 0.0;
  }
  if (!std::isfinite(distance_m) || !std::isfinite(max_speed) || max_speed <= 0.0 ||
    !std::isfinite(max_accel) || max_accel <= 0.0 ||
    !std::isfinite(max_jerk) || max_jerk <= 0.0)
  {
    throw std::invalid_argument("quinticDuration requires positive finite motion limits");
  }
  // Exact match to agri_replant_bridge::RouteFollower (quintic smoothstep):
  // max |v| = 1.875 * L / T, max |a| = 5.773503 * L / T^2, max |j| = 60 * L / T^3.
  const double t_vel = 1.875 * distance_m / max_speed;
  const double t_acc = std::sqrt(5.773503 * distance_m / max_accel);
  const double t_jrk = std::cbrt(60.0 * distance_m / max_jerk);
  return std::max({t_vel, t_acc, t_jrk});
}

double TSPRouter::scurve7Duration(
  double distance_m, double max_speed, double max_accel, double max_jerk)
{
  if (distance_m <= 1.0e-9) {
    return 0.0;
  }
  if (!std::isfinite(distance_m) || !std::isfinite(max_speed) || max_speed <= 0.0 ||
    !std::isfinite(max_accel) || max_accel <= 0.0 ||
    !std::isfinite(max_jerk) || max_jerk <= 0.0)
  {
    throw std::invalid_argument("scurve7Duration requires positive finite motion limits");
  }
  // Exact match to agri_replant_bridge::_SCurveProfile::from_limits (4 regimes).
  if (max_speed * max_jerk >= max_accel * max_accel) {
    const double t_j = max_accel / max_jerk;
    const double t_a = max_speed / max_accel - t_j;
    const double d_vel = max_speed * (2.0 * t_j + t_a);
    const double d_acc = 2.0 * max_accel * max_accel * max_accel / (max_jerk * max_jerk);
    if (distance_m >= d_vel) {
      const double t_v = (distance_m - d_vel) / max_speed;
      return 4.0 * t_j + 2.0 * t_a + t_v;
    }
    if (distance_m >= d_acc) {
      const double u = 0.5 * (-t_j + std::sqrt(t_j * t_j + 4.0 * distance_m / max_accel));
      const double t_a_eff = std::max(0.0, u - t_j);
      return 4.0 * t_j + 2.0 * t_a_eff;
    }
    return 4.0 * std::cbrt(distance_m / (2.0 * max_jerk));
  }
  const double t_j = std::sqrt(max_speed / max_jerk);
  const double d_vel = 2.0 * max_speed * t_j;
  if (distance_m >= d_vel) {
    const double t_v = (distance_m - d_vel) / max_speed;
    return 4.0 * t_j + t_v;
  }
  return 4.0 * std::cbrt(distance_m / (2.0 * max_jerk));
}

double TSPRouter::legDuration(
  double distance_m, double max_speed, double max_accel, double max_jerk,
  TrajectoryProfile profile)
{
  if (profile == TrajectoryProfile::SCURVE7) {
    return scurve7Duration(distance_m, max_speed, max_accel, max_jerk);
  }
  return quinticDuration(distance_m, max_speed, max_accel, max_jerk);
}

double TSPRouter::computeBreakevenGap(const TSPRouterConfig & cfg)
{
  const double lead = std::max(0.0, cfg.work_lead_distance_m);
  double best_g = 0.30;
  for (int cm = 5; cm <= 400; ++cm) {
    const double g = 0.01 * static_cast<double>(cm);
    if (g <= 2.0 * lead + 0.05) {
      continue;
    }
    const double t_cont = legDuration(
      g + 2.0 * lead, cfg.work_speed_mps, cfg.work_accel_mps2, cfg.work_jerk_mps3,
      cfg.trajectory_profile);
    const double t_split =
      2.0 * legDuration(
      2.0 * lead, cfg.work_speed_mps, cfg.work_accel_mps2, cfg.work_jerk_mps3,
      cfg.trajectory_profile) +
      legDuration(
      g - 2.0 * lead, cfg.transit_speed_mps, cfg.transit_accel_mps2, cfg.transit_jerk_mps3,
      cfg.trajectory_profile) +
      std::max(0.0, cfg.same_row_settle_s);
    if (t_cont <= t_split) {
      best_g = g;
    }
  }
  return best_g;
}

double TSPRouter::effectiveWorkGapThreshold() const
{
  if (cfg_.work_gap_threshold_m > 0.0 && std::isfinite(cfg_.work_gap_threshold_m)) {
    return cfg_.work_gap_threshold_m;
  }
  return computeBreakevenGap(cfg_);
}

Eigen::Vector2d TSPRouter::unitEntry(const MacroUnit & unit, int dir) const
{
  // Mirrors build_flyby_route(preserve_order=True): a single-point row always enters
  // along the +row_axis direction (along - lead -> along + lead).
  if (unit.count <= 1 || dir == 0) {
    return unit.entry_fwd;
  }
  return unit.exit_fwd;
}

Eigen::Vector2d TSPRouter::unitExit(const MacroUnit & unit, int dir) const
{
  if (unit.count <= 1 || dir == 0) {
    return unit.exit_fwd;
  }
  return unit.entry_fwd;
}

MacroUnit TSPRouter::buildUnitFromSorted(
  int row_id, const std::vector<SeedlingPoint> & sorted_members,
  double gap_threshold) const
{
  MacroUnit unit;
  unit.type = sorted_members.size() > 1 ? UnitType::LINE : UnitType::POINT;
  unit.row_id = row_id;
  unit.start = Eigen::Vector2d(sorted_members.front().x, sorted_members.front().y);
  unit.end = Eigen::Vector2d(sorted_members.back().x, sorted_members.back().y);
  unit.mid = 0.5 * (unit.start + unit.end);
  unit.count = static_cast<int>(sorted_members.size());
  unit.members = sorted_members;

  const double lead = std::max(0.0, cfg_.work_lead_distance_m);

  // Split into continuous intra-row WORK segments using exact build_flyby_route rule.
  std::vector<std::pair<std::size_t, std::size_t>> seg_ranges;
  std::size_t seg_start = 0;
  for (std::size_t i = 1; i < sorted_members.size(); ++i) {
    const double d_along = std::abs(
      alongCoord(sorted_members[i]) - alongCoord(sorted_members[i - 1]));
    if (gap_threshold > 0.0 && d_along > gap_threshold + 1.0e-12) {
      seg_ranges.emplace_back(seg_start, i);
      seg_start = i;
    }
  }
  seg_ranges.emplace_back(seg_start, sorted_members.size());
  unit.segment_count = static_cast<int>(seg_ranges.size());

  auto segEntryExit = [&](std::size_t a, std::size_t b)
    -> std::pair<Eigen::Vector2d, Eigen::Vector2d> {
      const auto & first = sorted_members[a];
      const auto & last = sorted_members[b - 1];
      double slope_in = 0.0;
      double slope_out = 0.0;
      if (b - a >= 2) {
        const double d_in = alongCoord(sorted_members[a + 1]) - alongCoord(first);
        if (std::abs(d_in) > 1.0e-6) {
          slope_in = std::clamp(
            (acrossCoord(sorted_members[a + 1]) - acrossCoord(first)) / d_in, -1.0, 1.0);
        }
        const double d_out = alongCoord(last) - alongCoord(sorted_members[b - 2]);
        if (std::abs(d_out) > 1.0e-6) {
          slope_out = std::clamp(
            (acrossCoord(last) - acrossCoord(sorted_members[b - 2])) / d_out, -1.0, 1.0);
        }
      }
      const double entry_along = alongCoord(first) - lead;
      const double exit_along = alongCoord(last) + lead;
      const double entry_across = acrossCoord(first) - slope_in * lead;
      const double exit_across = acrossCoord(last) + slope_out * lead;
      return {makePoint(entry_along, entry_across), makePoint(exit_along, exit_across)};
    };

  double t_internal = 0.0;
  std::vector<std::pair<Eigen::Vector2d, Eigen::Vector2d>> seg_ends;
  seg_ends.reserve(seg_ranges.size());

  for (const auto & [a, b] : seg_ranges) {
    const auto [seg_en, seg_ex] = segEntryExit(a, b);
    seg_ends.emplace_back(seg_en, seg_ex);

    // Sum exact chord length: entry -> members[a..b-1] -> exit
    double chord_len = (Eigen::Vector2d(sorted_members[a].x, sorted_members[a].y) - seg_en).norm();
    for (std::size_t k = a + 1; k < b; ++k) {
      chord_len += std::hypot(
        sorted_members[k].x - sorted_members[k - 1].x,
        sorted_members[k].y - sorted_members[k - 1].y);
    }
    chord_len +=
      (seg_ex - Eigen::Vector2d(sorted_members[b - 1].x, sorted_members[b - 1].y)).norm();

    // Mirror RouteFollower's curvature-aware lateral acceleration limit for curved rows
    // using discrete 3-point Menger curvature along the segment waypoints.
    double seg_speed = cfg_.work_speed_mps;
    if (cfg_.work_lateral_accel_limit_mps2 > 0.0 && b - a >= 3) {
      double max_kappa = 0.0;
      for (std::size_t k = a + 1; k + 1 < b; ++k) {
        const Eigen::Vector2d p0(sorted_members[k - 1].x, sorted_members[k - 1].y);
        const Eigen::Vector2d p1(sorted_members[k].x, sorted_members[k].y);
        const Eigen::Vector2d p2(sorted_members[k + 1].x, sorted_members[k + 1].y);
        const Eigen::Vector2d v01 = p1 - p0;
        const Eigen::Vector2d v12 = p2 - p1;
        const Eigen::Vector2d v02 = p2 - p0;
        const double denom = v01.norm() * v12.norm() * v02.norm();
        if (denom > 1.0e-9) {
          const double area2 = std::abs(v01.x() * v12.y() - v01.y() * v12.x());
          max_kappa = std::max(max_kappa, 2.0 * area2 / denom);
        }
      }
      if (max_kappa > 1.0e-6) {
        const double v_lat = std::sqrt(cfg_.work_lateral_accel_limit_mps2 / max_kappa);
        seg_speed = std::clamp(v_lat, 0.12, cfg_.work_speed_mps);
      }
    }

    t_internal += legDuration(
      chord_len, seg_speed, cfg_.work_accel_mps2, cfg_.work_jerk_mps3,
      cfg_.trajectory_profile);
  }

  for (std::size_t s = 1; s < seg_ends.size(); ++s) {
    const Eigen::Vector2d & prev_exit = seg_ends[s - 1].second;
    const Eigen::Vector2d & next_entry = seg_ends[s].first;
    const double d_along = cfg_.rows_along_north ?
      std::max(0.0, next_entry.y() - prev_exit.y()) :
      std::max(0.0, next_entry.x() - prev_exit.x());
    const double d_across = cfg_.rows_along_north ?
      (next_entry.x() - prev_exit.x()) :
      (next_entry.y() - prev_exit.y());
    t_internal += legDuration(
      std::hypot(d_along, d_across),
      cfg_.transit_speed_mps, cfg_.transit_accel_mps2, cfg_.transit_jerk_mps3,
      cfg_.trajectory_profile) +
      std::max(0.0, cfg_.same_row_settle_s);
  }

  unit.entry_fwd = seg_ends.front().first;
  unit.exit_fwd = seg_ends.back().second;
  unit.internal_time_s = t_internal;
  return unit;
}

std::vector<MacroUnit> TSPRouter::extractMacroUnits(
  const std::vector<SeedlingPoint> & raw_points) const
{
  std::vector<MacroUnit> macro_units;
  if (raw_points.empty()) {
    return macro_units;
  }

  std::map<int, std::vector<SeedlingPoint>> row_groups;
  for (const auto & pt : raw_points) {
    row_groups[pt.row_id].push_back(pt);
  }

  const double gap_threshold = effectiveWorkGapThreshold();
  macro_units.reserve(row_groups.size());
  for (auto & [row_id, group] : row_groups) {
    std::sort(
      group.begin(), group.end(), [this](const SeedlingPoint & a, const SeedlingPoint & b) {
        return cfg_.rows_along_north ? a.y < b.y : a.x < b.x;
      });
    macro_units.push_back(buildUnitFromSorted(row_id, group, gap_threshold));
  }
  return macro_units;
}

double TSPRouter::singleUnitSortieTime(const MacroUnit & unit) const
{
  const double settle = std::max(0.0, cfg_.row_change_settle_s);
  const double overhead = std::max(0.0, cfg_.sortie_overhead_s);
  const double t0 =
    legDuration(
    (unitEntry(unit, 0) - cfg_.depot).norm(),
    cfg_.transit_speed_mps, cfg_.transit_accel_mps2, cfg_.transit_jerk_mps3,
    cfg_.trajectory_profile) +
    settle + unit.internal_time_s +
    legDuration(
    (cfg_.depot - unitExit(unit, 0)).norm(),
    cfg_.transit_speed_mps, cfg_.transit_accel_mps2, cfg_.transit_jerk_mps3,
    cfg_.trajectory_profile) +
    overhead;
  const double t1 =
    legDuration(
    (unitEntry(unit, 1) - cfg_.depot).norm(),
    cfg_.transit_speed_mps, cfg_.transit_accel_mps2, cfg_.transit_jerk_mps3,
    cfg_.trajectory_profile) +
    settle + unit.internal_time_s +
    legDuration(
    (cfg_.depot - unitExit(unit, 1)).norm(),
    cfg_.transit_speed_mps, cfg_.transit_accel_mps2, cfg_.transit_jerk_mps3,
    cfg_.trajectory_profile) +
    overhead;
  return std::min(t0, t1);
}

std::vector<MacroUnit> TSPRouter::splitOversizedUnits(
  const std::vector<MacroUnit> & units,
  double max_sortie_time_s,
  int max_points_per_sortie,
  double gap_threshold) const
{
  std::vector<MacroUnit> result;
  result.reserve(units.size());
  for (const auto & unit : units) {
    if (unit.count <= max_points_per_sortie &&
      singleUnitSortieTime(unit) <= max_sortie_time_s + 1.0e-9)
    {
      result.push_back(unit);
      continue;
    }

    // Extreme oversized row: split monotonically into minimal feasible sub-row chunks.
    std::size_t pos = 0;
    const std::size_t total = unit.members.size();
    while (pos < total) {
      std::size_t best_end = pos;
      std::size_t last_gap_end = pos;
      const std::size_t limit_end = std::min(
        total, pos + static_cast<std::size_t>(max_points_per_sortie));

      for (std::size_t end = pos + 1; end <= limit_end; ++end) {
        std::vector<SeedlingPoint> slice(
          unit.members.begin() + static_cast<std::ptrdiff_t>(pos),
          unit.members.begin() + static_cast<std::ptrdiff_t>(end));
        const MacroUnit cand = buildUnitFromSorted(unit.row_id, slice, gap_threshold);
        if (singleUnitSortieTime(cand) <= max_sortie_time_s + 1.0e-9) {
          best_end = end;
          if (end < total && gap_threshold > 0.0 &&
            std::abs(alongCoord(unit.members[end]) - alongCoord(unit.members[end - 1])) >
            gap_threshold + 1.0e-12)
          {
            last_gap_end = end;
          }
        } else {
          break;
        }
      }

      if (best_end == pos) {
        throw std::runtime_error("单点航程超过架次预算: " + unit.members[pos].node_id);
      }
      // Prefer splitting cleanly at an intra-row gap if we aren't consuming the rest of the row.
      const std::size_t chosen_end =
        (best_end<total && last_gap_end> pos) ? last_gap_end : best_end;
      std::vector<SeedlingPoint> chunk(
        unit.members.begin() + static_cast<std::ptrdiff_t>(pos),
        unit.members.begin() + static_cast<std::ptrdiff_t>(chosen_end));
      result.push_back(buildUnitFromSorted(unit.row_id, chunk, gap_threshold));
      pos = chosen_end;
    }
  }
  return result;
}

TSPRouter::TransitTable TSPRouter::buildTransitTable(
  const std::vector<MacroUnit> & units) const
{
  const int m = static_cast<int>(units.size());
  TransitTable table;
  table.count = m;
  table.depot_to_entry.resize(2 * m, 0.0);
  table.exit_to_depot.resize(2 * m, 0.0);
  table.unit_to_unit.resize(static_cast<std::size_t>(4 * m * m), 0.0);

  const double settle = std::max(0.0, cfg_.row_change_settle_s);
  for (int u = 0; u < m; ++u) {
    for (int d = 0; d < 2; ++d) {
      const Eigen::Vector2d en = unitEntry(units[u], d);
      const Eigen::Vector2d ex = unitExit(units[u], d);
      table.depot_to_entry[2 * u + d] =
        legDuration(
        (en - cfg_.depot).norm(),
        cfg_.transit_speed_mps, cfg_.transit_accel_mps2, cfg_.transit_jerk_mps3,
        cfg_.trajectory_profile) + settle;
      table.exit_to_depot[2 * u + d] =
        legDuration(
        (cfg_.depot - ex).norm(),
        cfg_.transit_speed_mps, cfg_.transit_accel_mps2, cfg_.transit_jerk_mps3,
        cfg_.trajectory_profile);
    }
  }

  for (int u = 0; u < m; ++u) {
    for (int du = 0; du < 2; ++du) {
      const Eigen::Vector2d ex = unitExit(units[u], du);
      const std::size_t row_off = static_cast<std::size_t>((2 * u + du) * (2 * m));
      for (int v = 0; v < m; ++v) {
        if (v == u) {
          continue;
        }
        for (int dv = 0; dv < 2; ++dv) {
          const Eigen::Vector2d en = unitEntry(units[v], dv);
          table.unit_to_unit[row_off + static_cast<std::size_t>(2 * v + dv)] =
            legDuration(
            (en - ex).norm(),
            cfg_.transit_speed_mps, cfg_.transit_accel_mps2, cfg_.transit_jerk_mps3,
            cfg_.trajectory_profile) + settle;
        }
      }
    }
  }
  return table;
}

double TSPRouter::evalOrderDP(
  const std::vector<MacroUnit> & units,
  const std::vector<int> & order,
  const TransitTable & table) const
{
  const int m = static_cast<int>(order.size());
  if (m == 0) {
    return 0.0;
  }
  const int u0 = order[0];
  double dp0 = table.depotTo(u0, 0) + units[u0].internal_time_s;
  double dp1 = table.depotTo(u0, 1) + units[u0].internal_time_s;

  for (int k = 1; k < m; ++k) {
    const int up = order[k - 1];
    const int uc = order[k];
    const double t_int = units[uc].internal_time_s;
    const double next0 = std::min(
      dp0 + table.between(up, 0, uc, 0),
      dp1 + table.between(up, 1, uc, 0)) + t_int;
    const double next1 = std::min(
      dp0 + table.between(up, 0, uc, 1),
      dp1 + table.between(up, 1, uc, 1)) + t_int;
    dp0 = next0;
    dp1 = next1;
  }

  const int um = order.back();
  return std::min(dp0 + table.toDepot(um, 0), dp1 + table.toDepot(um, 1));
}

std::pair<double, std::vector<int>> TSPRouter::solveOrientationsDP(
  const std::vector<MacroUnit> & units,
  const std::vector<int> & order,
  const TransitTable & table) const
{
  const int m = static_cast<int>(order.size());
  if (m == 0) {
    return {0.0, {}};
  }

  std::vector<std::array<int, 2>> parent(static_cast<std::size_t>(m), {0, 0});
  const int u0 = order[0];
  double dp0 = table.depotTo(u0, 0) + units[u0].internal_time_s;
  double dp1 = table.depotTo(u0, 1) + units[u0].internal_time_s;

  for (int k = 1; k < m; ++k) {
    const int up = order[k - 1];
    const int uc = order[k];
    const double t_int = units[uc].internal_time_s;

    const double c00 = dp0 + table.between(up, 0, uc, 0);
    const double c10 = dp1 + table.between(up, 1, uc, 0);
    const int p0 = (c00 <= c10) ? 0 : 1;
    const double next0 = std::min(c00, c10) + t_int;

    const double c01 = dp0 + table.between(up, 0, uc, 1);
    const double c11 = dp1 + table.between(up, 1, uc, 1);
    const int p1 = (c01 <= c11) ? 0 : 1;
    const double next1 = std::min(c01, c11) + t_int;

    parent[static_cast<std::size_t>(k)] = {p0, p1};
    dp0 = next0;
    dp1 = next1;
  }

  const int um = order.back();
  const double tot0 = dp0 + table.toDepot(um, 0);
  const double tot1 = dp1 + table.toDepot(um, 1);
  int dir = (tot0 <= tot1) ? 0 : 1;
  const double best_tot = std::min(tot0, tot1);

  std::vector<int> dirs(static_cast<std::size_t>(m), 0);
  for (int k = m - 1; k >= 0; --k) {
    dirs[static_cast<std::size_t>(k)] = dir;
    dir = parent[static_cast<std::size_t>(k)][static_cast<std::size_t>(dir)];
  }
  return {best_tot, dirs};
}

std::vector<int> TSPRouter::optimizeUnitOrder(
  const std::vector<MacroUnit> & units,
  const TransitTable & table) const
{
  const int m = static_cast<int>(units.size());
  if (m <= 1) {
    std::vector<int> trivial(static_cast<std::size_t>(m));
    std::iota(trivial.begin(), trivial.end(), 0);
    return trivial;
  }

  // Multi-start initial seeds:
  //   1) Monotonic ascending row order
  //   2) Monotonic descending row order
  //   3) Endpoint-aware Nearest-Neighbor from depot
  std::vector<int> asc(static_cast<std::size_t>(m));
  std::iota(asc.begin(), asc.end(), 0);

  std::vector<int> desc(asc.rbegin(), asc.rend());

  std::vector<int> nn;
  nn.reserve(static_cast<std::size_t>(m));
  std::vector<bool> visited(static_cast<std::size_t>(m), false);
  int prev_unit = -1;
  int prev_dir = 0;
  for (int step = 0; step < m; ++step) {
    int best_u = -1;
    int best_d = 0;
    double best_c = std::numeric_limits<double>::infinity();
    for (int u = 0; u < m; ++u) {
      if (visited[static_cast<std::size_t>(u)]) {
        continue;
      }
      for (int d = 0; d < 2; ++d) {
        const double c = (prev_unit < 0) ?
          table.depotTo(u, d) : table.between(prev_unit, prev_dir, u, d);
        if (c < best_c) {
          best_c = c;
          best_u = u;
          best_d = d;
        }
      }
    }
    nn.push_back(best_u);
    visited[static_cast<std::size_t>(best_u)] = true;
    prev_unit = best_u;
    prev_dir = best_d;
  }

  std::vector<int> best_order = asc;
  double best_cost = evalOrderDP(units, asc, table);
  for (const auto & cand : {desc, nn}) {
    const double c = evalOrderDP(units, cand, table);
    if (c < best_cost - 1.0e-6) {
      best_cost = c;
      best_order = cand;
    }
  }

  // Zero-allocation in-place 2-Opt + Or-Opt(1) on exact 2-state Viterbi DP cost.
  bool improved = true;
  int iter = 0;
  constexpr int kMaxIters = 60;
  while (improved && iter++ < kMaxIters) {
    improved = false;

    // 2-Opt segment reversals
    for (int i = 0; i < m - 1; ++i) {
      for (int j = i + 1; j < m; ++j) {
        std::reverse(best_order.begin() + i, best_order.begin() + j + 1);
        const double c = evalOrderDP(units, best_order, table);
        if (c < best_cost - 1.0e-4) {
          best_cost = c;
          improved = true;
        } else {
          std::reverse(best_order.begin() + i, best_order.begin() + j + 1);
        }
      }
    }

    // Or-Opt(1) single-row relocations
    for (int i = 0; i < m; ++i) {
      bool moved = false;
      for (int j = 0; j < m; ++j) {
        if (j == i) {
          continue;
        }
        if (i < j) {
          std::rotate(
            best_order.begin() + i, best_order.begin() + i + 1, best_order.begin() + j + 1);
        } else {
          std::rotate(
            best_order.begin() + j, best_order.begin() + i, best_order.begin() + i + 1);
        }
        const double c = evalOrderDP(units, best_order, table);
        if (c < best_cost - 1.0e-4) {
          best_cost = c;
          improved = true;
          moved = true;
          break;
        }
        // Revert rotation
        if (i < j) {
          std::rotate(
            best_order.begin() + i, best_order.begin() + j, best_order.begin() + j + 1);
        } else {
          std::rotate(
            best_order.begin() + j, best_order.begin() + j + 1, best_order.begin() + i + 1);
        }
      }
      if (moved) {
        break;
      }
    }
  }

  return best_order;
}

std::vector<SeedlingPoint> TSPRouter::expandWithDirections(
  const std::vector<MacroUnit> & units,
  const std::vector<int> & order,
  const std::vector<int> & dirs) const
{
  std::vector<SeedlingPoint> ordered;
  for (std::size_t k = 0; k < order.size(); ++k) {
    const auto & unit = units[static_cast<std::size_t>(order[k])];
    if (unit.count <= 1 || dirs[k] == 0) {
      ordered.insert(ordered.end(), unit.members.begin(), unit.members.end());
    } else {
      ordered.insert(ordered.end(), unit.members.rbegin(), unit.members.rend());
    }
  }
  return ordered;
}

std::vector<SeedlingPoint> TSPRouter::planOrdered(
  const std::vector<SeedlingPoint> & raw_points)
{
  if (raw_points.empty()) {
    return {};
  }
  const auto units = extractMacroUnits(raw_points);
  const auto table = buildTransitTable(units);
  const auto order = optimizeUnitOrder(units, table);
  const auto [cost_s, dirs] = solveOrientationsDP(units, order, table);
  (void)cost_s;
  return expandWithDirections(units, order, dirs);
}

std::vector<Eigen::Vector2d> TSPRouter::plan(const std::vector<SeedlingPoint> & raw_points)
{
  if (raw_points.empty()) {
    return {cfg_.depot};
  }
  const auto ordered = planOrdered(raw_points);
  std::vector<Eigen::Vector2d> flight_wps;
  flight_wps.reserve(ordered.size() + 2);
  flight_wps.push_back(cfg_.depot);
  for (const auto & pt : ordered) {
    flight_wps.emplace_back(pt.x, pt.y);
  }
  flight_wps.push_back(cfg_.depot);
  return flight_wps;
}

std::vector<SortiePlan> TSPRouter::planSorties(
  const std::vector<SeedlingPoint> & raw_points,
  double max_sortie_time_s,
  int max_points_per_sortie)
{
  if (raw_points.empty()) {
    return {};
  }
  if (!std::isfinite(max_sortie_time_s) || max_sortie_time_s <= 0.0 ||
    max_points_per_sortie <= 0)
  {
    throw std::invalid_argument("planSorties requires positive time and point budgets");
  }

  const double gap_threshold = effectiveWorkGapThreshold();
  const auto raw_units = extractMacroUnits(raw_points);
  const auto units = splitOversizedUnits(
    raw_units, max_sortie_time_s, max_points_per_sortie, gap_threshold);

  const auto global_table = buildTransitTable(units);
  const auto global_order = optimizeUnitOrder(units, global_table);

  const int m = static_cast<int>(global_order.size());
  std::vector<MacroUnit> ordered_units;
  ordered_units.reserve(static_cast<std::size_t>(m));
  for (int idx : global_order) {
    ordered_units.push_back(units[static_cast<std::size_t>(idx)]);
  }

  const auto ordered_table = buildTransitTable(ordered_units);
  const double overhead = std::max(0.0, cfg_.sortie_overhead_s);

  // Precompute all feasible contiguous sortie slices [i, j) in O(m^2) using
  // incremental 2-state Viterbi DP updates.
  constexpr double kInf = std::numeric_limits<double>::infinity();
  std::vector<double> seg_cost(
    static_cast<std::size_t>(m) * static_cast<std::size_t>(m + 1), kInf);
  auto segAt = [&](int i, int j) -> double & {
      return seg_cost[static_cast<std::size_t>(i) * static_cast<std::size_t>(m + 1) +
               static_cast<std::size_t>(j)];
    };

  for (int i = 0; i < m; ++i) {
    int pts_sum = 0;
    std::unordered_set<int> used_rows;
    double dp0 = 0.0;
    double dp1 = 0.0;

    for (int j = i + 1; j <= m; ++j) {
      const int u = j - 1;
      pts_sum += ordered_units[static_cast<std::size_t>(u)].count;
      if (pts_sum > max_points_per_sortie) {
        break;
      }
      // Enforce build_flyby_route invariant: each row_id appears as one contiguous run per sortie.
      if (!used_rows.insert(ordered_units[static_cast<std::size_t>(u)].row_id).second) {
        break;
      }

      const double t_int = ordered_units[static_cast<std::size_t>(u)].internal_time_s;
      if (j == i + 1) {
        dp0 = ordered_table.depotTo(u, 0) + t_int;
        dp1 = ordered_table.depotTo(u, 1) + t_int;
      } else {
        const int up = u - 1;
        const double next0 = std::min(
          dp0 + ordered_table.between(up, 0, u, 0),
          dp1 + ordered_table.between(up, 1, u, 0)) + t_int;
        const double next1 = std::min(
          dp0 + ordered_table.between(up, 0, u, 1),
          dp1 + ordered_table.between(up, 1, u, 1)) + t_int;
        dp0 = next0;
        dp1 = next1;
      }

      // Admissible lower-bound pruning: dp0/dp1 are monotonically non-decreasing in j.
      if (std::min(dp0, dp1) + overhead > max_sortie_time_s + 1.0e-9) {
        break;
      }

      const double tot_s = std::min(
        dp0 + ordered_table.toDepot(u, 0),
        dp1 + ordered_table.toDepot(u, 1)) + overhead;
      if (tot_s <= max_sortie_time_s + 1.0e-9) {
        segAt(i, j) = tot_s;
      }
    }
  }

  // Exact DP sortie partitioning:
  // Lexicographically minimize (num_sorties, max_sortie_time, sum_sortie_time).
  struct DPState
  {
    int sorties{std::numeric_limits<int>::max()};
    double max_time{kInf};
    double sum_time{kInf};
    int prev{-1};
  };
  auto isBetter = [](const DPState & a, const DPState & b) {
      if (a.sorties != b.sorties) {
        return a.sorties < b.sorties;
      }
      if (std::abs(a.max_time - b.max_time) > 1.0e-6) {
        return a.max_time < b.max_time;
      }
      return a.sum_time < b.sum_time - 1.0e-6;
    };

  std::vector<DPState> dp(static_cast<std::size_t>(m + 1));
  dp[0] = {0, 0.0, 0.0, -1};
  for (int j = 1; j <= m; ++j) {
    for (int i = 0; i < j; ++i) {
      if (dp[static_cast<std::size_t>(i)].sorties == std::numeric_limits<int>::max()) {
        continue;
      }
      const double cost_ij = segAt(i, j);
      if (!std::isfinite(cost_ij)) {
        continue;
      }
      const DPState cand{
        dp[static_cast<std::size_t>(i)].sorties + 1,
        std::max(dp[static_cast<std::size_t>(i)].max_time, cost_ij),
        dp[static_cast<std::size_t>(i)].sum_time + cost_ij,
        i
      };
      if (isBetter(cand, dp[static_cast<std::size_t>(j)])) {
        dp[static_cast<std::size_t>(j)] = cand;
      }
    }
  }

  if (dp[static_cast<std::size_t>(m)].sorties == std::numeric_limits<int>::max()) {
    throw std::runtime_error("无法在给定架次时间和点数预算内完成可行分架次规划");
  }

  std::vector<std::pair<int, int>> slices;
  for (int cur = m; cur > 0; ) {
    const int prv = dp[static_cast<std::size_t>(cur)].prev;
    slices.emplace_back(prv, cur);
    cur = prv;
  }
  std::reverse(slices.begin(), slices.end());

  // Locally re-optimize each sortie anchored to depot (never worse than DP slice).
  std::vector<SortiePlan> plans;
  plans.reserve(slices.size());
  int sortie_id = 1;
  for (const auto & [lo, hi] : slices) {
    std::vector<MacroUnit> slice_units(
      ordered_units.begin() + lo, ordered_units.begin() + hi);
    const auto local_table = buildTransitTable(slice_units);
    std::vector<int> identity_order(slice_units.size());
    std::iota(identity_order.begin(), identity_order.end(), 0);

    const auto [orig_motion_s, orig_dirs] =
      solveOrientationsDP(slice_units, identity_order, local_table);
    const auto refined_order = optimizeUnitOrder(slice_units, local_table);
    const auto [ref_motion_s, ref_dirs] =
      solveOrientationsDP(slice_units, refined_order, local_table);

    const bool use_refined = (ref_motion_s <= orig_motion_s + 1.0e-6);
    const auto & final_order = use_refined ? refined_order : identity_order;
    const auto & final_dirs = use_refined ? ref_dirs : orig_dirs;
    const double final_time_s = (use_refined ? ref_motion_s : orig_motion_s) + overhead;

    SortiePlan plan_item;
    plan_item.sortie_id = sortie_id++;
    plan_item.points = expandWithDirections(slice_units, final_order, final_dirs);
    plan_item.estimated_time_s = final_time_s;
    int segs = 0;
    for (const auto & u : slice_units) {
      segs += u.segment_count;
    }
    plan_item.segment_count = segs;
    plans.push_back(std::move(plan_item));
  }

  return plans;
}

}  // namespace agri_planner
