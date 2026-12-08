#include "agri_replant_planner/routing/tsp_router.hpp"

#include <cmath>
#include <iostream>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{

void require(bool condition, const std::string & message)
{
  if (!condition) {
    throw std::runtime_error("TEST FAILED: " + message);
  }
}

agri_planner::TSPRouterConfig make5620Config(const Eigen::Vector2d & depot)
{
  agri_planner::TSPRouterConfig cfg;
  cfg.depot = depot;
  cfg.rows_along_north = false;
  cfg.work_speed_mps = 0.3;
  cfg.transit_speed_mps = 2.0;
  cfg.work_accel_mps2 = 0.35;
  cfg.transit_accel_mps2 = 1.0;
  cfg.work_jerk_mps3 = 1.0;
  cfg.transit_jerk_mps3 = 1.5;
  cfg.work_lead_distance_m = 0.10;
  cfg.work_gap_threshold_m = 0.0;  // auto g*
  cfg.row_change_settle_s = 1.30;
  cfg.same_row_settle_s = 0.65;
  cfg.sortie_overhead_s = 15.0;
  return cfg;
}

void testQuinticAndBreakeven()
{
  // Exact match to RouteFollower quintic smoothstep limits:
  // Short distance: jerk-limited; medium: accel-limited; long: velocity-limited.
  const double t_short = agri_planner::TSPRouter::quinticDuration(0.2, 0.3, 0.35, 1.0);
  require(
    std::abs(t_short - std::cbrt(60.0 * 0.2 / 1.0)) < 1e-9,
    "0.2m WORK should be jerk-limited");

  const double t_long = agri_planner::TSPRouter::quinticDuration(10.0, 0.3, 0.35, 1.0);
  require(
    std::abs(t_long - 1.875 * 10.0 / 0.3) < 1e-9,
    "10.0m WORK should be velocity-limited");

  const auto cfg = make5620Config({0.0, 0.0});
  const double g_star = agri_planner::TSPRouter::computeBreakevenGap(cfg);
  require(
    std::abs(g_star - 1.18) < 0.02,
    "gz_5620 analytical Quintic break-even g* should be 1.18 m, got " + std::to_string(g_star));

  // Verify 7-segment S-Curve closed-form regimes & gz_5620 g* = 1.74 m
  const double ts_work = agri_planner::TSPRouter::scurve7Duration(10.0, 0.3, 0.35, 1.0);
  require(
    std::abs(ts_work - (10.0 / 0.3 + 0.3 / 0.35 + 0.35 / 1.0)) < 1e-6,
    "10m S-curve WORK duration mismatch");
  const double ts_transit = agri_planner::TSPRouter::scurve7Duration(20.0, 2.0, 1.0, 1.5);
  require(
    std::abs(ts_transit - (20.0 / 2.0 + 2.0 / 1.0 + 1.0 / 1.5)) < 1e-6,
    "20m S-curve TRANSIT duration mismatch");
  const double ts_short = agri_planner::TSPRouter::scurve7Duration(0.05, 0.3, 0.35, 1.0);
  require(
    std::abs(ts_short - 4.0 * std::cbrt(0.05 / 2.0)) < 1e-6,
    "short jerk-limited S-curve duration mismatch");
  const double ts_tri = agri_planner::TSPRouter::scurve7Duration(2.0, 0.2, 1.0, 1.0);
  require(
    std::abs(ts_tri - (2.0 / 0.2 + 2.0 * std::sqrt(0.2))) < 1e-6,
    "triangular-accel S-curve duration mismatch");

  auto cfg_s = cfg;
  cfg_s.trajectory_profile = agri_planner::TrajectoryProfile::SCURVE7;
  const double g_star_s = agri_planner::TSPRouter::computeBreakevenGap(cfg_s);
  require(
    std::abs(g_star_s - 1.74) < 0.02,
    "gz_5620 analytical S-curve7 break-even g* should be 1.74 m, got " + std::to_string(g_star_s));
}

void testEndpointViterbiAvoidsBacktracking()
{
  // Construct 4 parallel rows whose midpoints deceive midpoint-TSP, while exact
  // endpoint-DP cleanly sweeps rows in boustrophedon order without backtracking.
  std::vector<agri_planner::SeedlingPoint> pts;
  int id = 1;
  auto add = [&](int row, double x, double y) {
      pts.push_back({id, row, x, y, "P" + std::to_string(id)});
      ++id;
    };
  // Row 0: x in [0, 20], y = 0 (mid = 10)
  add(0, 0.0, 0.0);
  add(0, 20.0, 0.0);
  // Row 1: x in [18, 20], y = 0.6 (mid = 19, right next to Row 0 east exit!)
  add(1, 18.0, 0.6);
  add(1, 20.0, 0.6);
  // Row 2: x in [0, 18], y = 1.2 (mid = 9, east entry at 18 right next to Row 1 west exit!)
  add(2, 0.0, 1.2);
  add(2, 18.0, 1.2);

  auto cfg = make5620Config({-1.0, 0.0});
  cfg.work_gap_threshold_m = 1.18;
  agri_planner::TSPRouter router(cfg);
  const auto ordered = router.planOrdered(pts);
  require(ordered.size() == pts.size(), "All targets must be conserved");

  // Row 0 should be traversed eastbound (0 -> 20), then Row 1 westbound (20 -> 18),
  // then Row 2 westbound (18 -> 0) back to depot at (-1, 0)!
  require(ordered[0].row_id == 0 && ordered[0].x == 0.0, "Start at Row 0 west end");
  require(ordered[1].row_id == 0 && ordered[1].x == 20.0, "Exit Row 0 east end");
  require(ordered[2].row_id == 1 && ordered[2].x == 20.0, "Enter Row 1 east end");
  require(ordered[3].row_id == 1 && ordered[3].x == 18.0, "Exit Row 1 west end");
  require(ordered[4].row_id == 2 && ordered[4].x == 18.0, "Enter Row 2 east end");
  require(ordered[5].row_id == 2 && ordered[5].x == 0.0, "Exit Row 2 west end near depot");
}

void testBalancedSortiePartitionEliminatesTinyTail()
{
  // 6 identical rows of 10 points each (60 points total), with max_points = 55.
  // Greedy forward splitting would produce [50, 10] (tiny 1-row tail!),
  // whereas Balanced DP minimizes max sortie time and splits evenly [30, 30].
  std::vector<agri_planner::SeedlingPoint> pts;
  int id = 1;
  for (int r = 0; r < 6; ++r) {
    for (int k = 0; k < 10; ++k) {
      pts.push_back(
        {
          id, r, 1.0 + 0.5 * static_cast<double>(k), 0.3 * static_cast<double>(r),
          "R" + std::to_string(r) + "_P" + std::to_string(k)
        });
      ++id;
    }
  }

  auto cfg = make5620Config({-2.0, 0.75});
  cfg.work_gap_threshold_m = 1.18;
  agri_planner::TSPRouter router(cfg);
  const auto sorties = router.planSorties(pts, 460.0, 55);

  require(sorties.size() == 2, "Expected exactly 2 sorties");
  require(
    sorties[0].points.size() == 30 && sorties[1].points.size() == 30,
    "Balanced DP should split 6 symmetric rows evenly 30/30, got " +
    std::to_string(sorties[0].points.size()) + "/" +
    std::to_string(sorties[1].points.size()));

  std::set<std::string> seen;
  for (const auto & s : sorties) {
    require(s.estimated_time_s <= 460.0 + 1e-6, "Each sortie must respect 460s budget");
    for (const auto & p : s.points) {
      require(seen.insert(p.node_id).second, "No duplicate targets across sorties");
    }
  }
  require(seen.size() == pts.size(), "All targets must be conserved across sorties");
}

void testOversizedSingleRowSplitAndNorthAxis()
{
  // Single row with 12 points along North axis, max_points_per_sortie = 5 -> must split cleanly.
  std::vector<agri_planner::SeedlingPoint> pts;
  for (int i = 0; i < 12; ++i) {
    pts.push_back(
      {
        i + 1, 7, 1.0, static_cast<double>(i) * 0.4, "N_" + std::to_string(i + 1)
      });
  }
  auto cfg = make5620Config({0.0, -1.0});
  cfg.rows_along_north = true;
  cfg.work_gap_threshold_m = 1.18;
  agri_planner::TSPRouter router(cfg);
  const auto sorties = router.planSorties(pts, 460.0, 5);

  require(sorties.size() == 3, "12-pt row with cap 5 should split into 3 sorties");
  std::size_t total = 0;
  for (const auto & s : sorties) {
    require(s.points.size() <= 5, "Each sortie must respect max_points_per_sortie");
    total += s.points.size();
  }
  require(total == 12, "All 12 points must be conserved");
}

}  // namespace

int main()
{
  try {
    testQuinticAndBreakeven();
    testEndpointViterbiAvoidsBacktracking();
    testBalancedSortiePartitionEliminatesTinyTail();
    testOversizedSingleRowSplitAndNorthAxis();
    std::cout << "ALL test_tsp_router TESTS PASSED" << std::endl;
    return 0;
  } catch (const std::exception & e) {
    std::cerr << e.what() << std::endl;
    return 1;
  }
}
