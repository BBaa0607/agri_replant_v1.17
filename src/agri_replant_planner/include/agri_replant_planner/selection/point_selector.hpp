#pragma once

#include "agri_replant_planner/routing/tsp_router.hpp"

#include <vector>

namespace agri_planner
{

struct SelectionPoint
{
  SeedlingPoint target;
  int plant_id{0};
  double distance_to_depot_m{0.0};
};

struct SelectionConfig
{
  double min_coverage{0.95};
  double tau_gap_m{0.3};
  double max_segment_span_m{2.0};
  int max_bridge_healthy_holes{3};
  double eps_parallel_m{0.5};
  double eps_perpendicular_m{0.4};
  int min_samples{5};
  bool rows_along_north{false};
};

struct SelectionResult
{
  std::vector<SelectionPoint> selected;
  std::vector<SelectionPoint> excluded;
};

/** Match the E12 S_DBSCAN far-singleton-noise selection rule. */
SelectionResult selectSparsePoints(
  const std::vector<SelectionPoint> & points, const SelectionConfig & config);

}  // namespace agri_planner
