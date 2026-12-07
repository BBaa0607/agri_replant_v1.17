#include "agri_replant_planner/selection/point_selector.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <numeric>
#include <stdexcept>
#include <unordered_set>

namespace agri_planner
{
namespace
{
struct Segment
{
  std::vector<std::size_t> members;
  double min_along{0.0};
  double max_along{0.0};
  double center_across{0.0};
};
}  // namespace

SelectionResult selectSparsePoints(
  const std::vector<SelectionPoint> & points, const SelectionConfig & config)
{
  if (!(config.min_coverage > 0.0 && config.min_coverage <= 1.0) ||
    config.tau_gap_m <= 0.0 || config.max_segment_span_m <= 0.0 ||
    config.max_bridge_healthy_holes < 0 || config.eps_parallel_m <= 0.0 ||
    config.eps_perpendicular_m <= 0.0 || config.min_samples <= 0)
  {throw std::invalid_argument("invalid sparse-point selection parameters");}

  SelectionResult result;
  if (points.empty()) {return result;}
  const auto along = [&](std::size_t index) {
      return config.rows_along_north ? points[index].target.y : points[index].target.x;
    };
  const auto across = [&](std::size_t index) {
      return config.rows_along_north ? points[index].target.x : points[index].target.y;
    };

  std::map<int, std::vector<std::size_t>> rows;
  for (std::size_t i = 0; i < points.size(); ++i) {
    rows[points[i].target.row_id].push_back(i);
  }
  std::vector<Segment> segments;
  for (auto & [row_id, indices] : rows) {
    (void)row_id;
    std::sort(
      indices.begin(), indices.end(), [&](std::size_t lhs, std::size_t rhs) {
        if (along(lhs) != along(rhs)) {return along(lhs) < along(rhs);}
        if (points[lhs].plant_id != points[rhs].plant_id) {
          return points[lhs].plant_id < points[rhs].plant_id;
        }
        return points[lhs].target.node_id < points[rhs].target.node_id;
      });
    std::vector<std::size_t> current;
    int bridged = 0;
    auto flush = [&]() {
        if (current.empty()) {return;}
        Segment segment;
        segment.members = current;
        segment.min_along = along(current.front());
        segment.max_along = along(current.back());
        for (auto index : current) {
          segment.center_across += across(index);
        }
        segment.center_across /= static_cast<double>(current.size());
        segments.push_back(std::move(segment));
        current.clear();
        bridged = 0;
      };
    for (auto index : indices) {
      if (!current.empty()) {
        const auto previous = current.back();
        const int new_holes = std::max(
          0, points[index].plant_id -
          points[previous].plant_id - 1);
        if (along(index) - along(previous) > config.tau_gap_m + 1e-12 ||
          along(index) - along(current.front()) > config.max_segment_span_m + 1e-12 ||
          bridged + new_holes > config.max_bridge_healthy_holes)
        {flush();} else {bridged += new_holes;}
      }
      current.push_back(index);
    }
    flush();
  }

  std::vector<std::vector<std::size_t>> neighbors(segments.size());
  std::vector<int> weights(segments.size(), 0);
  for (std::size_t i = 0; i < segments.size(); ++i) {
    for (std::size_t j = 0; j < segments.size(); ++j) {
      double gap = 0.0;
      if (segments[i].max_along < segments[j].min_along) {
        gap = segments[j].min_along - segments[i].max_along;
      } else if (segments[j].max_along < segments[i].min_along) {
        gap = segments[i].min_along - segments[j].max_along;
      }
      const double cross = std::abs(
        segments[i].center_across -
        segments[j].center_across);
      if (std::hypot(
          gap / config.eps_parallel_m,
          cross / config.eps_perpendicular_m) <= 1.0 + 1e-12)
      {
        neighbors[i].push_back(j);
        weights[i] += static_cast<int>(segments[j].members.size());
      }
    }
  }
  std::vector<bool> core(segments.size(), false);
  for (std::size_t i = 0; i < segments.size(); ++i) {
    core[i] = weights[i] >= config.min_samples;
  }
  std::unordered_set<std::size_t> noise_singletons;
  for (std::size_t i = 0; i < segments.size(); ++i) {
    if (segments[i].members.size() != 1) {continue;}
    const bool has_core_neighbor = std::any_of(
      neighbors[i].begin(), neighbors[i].end(),
      [&](std::size_t index) {return core[index];});
    if (!has_core_neighbor) {noise_singletons.insert(segments[i].members.front());}
  }

  std::vector<double> distances;
  distances.reserve(points.size());
  for (const auto & point : points) {
    distances.push_back(point.distance_to_depot_m);
  }
  std::sort(distances.begin(), distances.end());
  const std::size_t quantile_index = static_cast<std::size_t>(
    std::ceil(0.75 * static_cast<double>(distances.size() - 1)));
  const double threshold = distances[quantile_index];
  std::vector<std::size_t> eligible;
  for (auto index : noise_singletons) {
    if (points[index].distance_to_depot_m >= threshold) {eligible.push_back(index);}
  }
  std::sort(
    eligible.begin(), eligible.end(), [&](std::size_t lhs, std::size_t rhs) {
      if (points[lhs].distance_to_depot_m != points[rhs].distance_to_depot_m) {
        return points[lhs].distance_to_depot_m > points[rhs].distance_to_depot_m;
      }
      return points[lhs].target.node_id < points[rhs].target.node_id;
    });
  const auto max_exclusions = static_cast<std::size_t>(
    std::floor((1.0 - config.min_coverage) * static_cast<double>(points.size())));
  if (eligible.size() > max_exclusions) {eligible.resize(max_exclusions);}
  const std::unordered_set<std::size_t> excluded_indices(eligible.begin(), eligible.end());
  for (std::size_t i = 0; i < points.size(); ++i) {
    if (excluded_indices.count(i)) {result.excluded.push_back(points[i]);} else {
      result.selected.push_back(points[i]);
    }
  }
  return result;
}

}  // namespace agri_planner
