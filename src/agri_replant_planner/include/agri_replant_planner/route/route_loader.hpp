#pragma once

#include <string>
#include <vector>

namespace agri_planner
{

/** One row of the E12 route_waypoints.csv export. */
struct RouteWaypoint
{
  int sortie_id{0};
  int sequence{0};
  std::string node_id;
  double x_m{0.0};
  double y_m{0.0};
  int row_id{-1};
  std::string kind;
  std::string task_id;
};

struct FlightRoute
{
  int sortie_id{0};
  std::vector<RouteWaypoint> waypoints;
};

/**
 * Load and validate one sortie from an E12 route export.
 *
 * The loader deliberately keeps the CSV representation instead of silently
 * re-optimising it. This makes the route executed by PX4 traceable to the
 * Windows experiment result and keeps the planner node deterministic.
 */
class RouteLoader
{
public:
  static bool load(
    const std::string & csv_path, int sortie_id,
    FlightRoute & route, std::string & error);
};

}  // namespace agri_planner
