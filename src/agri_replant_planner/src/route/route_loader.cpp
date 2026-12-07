#include "agri_replant_planner/route/route_loader.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>
#include <unordered_map>
#include <utility>

namespace agri_planner
{
namespace
{

std::string trim(std::string value)
{
  while (!value.empty() && (value.back() == '\r' || value.back() == ' ' || value.back() == '\t')) {
    value.pop_back();
  }
  std::size_t first = 0;
  while (first < value.size() && (value[first] == ' ' || value[first] == '\t')) {
    ++first;
  }
  return value.substr(first);
}

std::vector<std::string> split_csv(const std::string & line)
{
  std::vector<std::string> fields;
  std::stringstream stream(line);
  std::string field;
  while (std::getline(stream, field, ',')) {
    fields.push_back(trim(field));
  }
  if (!line.empty() && line.back() == ',') {
    fields.emplace_back();
  }
  return fields;
}

bool parse_int(const std::string & text, int & value)
{
  try {
    std::size_t consumed = 0;
    value = std::stoi(text, &consumed);
    return consumed == text.size();
  } catch (...) {
    return false;
  }
}

bool parse_double(const std::string & text, double & value)
{
  try {
    std::size_t consumed = 0;
    value = std::stod(text, &consumed);
    return consumed == text.size() && std::isfinite(value);
  } catch (...) {
    return false;
  }
}

bool get_field(
  const std::vector<std::string> & fields,
  const std::unordered_map<std::string, std::size_t> & columns,
  const std::string & name, std::string & value)
{
  const auto it = columns.find(name);
  if (it == columns.end() || it->second >= fields.size()) {
    return false;
  }
  value = fields[it->second];
  return true;
}

}  // namespace

bool RouteLoader::load(
  const std::string & csv_path, int requested_sortie,
  FlightRoute & route, std::string & error)
{
  route = FlightRoute{};
  route.sortie_id = requested_sortie;

  std::ifstream input(csv_path);
  if (!input.is_open()) {
    error = "无法打开航线文件: " + csv_path;
    return false;
  }

  std::string line;
  if (!std::getline(input, line)) {
    error = "航线文件为空: " + csv_path;
    return false;
  }
  auto header = split_csv(line);
  if (!header.empty() && header.front().size() >= 3 &&
    header.front().compare(0, 3, "\xEF\xBB\xBF") == 0)
  {
    header.front().erase(0, 3);
  }

  std::unordered_map<std::string, std::size_t> columns;
  for (std::size_t i = 0; i < header.size(); ++i) {
    columns.emplace(header[i], i);
  }
  for (const auto & required : {"sortie_id", "sequence", "node_id", "x_m", "y_m", "kind"}) {
    if (columns.find(required) == columns.end()) {
      error = "航线文件缺少字段: " + std::string(required);
      return false;
    }
  }

  std::size_t line_number = 1;
  while (std::getline(input, line)) {
    ++line_number;
    if (trim(line).empty()) {
      continue;
    }
    const auto fields = split_csv(line);
    RouteWaypoint point;
    std::string value;
    if (!get_field(fields, columns, "sortie_id", value) || !parse_int(value, point.sortie_id) ||
      !get_field(fields, columns, "sequence", value) || !parse_int(value, point.sequence) ||
      !get_field(fields, columns, "node_id", point.node_id) ||
      !get_field(fields, columns, "x_m", value) || !parse_double(value, point.x_m) ||
      !get_field(fields, columns, "y_m", value) || !parse_double(value, point.y_m) ||
      !get_field(fields, columns, "kind", point.kind))
    {
      error = "第 " + std::to_string(line_number) + " 行格式错误";
      return false;
    }
    if (point.sortie_id != requested_sortie) {
      continue;
    }
    if (get_field(fields, columns, "row_id", value) && !value.empty()) {
      if (!parse_int(value, point.row_id)) {
        error = "第 " + std::to_string(line_number) + " 行 row_id 无法解析";
        return false;
      }
    }
    get_field(fields, columns, "task_id", point.task_id);
    route.waypoints.push_back(std::move(point));
  }

  if (route.waypoints.size() < 2) {
    error = "未找到有效架次或架次航点少于 2 个: sortie_id=" + std::to_string(requested_sortie);
    return false;
  }
  std::sort(
    route.waypoints.begin(), route.waypoints.end(),
    [](const RouteWaypoint & lhs, const RouteWaypoint & rhs) {
      return lhs.sequence < rhs.sequence;
    });

  const auto is_depot = [](const RouteWaypoint & point) {
      return point.kind == "depot" || point.node_id == "DEPOT";
    };
  if (!is_depot(route.waypoints.front()) || !is_depot(route.waypoints.back())) {
    error = "航线必须从 DEPOT 出发并返回 DEPOT";
    return false;
  }
  for (std::size_t i = 1; i < route.waypoints.size(); ++i) {
    const auto & previous = route.waypoints[i - 1];
    const auto & current = route.waypoints[i];
    if (current.sequence <= previous.sequence) {
      error = "sequence 必须严格递增";
      return false;
    }
    if (std::hypot(current.x_m - previous.x_m, current.y_m - previous.y_m) < 1e-6) {
      error = "航线包含相邻重复点: sequence=" + std::to_string(current.sequence);
      return false;
    }
  }
  return true;
}

}  // namespace agri_planner
