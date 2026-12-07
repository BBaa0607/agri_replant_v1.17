#include "agri_replant_planner/route/route_loader.hpp"
#include "agri_replant_planner/selection/point_selector.hpp"
#include "agri_replant_planner/routing/tsp_router.hpp"

#include <agri_replant_msgs/msg/agri_targets.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>

namespace agri_planner
{
namespace
{
std::vector<std::string> fields(const std::string & line)
{
  std::vector<std::string> result;
  std::string field;
  bool quoted = false;
  for (std::size_t i = 0; i < line.size(); ++i) {
    const char c = line[i];
    if (c == '"') {
      if (quoted && i + 1 < line.size() && line[i + 1] == '"') {field += '"'; ++i;} else {
        quoted = !quoted;
      }
    } else if (c == ',' && !quoted) {
      result.push_back(field);
      field.clear();
    } else if (c != '\r') {field += c;}
  }
  if (quoted) {throw std::runtime_error("CSV 引号未闭合");}
  result.push_back(field);
  return result;
}

std::vector<SelectionPoint> load_points(
  const std::string & file, const Eigen::Vector2d & depot,
  const std::string & row_axis)
{
  std::ifstream stream(file);
  if (!stream) {throw std::runtime_error("无法打开输入点文件: " + file);}
  std::string line;
  if (!std::getline(stream, line)) {throw std::runtime_error("输入点文件为空");}
  if (line.compare(0, 3, "\xEF\xBB\xBF") == 0) {line.erase(0, 3);}
  const auto header = fields(line);
  std::unordered_map<std::string, std::size_t> columns;
  for (std::size_t i = 0; i < header.size(); ++i) {
    columns[header[i]] = i;
  }
  for (const char * name : {"node_id", "x_m", "y_m", "row_id"}) {
    if (!columns.count(name)) {throw std::runtime_error("输入点文件缺少字段: " + std::string(name));}
  }
  std::vector<SelectionPoint> points;
  std::set<std::string> ids;
  std::size_t row_number = 1;
  while (std::getline(stream, line)) {
    ++row_number;
    if (line.empty()) {continue;}
    const auto row = fields(line);
    auto get = [&](const std::string & name) -> std::string {
        const auto index = columns.at(name);
        if (index >= row.size()) {throw std::runtime_error("CSV 字段不足");}
        return row[index];
      };
    try {
      if (columns.count("is_missing")) {
        const auto value = get("is_missing");
        if (value != "True" && value != "true" && value != "1" &&
          value != "yes" && value != "y") {continue;}
      }
      SelectionPoint record;
      auto & point = record.target;
      point.node_id = get("node_id");
      point.x = std::stod(get("x_m"));
      point.y = std::stod(get("y_m"));
      point.row_id = std::stoi(get("row_id"));
      point.id = static_cast<int>(points.size() + 1);
      const double along = row_axis == "north" ? point.y : point.x;
      record.plant_id = columns.count("plant_id") ?
        std::stoi(get("plant_id")) : static_cast<int>(std::llround(along / 0.1));
      record.distance_to_depot_m = columns.count("distance_to_depot_m") ?
        std::stod(get("distance_to_depot_m")) :
        std::hypot(point.x - depot.x(), point.y - depot.y());
      if (point.node_id.empty() || point.node_id == "DEPOT" ||
        point.node_id.find(',') != std::string::npos ||
        !std::isfinite(point.x) || !std::isfinite(point.y) || point.row_id < 0 ||
        !std::isfinite(record.distance_to_depot_m) ||
        !ids.insert(point.node_id).second)
      {throw std::runtime_error("无效或重复的靶点 ID / 坐标 / 行号");}
      if (columns.count("row_id_verified") && get("row_id_verified") != "True" &&
        get("row_id_verified") != "true" && get("row_id_verified") != "1")
      {throw std::runtime_error("row_id 尚未确认");}
      if (columns.count("validation_flag") && get("validation_flag") != "ok") {
        throw std::runtime_error("validation_flag 非 ok");
      }
      points.push_back(record);
    } catch (const std::exception & error) {
      throw std::runtime_error(
              "输入点文件第 " + std::to_string(row_number) +
              " 行错误: " + error.what());
    }
  }
  if (points.empty()) {throw std::runtime_error("没有有效补苗点");}
  return points;
}

void write_cpp_route(
  const std::string & input_file, const std::string & output_dir,
  const Eigen::Vector2d & depot, double max_sortie_time_s,
  int max_points_per_sortie, double work_speed_mps, double transit_speed_mps,
  int requested_sortie, const std::string & row_axis, double min_coverage,
  double work_gap_threshold_m)
{
  const auto points = load_points(input_file, depot, row_axis);
  SelectionConfig selection_config;
  selection_config.min_coverage = min_coverage;
  selection_config.rows_along_north = row_axis == "north";
  const auto selection = selectSparsePoints(points, selection_config);
  std::vector<SeedlingPoint> selected_targets;
  selected_targets.reserve(selection.selected.size());
  for (const auto & point : selection.selected) {
    selected_targets.push_back(point.target);
  }
  TSPRouterConfig cfg;
  cfg.depot = depot;
  cfg.rows_along_north = row_axis == "north";
  TSPRouter router(cfg);
  const auto ordered = router.planOrdered(selected_targets);
  if (ordered.size() != selected_targets.size()) {
    throw std::runtime_error("TSP 靶点数量不守恒");
  }

  const auto path = std::filesystem::path(output_dir) / "route_waypoints.csv";
  const auto selection_path = std::filesystem::path(output_dir) / "selection.csv";
  std::filesystem::create_directories(path.parent_path());
  if (std::filesystem::exists(path) || std::filesystem::exists(selection_path)) {
    throw std::runtime_error("规划结果已存在，禁止覆盖: " + output_dir);
  }
  // Construct the complete export before creating the result file. A rejected
  // point or sortie must not leave a misleading partial route behind.
  std::ostringstream output;
  output << "sortie_id,sequence,node_id,x_m,y_m,row_id,kind,task_id\n";
  output << std::setprecision(12);
  int sortie = 1;
  int sequence = 0;
  int count = 0;
  int last_row = -1;
  double estimated_s = 30.0;
  Eigen::Vector2d current = depot;
  auto depot_row = [&]() {
      output << sortie << ',' << sequence++ << ",DEPOT," << depot.x() << ',' <<
        depot.y() << ",-1,depot,\n";
    };
  depot_row();
  for (const auto & point : ordered) {
    Eigen::Vector2d destination(point.x, point.y);
    const bool same_row = count > 0 && point.row_id == last_row;
    const double along_gap = std::abs(
      row_axis == "north" ?
      destination.y() - current.y() : destination.x() - current.x());
    const bool work_leg = same_row && along_gap <= work_gap_threshold_m + 1e-12;
    const double speed = work_leg ? work_speed_mps : transit_speed_mps;
    const double leg_s = 1.875 * (destination - current).norm() / speed;
    const double return_s = 1.875 * (destination - depot).norm() / transit_speed_mps;
    const double segment_overhead_s = work_leg ? 0.0 : (same_row ? 3.0 : 10.0);
    if (count > 0 && (count >= max_points_per_sortie ||
      estimated_s + leg_s + return_s + segment_overhead_s > max_sortie_time_s))
    {
      depot_row();
      ++sortie;
      sequence = 0;
      count = 0;
      last_row = -1;
      current = depot;
      estimated_s = 30.0;
      depot_row();
    }
    const bool new_row = count == 0 || point.row_id != last_row;
    const bool new_work_leg = !new_row &&
      std::abs(
      row_axis == "north" ? destination.y() - current.y() :
      destination.x() - current.x()) <= work_gap_threshold_m + 1e-12;
    const double new_speed = new_work_leg ? work_speed_mps : transit_speed_mps;
    estimated_s += 1.875 * (destination - current).norm() / new_speed +
      (new_work_leg ? 0.0 : (new_row ? 10.0 : 3.0));
    if (estimated_s + 1.875 * (destination - depot).norm() / transit_speed_mps >
      max_sortie_time_s)
    {throw std::runtime_error("单点航程超过架次预算: " + point.node_id);}
    output << sortie << ',' << sequence++ << ',' << point.node_id << ',' <<
      point.x << ',' << point.y << ',' << point.row_id << ",service,\n";
    current = destination;
    last_row = point.row_id;
    ++count;
  }
  depot_row();
  if (requested_sortie < 1 || requested_sortie > sortie) {
    throw std::runtime_error(
            "sortie_id 超出 C++ 规划结果范围 1.." +
            std::to_string(sortie));
  }
  std::ofstream file(path);
  if (!file) {throw std::runtime_error("无法写入规划结果: " + path.string());}
  file << output.str();
  file.close();
  if (!file) {throw std::runtime_error("写入规划结果失败: " + path.string());}
  std::set<std::string> excluded_ids;
  for (const auto & point : selection.excluded) {
    excluded_ids.insert(point.target.node_id);
  }
  std::ofstream selection_file(selection_path);
  if (!selection_file) {
    throw std::runtime_error("无法写入筛选记录: " + selection_path.string());
  }
  selection_file << "node_id,selected,reason,distance_to_depot_m\n" <<
    std::setprecision(12);
  for (const auto & point : points) {
    const bool excluded = excluded_ids.count(point.target.node_id) > 0;
    selection_file << point.target.node_id << ',' <<
      (excluded ? "False,far_singleton_noise," : "True,kept,") <<
      point.distance_to_depot_m << '\n';
  }
  selection_file.close();
  if (!selection_file) {throw std::runtime_error("写入筛选记录失败");}
}
}  // namespace

class RoutePlannerNode final : public rclcpp::Node
{
public:
  RoutePlannerNode()
  : Node("route_planner_node")
  {
    route_file_ = declare_parameter<std::string>("route_file", "");
    const auto input_file = declare_parameter<std::string>("input_file", "");
    const auto output_dir = declare_parameter<std::string>("output_dir", "");
    const double depot_x = declare_parameter<double>("depot_x_m", 1.0e9);
    const double depot_y = declare_parameter<double>("depot_y_m", 1.0e9);
    const double max_sortie_time = declare_parameter<double>("max_sortie_time_s", 460.0);
    const int max_points = declare_parameter<int>("max_points_per_sortie", 200);
    const double work_speed = declare_parameter<double>("work_speed_mps", 0.3);
    const double transit_speed = declare_parameter<double>("transit_speed_mps", 2.0);
    const auto row_axis = declare_parameter<std::string>("row_axis", "east");
    const double min_coverage = declare_parameter<double>("min_coverage", 0.95);
    const double work_gap_threshold = declare_parameter<double>("work_gap_threshold_m", 0.3);
    sortie_id_ = declare_parameter<int>("sortie_id", 1);
    flight_altitude_m_ = declare_parameter<double>("flight_altitude_m", 2.0);
    frame_id_ = declare_parameter<std::string>("frame_id", "agri_enu");
    publish_period_s_ = declare_parameter<double>("publish_period_s", 1.0);

    if (!input_file.empty()) {
      if (output_dir.empty() || (row_axis != "east" && row_axis != "north") ||
        !std::isfinite(depot_x) || !std::isfinite(depot_y) ||
        std::abs(depot_x) >= 1.0e8 || std::abs(depot_y) >= 1.0e8 ||
        !std::isfinite(max_sortie_time) || max_sortie_time <= 0.0 ||
        max_points <= 0 || !std::isfinite(work_speed) || work_speed <= 0.0 ||
        !std::isfinite(transit_speed) || transit_speed <= 0.0 ||
        !std::isfinite(min_coverage) || min_coverage <= 0.0 || min_coverage > 1.0 ||
        !std::isfinite(work_gap_threshold) || work_gap_threshold <= 0.0)
      {throw std::runtime_error("C++ 规划需要 output_dir、显式 depot_x_m/y_m 和正数预算");}
      route_file_ = (std::filesystem::path(output_dir) / "route_waypoints.csv").string();
      write_cpp_route(
        input_file, output_dir, {depot_x, depot_y},
        max_sortie_time, max_points, work_speed, transit_speed, sortie_id_, row_axis,
        min_coverage, work_gap_threshold);
    }
    if (route_file_.empty()) {
      throw std::runtime_error(
              "route_file 参数不能为空；实验数据必须从 experiments 目录显式传入");
    }
    if (flight_altitude_m_ <= 0.0 || publish_period_s_ <= 0.0) {
      throw std::runtime_error("flight_altitude_m 和 publish_period_s 必须大于 0");
    }

    std::string error;
    if (!RouteLoader::load(route_file_, sortie_id_, route_, error)) {
      throw std::runtime_error(error);
    }

    const auto path_qos = rclcpp::QoS(1).reliable().transient_local();
    path_pub_ = create_publisher<nav_msgs::msg::Path>(
      "/agri_replant/planned_path", path_qos);
    target_pub_ = create_publisher<agri_replant_msgs::msg::AgriTargets>(
      "/agri_replant/targets", path_qos);
    timer_ = create_wall_timer(
      std::chrono::duration<double>(publish_period_s_),
      std::bind(&RoutePlannerNode::publish_route, this));

    RCLCPP_INFO(
      get_logger(),
      "%s route ready: file=%s sortie=%d waypoints=%zu altitude=%.2f m",
      input_file.empty() ? "Imported" : "C++ planned",
      route_file_.c_str(), sortie_id_, route_.waypoints.size(), flight_altitude_m_);
    publish_route();
  }

private:
  void publish_route()
  {
    const auto stamp = now();
    nav_msgs::msg::Path path;
    path.header.stamp = stamp;
    path.header.frame_id = frame_id_;

    agri_replant_msgs::msg::AgriTargets targets;
    targets.header = path.header;
    path.poses.reserve(route_.waypoints.size());
    targets.targets.reserve(route_.waypoints.size());

    for (std::size_t i = 0; i < route_.waypoints.size(); ++i) {
      const auto & point = route_.waypoints[i];
      const auto & next = route_.waypoints[std::min(i + 1, route_.waypoints.size() - 1)];
      const double yaw = (i + 1 < route_.waypoints.size()) ?
        std::atan2(next.y_m - point.y_m, next.x_m - point.x_m) : 0.0;

      geometry_msgs::msg::PoseStamped pose;
      pose.header = path.header;
      pose.pose.position.x = point.x_m;
      pose.pose.position.y = point.y_m;
      pose.pose.position.z = flight_altitude_m_;
      pose.pose.orientation.w = 1.0;
      path.poses.push_back(pose);

      agri_replant_msgs::msg::AgriReplantTarget target;
      target.id = static_cast<std::uint32_t>(point.sequence);
      target.x = point.x_m;
      target.y = point.y_m;
      target.z = flight_altitude_m_;
      target.yaw = yaw;
      target.node_id = point.node_id;
      target.kind = point.kind;
      target.row_id = point.row_id;
      targets.targets.push_back(target);
    }
    path_pub_->publish(path);
    target_pub_->publish(targets);
  }

  std::string route_file_;
  int sortie_id_{1};
  double flight_altitude_m_{2.0};
  std::string frame_id_;
  double publish_period_s_{1.0};
  FlightRoute route_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<agri_replant_msgs::msg::AgriTargets>::SharedPtr target_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace agri_planner

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<agri_planner::RoutePlannerNode>());
  } catch (const std::exception & exception) {
    fprintf(stderr, "route_planner_node failed: %s\n", exception.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
