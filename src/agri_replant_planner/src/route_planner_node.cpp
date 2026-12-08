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
struct PlanSummary
{
  std::size_t num_sorties{0};
  std::size_t selected_points{0};
  double max_sortie_time_s{0.0};
  double total_time_s{0.0};
  int total_segments{0};
  double effective_gap_m{0.0};
  double breakeven_gap_m{0.0};
};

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

PlanSummary write_cpp_route(
  const std::string & input_file, const std::string & output_dir,
  const TSPRouterConfig & router_cfg, double max_sortie_time_s,
  int max_points_per_sortie, int requested_sortie, const std::string & row_axis,
  double min_coverage)
{
  const auto points = load_points(input_file, router_cfg.depot, row_axis);
  SelectionConfig selection_config;
  selection_config.min_coverage = min_coverage;
  selection_config.rows_along_north = router_cfg.rows_along_north;
  const auto selection = selectSparsePoints(points, selection_config);
  std::vector<SeedlingPoint> selected_targets;
  selected_targets.reserve(selection.selected.size());
  for (const auto & point : selection.selected) {
    selected_targets.push_back(point.target);
  }

  TSPRouter router(router_cfg);
  const auto sorties = router.planSorties(
    selected_targets, max_sortie_time_s, max_points_per_sortie);

  std::size_t planned_count = 0;
  for (const auto & s : sorties) {
    planned_count += s.points.size();
  }
  if (planned_count != selected_targets.size()) {
    throw std::runtime_error("均衡架次规划靶点数量不守恒");
  }

  const auto path = std::filesystem::path(output_dir) / "route_waypoints.csv";
  const auto selection_path = std::filesystem::path(output_dir) / "selection.csv";
  std::filesystem::create_directories(path.parent_path());
  if (std::filesystem::exists(path) || std::filesystem::exists(selection_path)) {
    throw std::runtime_error("规划结果已存在，禁止覆盖: " + output_dir);
  }

  if (requested_sortie < 1 || requested_sortie > static_cast<int>(sorties.size())) {
    throw std::runtime_error(
            "sortie_id 超出 C++ 规划结果范围 1.." +
            std::to_string(sorties.size()));
  }

  // Construct the complete export before creating the result file.
  std::ostringstream output;
  output << "sortie_id,sequence,node_id,x_m,y_m,row_id,kind,task_id\n";
  output << std::setprecision(12);

  PlanSummary summary;
  summary.num_sorties = sorties.size();
  summary.selected_points = selected_targets.size();
  summary.effective_gap_m = router.effectiveWorkGapThreshold();
  summary.breakeven_gap_m = TSPRouter::computeBreakevenGap(router_cfg);

  for (const auto & sortie_plan : sorties) {
    int sequence = 0;
    auto depot_row = [&]() {
        output << sortie_plan.sortie_id << ',' << sequence++ << ",DEPOT," <<
          router_cfg.depot.x() << ',' << router_cfg.depot.y() << ",-1,depot,\n";
      };
    depot_row();
    for (const auto & point : sortie_plan.points) {
      output << sortie_plan.sortie_id << ',' << sequence++ << ',' <<
        point.node_id << ',' << point.x << ',' << point.y << ',' <<
        point.row_id << ",service,\n";
    }
    depot_row();
    summary.max_sortie_time_s = std::max(
      summary.max_sortie_time_s, sortie_plan.estimated_time_s);
    summary.total_time_s += sortie_plan.estimated_time_s;
    summary.total_segments += sortie_plan.segment_count;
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

  return summary;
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
    const double work_accel = declare_parameter<double>("work_accel_mps2", 0.5);
    const double transit_accel = declare_parameter<double>("transit_accel_mps2", 2.0);
    const double work_jerk = declare_parameter<double>("jerk_limit_mps3", 2.0);
    const double transit_jerk = declare_parameter<double>("transit_jerk_limit_mps3", 4.0);
    const double work_lat_accel = declare_parameter<double>("work_lateral_accel_limit_mps2", 0.0);
    const auto trajectory_profile = declare_parameter<std::string>("trajectory_profile", "quintic");
    const double work_lead = declare_parameter<double>("work_lead_distance_m", 0.1);
    const double row_change_settle = declare_parameter<double>("row_change_settle_s", 1.30);
    const double same_row_settle = declare_parameter<double>("same_row_settle_s", 0.65);
    const double sortie_overhead = declare_parameter<double>("sortie_overhead_s", 15.0);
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
        max_points <= 0 ||
        !std::isfinite(work_speed) || work_speed <= 0.0 ||
        !std::isfinite(transit_speed) || transit_speed <= 0.0 ||
        !std::isfinite(work_accel) || work_accel <= 0.0 ||
        !std::isfinite(transit_accel) || transit_accel <= 0.0 ||
        !std::isfinite(work_jerk) || work_jerk <= 0.0 ||
        !std::isfinite(transit_jerk) || transit_jerk <= 0.0 ||
        !std::isfinite(work_lat_accel) || work_lat_accel < 0.0 ||
        !std::isfinite(work_lead) || work_lead < 0.0 ||
        !std::isfinite(row_change_settle) || row_change_settle < 0.0 ||
        !std::isfinite(same_row_settle) || same_row_settle < 0.0 ||
        !std::isfinite(sortie_overhead) || sortie_overhead < 0.0 ||
        !std::isfinite(min_coverage) || min_coverage <= 0.0 || min_coverage > 1.0 ||
        !std::isfinite(work_gap_threshold) || work_gap_threshold < 0.0)
      {
        throw std::runtime_error(
                "C++ 规划需要 output_dir、显式 depot_x_m/y_m 和合法正数动力学与预算参数");
      }

      if (trajectory_profile != "quintic" && trajectory_profile != "scurve7") {
        throw std::runtime_error(
                "trajectory_profile 仅支持 'quintic' 或 'scurve7'，当前为: " +
                trajectory_profile);
      }

      TSPRouterConfig router_cfg;
      router_cfg.depot = Eigen::Vector2d(depot_x, depot_y);
      router_cfg.rows_along_north = (row_axis == "north");
      router_cfg.trajectory_profile = (trajectory_profile == "scurve7") ?
        TrajectoryProfile::SCURVE7 : TrajectoryProfile::QUINTIC;
      router_cfg.work_speed_mps = work_speed;
      router_cfg.transit_speed_mps = transit_speed;
      router_cfg.work_accel_mps2 = work_accel;
      router_cfg.transit_accel_mps2 = transit_accel;
      router_cfg.work_jerk_mps3 = work_jerk;
      router_cfg.transit_jerk_mps3 = transit_jerk;
      router_cfg.work_lateral_accel_limit_mps2 = work_lat_accel;
      router_cfg.work_lead_distance_m = work_lead;
      router_cfg.work_gap_threshold_m = work_gap_threshold;
      router_cfg.row_change_settle_s = row_change_settle;
      router_cfg.same_row_settle_s = same_row_settle;
      router_cfg.sortie_overhead_s = sortie_overhead;

      route_file_ = (std::filesystem::path(output_dir) / "route_waypoints.csv").string();
      const auto summary = write_cpp_route(
        input_file, output_dir, router_cfg,
        max_sortie_time, max_points, sortie_id_, row_axis, min_coverage);

      RCLCPP_INFO(
        get_logger(),
        "C++ Endpoint-DP + Balanced-Sortie-DP planned: profile=%s sorties=%zu targets=%zu "
        "max_sortie=%.1fs total=%.1fs stops=%d gap=%.2fm (g*=%.2fm) "
        "[vw=%.2f aw=%.2f jw=%.2f | vt=%.2f at=%.2f jt=%.2f]",
        trajectory_profile.c_str(), summary.num_sorties, summary.selected_points,
        summary.max_sortie_time_s, summary.total_time_s, summary.total_segments,
        summary.effective_gap_m, summary.breakeven_gap_m,
        work_speed, work_accel, work_jerk, transit_speed, transit_accel, transit_jerk);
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
