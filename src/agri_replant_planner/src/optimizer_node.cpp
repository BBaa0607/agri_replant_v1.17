#include "rclcpp/rclcpp.hpp"
#include "agri_replant_planner/optimizer/bspline_optimizer.hpp"

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("optimizer_node");
    RCLCPP_INFO(node->get_logger(), "Agri Replant optimizer_node is Ready!");

    // 测试调用优化器
    agri_planner::PlannerConfig cfg;
    agri_planner::BSplineOptimizer optimizer(cfg);
    RCLCPP_INFO(node->get_logger(), "BSpline Optimizer loaded successfully.");

    rclcpp::shutdown();
    return 0;
}