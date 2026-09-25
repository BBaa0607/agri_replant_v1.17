cmake_minimum_required(VERSION 3.8)
project(agri_replant_planner)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(agri_replant_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

include_directories(
  include
  ${EIGEN3_INCLUDE_DIRS}
)

add_library(agri_optimizer STATIC
  src/optimizer/bspline_optimizer.cpp
  src/topology/tsp_router.cpp
  # 如果目前只有这一个 cpp，就只写这一行；有多个就继续并列写
)
target_link_libraries(agri_optimizer PUBLIC 
  Eigen3::Eigen
)
target_include_directories(agri_optimizer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_executable(optimizer_node
  src/optimizer_node.cpp
)
target_link_libraries(optimizer_node
  agri_optimizer               # 这里填上面 add_library 定义的名字
)
ament_target_dependencies(optimizer_node
  rclcpp
  geometry_msgs
  nav_msgs
  agri_replant_msgs
)

# 3. 安装规则
install(TARGETS optimizer_node
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
