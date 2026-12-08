cmake_minimum_required(VERSION 3.8)
project(agri_replant_planner)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(agri_replant_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_library(agri_optimizer STATIC
  src/routing/tsp_router.cpp
  src/selection/point_selector.cpp
  src/trajectory/bspline_optimizer.cpp
)
target_include_directories(agri_optimizer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(agri_optimizer PUBLIC Eigen3::Eigen)

add_library(agri_route_loader STATIC src/route/route_loader.cpp)
target_include_directories(agri_route_loader PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_executable(route_planner_node src/route_planner_node.cpp)
target_link_libraries(route_planner_node agri_route_loader agri_optimizer)
ament_target_dependencies(route_planner_node
  agri_replant_msgs
  geometry_msgs
  nav_msgs
  rclcpp
)

install(TARGETS
  agri_optimizer
  agri_route_loader
  route_planner_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  add_executable(test_tsp_router test/test_tsp_router.cpp)
  target_link_libraries(test_tsp_router agri_optimizer)
  add_test(NAME test_tsp_router COMMAND test_tsp_router)
endif()

ament_export_include_directories(include)
ament_export_dependencies(agri_replant_msgs Eigen3)
ament_package()
