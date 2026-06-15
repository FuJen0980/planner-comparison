cmake_minimum_required(VERSION 3.8)
project(planner_comparison)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(ompl CONFIG REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()


add_executable(path_publisher src/path_publisher.cpp)
ament_target_dependencies(path_publisher
  rclcpp
  nav_msgs
  geometry_msgs
  visualization_msgs
)

target_link_libraries(path_publisher ompl::ompl)

add_executable(path_publisher_rrtstar src/path_publisher_rrtstar.cpp)
ament_target_dependencies(path_publisher_rrtstar
  rclcpp
  nav_msgs
  geometry_msgs
  visualization_msgs
)

target_link_libraries(path_publisher_rrtstar ompl::ompl)

add_executable(path_publisher_prm src/path_publisher_prm.cpp)
ament_target_dependencies(path_publisher_prm
  rclcpp
  nav_msgs
  geometry_msgs
  visualization_msgs
)

target_link_libraries(path_publisher_prm ompl::ompl)

add_executable(path_publisher_adaptive_rrt src/path_publisher_adaptive_rrt.cpp)
ament_target_dependencies(path_publisher_adaptive_rrt
  rclcpp
  nav_msgs
  geometry_msgs
  visualization_msgs
)

target_link_libraries(path_publisher_adaptive_rrt ompl::ompl)

add_executable(path_publisher_dynamic src/path_publisher_dynamic.cpp)
ament_target_dependencies(path_publisher_dynamic
  rclcpp
  nav_msgs
  geometry_msgs
  visualization_msgs
)

target_link_libraries(path_publisher_dynamic ompl::ompl)

install(TARGETS
  path_publisher
  path_publisher_rrtstar
  path_publisher_prm 
  path_publisher_adaptive_rrt
  path_publisher_dynamic
  DESTINATION lib/${PROJECT_NAME})

ament_package()