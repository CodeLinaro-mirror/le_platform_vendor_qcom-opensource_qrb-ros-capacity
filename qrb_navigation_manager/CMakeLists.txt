cmake_minimum_required(VERSION 3.8)
project(qrb_navigation_manager)

set(library_name qrb_navigation_manager)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-g -Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rcutils REQUIRED)
find_package(qrb_ros_navigation_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(nav_2d_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(qrb_ros_amr_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(visualization_msgs REQUIRED)

include_directories(
    ${PROJECT_SOURCE_DIR}/include
    ${PROJECT_SOURCE_DIR}/include/common
    ${PROJECT_SOURCE_DIR}/include/dwa
    ${PROJECT_SOURCE_DIR}/include/path_planner
    ${PROJECT_SOURCE_DIR}/include/costmap
    ${PROJECT_SOURCE_DIR}/include/narrow_controller
    ${PROJECT_SOURCE_DIR}/include/marking_system
    ${PROJECT_SOURCE_DIR}/include/navigation_algorithm
    ${EIGEN3_INCLUDE_DIRS}
    )
#include_directories(${JSON_INC_PATH})
add_definitions(${EIGEN3_DEFINITIONS})

add_library(${library_name} SHARED
  src/path_planner/virtual_path_manager.cpp
  src/path_planner/virtual_path_helper.cpp
  src/path_planner/reduced_twist_service_client.cpp
  src/path_planner/path_planner.cpp
  src/path_planner/follow_path_planner.cpp
  src/path_planner/narrow_path_planner.cpp
  src/path_planner/local_path_planner.cpp
  src/path_planner/global_path_planner.cpp
  src/dwa/binary_cost_map.cpp
  src/dwa/cell.cpp
  src/dwa/dwa_util.cpp
  src/dwa/grid_map.cpp
  src/dwa/trajectory.cpp
  src/dwa/trajectory_drawer.cpp
  src/dwa/velocity_space_iterator.cpp
  src/dwa/local_path_planner_limits.cpp
  src/dwa/alignment_cost_function.cpp
  src/dwa/dwa_planner.cpp
  src/dwa/goal_cost_function.cpp
  src/dwa/goal_front_cost_function.cpp
  src/dwa/grid_map_cost_function.cpp
  src/dwa/obstacle_cost_function.cpp
  src/dwa/oscillation_cost_function.cpp
  src/dwa/path_cost_function.cpp
  src/dwa/trajectory_generator.cpp
  src/dwa/trajectory_scorer.cpp
  src/dwa/twirling_cost_function.cpp
  src/dwa/trajectory_cost_function.cpp
  src/costmap/CostMap2DROS.cpp
  src/costmap/rvCostmapGenerator.cpp
  src/costmap/rvCostmapGeneratorImpl.cpp
  src/costmap/inflationMap.cpp
  src/costmap/obstacleMap.cpp
  src/marking_system/mannual_marker.cpp
  src/marking_system/storage_helper.cpp
  src/navigation_algorithm/astar.cpp
  src/navigation_algorithm/nav_planner.cpp
  src/navigation_algorithm/narrow.cpp
  src/narrow_controller/narrow_drawer.cpp
  src/narrow_controller/pid_controller.cpp
  src/narrow_controller/pid.cpp
  src/navigation_service.cpp
)

aux_source_directory(./src SRC_LIST)
#add_executable(qrb_navigation_manager ${SRC_LIST} ${source})

ament_target_dependencies(qrb_navigation_manager
  "nav_msgs"
  "nav2_msgs"
  "geometry_msgs"
  "rclcpp"
  "rclcpp_action"
  "std_msgs"
  "rcutils"
  "qrb_ros_navigation_msgs"
  "tf2"
  "nav_2d_msgs"
  "tf2_ros"
  "tf2_geometry_msgs"
  "qrb_ros_amr_msgs"
  "OpenCV"
  "rclcpp_lifecycle"
  "nav2_costmap_2d"
  "visualization_msgs"
)

target_link_libraries(qrb_navigation_manager
  tinyxml2
)

install(TARGETS qrb_navigation_manager
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS ${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
)

install(DIRECTORY
  config
  DESTINATION share/${PROJECT_NAME}/
)

file(GLOB_RECURSE HEADER_FILES
  "${CMAKE_SOURCE_DIR}/include/*.h"
  "${CMAKE_SOURCE_DIR}/include/*.hpp"
)

install(FILES ${HEADER_FILES}
  DESTINATION include/${PROJECT_NAME}/
)

install(DIRECTORY
  include
  DESTINATION include/${PROJECT_NAME}/
)
ament_package()
