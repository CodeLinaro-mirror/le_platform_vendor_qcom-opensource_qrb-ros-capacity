cmake_minimum_required(VERSION 3.8)
project(navigator)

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
find_package(navigator_interfaces REQUIRED)
find_package(tf2 REQUIRED)
find_package(nav_2d_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(amr_interfaces REQUIRED)
#find_package(jsoncpp REQUIRED)
#find_package(backward_ros REQUIRED)
find_package(message_filters REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(visualization_msgs REQUIRED)

include_directories(
    ${PROJECT_SOURCE_DIR}/include
    ${PROJECT_SOURCE_DIR}/include/dwa
    ${PROJECT_SOURCE_DIR}/include/path_planner
    ${PROJECT_SOURCE_DIR}/include/costmap
    ${PROJECT_SOURCE_DIR}/include/narrow_controller
    ${EIGEN3_INCLUDE_DIRS}
    )
#include_directories(${JSON_INC_PATH})
add_definitions(${EIGEN3_DEFINITIONS})

set(source
  src/navigation_algorithm/astar.cpp
  src/path_planner/narrow_path_planner.cpp
  src/path_planner/reduced_twist_service_client.cpp
  src/path_planner/path_planner.cpp
  src/path_planner/follow_path_planner.cpp
  src/path_planner/virtual_path_manager.cpp
  src/path_planner/virtual_path_helper.cpp
  src/path_planner/local_path_planner.cpp
  src/path_planner/odom_subscriber.cpp
  src/path_planner/twist_publisher.cpp
  src/path_planner/global_path_planner.cpp
  src/path_planner/path_publisher.cpp
  src/dwa/alignment_cost_function.cpp
  src/dwa/binary_cost_map.cpp
  src/dwa/cell.cpp
  src/dwa/dwa_planner.cpp
  src/dwa/dwa_util.cpp
  src/dwa/grid_map.cpp
  src/dwa/goal_cost_function.cpp
  src/dwa/goal_front_cost_function.cpp
  src/dwa/grid_map_cost_function.cpp
  src/dwa/obstacle_cost_function.cpp
  src/dwa/oscillation_cost_function.cpp
  src/dwa/path_cost_function.cpp
  src/dwa/trajectory.cpp
  src/dwa/trajectory_generator.cpp
  src/dwa/trajectory_scorer.cpp
  src/dwa/trajectory_drawer.cpp
  src/dwa/twirling_cost_function.cpp
  src/dwa/velocity_space_iterator.cpp
  src/dwa/local_path_planner_limits.cpp
  src/dwa/trajectory_cost_function.cpp
  src/navigation_controller/navigation_controller.cpp
  src/navigation_controller/marking_system_service_server.cpp
  src/navigation_controller/position_mode_service_server.cpp
  src/navigation_controller/tf_subscriber.cpp
  src/navigation_controller/follow_path_action_server.cpp
  src/navigation_controller/virtual_path_service_server.cpp
  src/navigation_controller/navigation_action_server.cpp
  src/navigation_controller/exception_subscriber.cpp
  src/costmap/CostMap2DROS.cpp
  src/costmap/rvCostmapGenerator.cpp
  src/costmap/rvCostmapGeneratorImpl.cpp
  src/costmap/inflationMap.cpp
  src/costmap/obstacleMap.cpp
  src/marking_system/mannual_marker.cpp
  src/marking_system/storage_helper.cpp
  src/main.cpp
  src/navigation_algorithm/astar.cpp
  src/navigation_algorithm/nav_planner.cpp
  src/navigation_algorithm/narrow.cpp
  src/narrow_controller/laser_feature_ros.cpp
  src/narrow_controller/extract_line_feature.cpp
  src/narrow_controller/narrow_drawer.cpp
  src/narrow_controller/pid_controller.cpp
  src/narrow_controller/pid.cpp
)

aux_source_directory(./src SRC_LIST)
add_executable(navigator ${SRC_LIST} ${source})

ament_target_dependencies(navigator
  "nav_msgs"
  "nav2_msgs"
  "geometry_msgs"
  "rclcpp"
  "rclcpp_action"
  "std_msgs"
  "rcutils"
  "navigator_interfaces"
  "tf2"
  "nav_2d_msgs"
  "tf2_ros"
  "tf2_geometry_msgs"
  "amr_interfaces"
  "OpenCV"
  "rclcpp_lifecycle"
  "nav2_costmap_2d"
  "visualization_msgs"

)

target_link_libraries(navigator
  tinyxml2
)

install(TARGETS navigator
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  DESTINATION share/${PROJECT_NAME}/
)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(${PROJECT_NAME}_mannual_marker_test
    test/mannual_marker.cpp
    src/marking_system/mannual_marker.cpp
    src/marking_system/storage_helper.cpp
    src/path_planner/path_publisher.cpp
    src/narrow_controller/laser_feature_ros.cpp
    src/narrow_controller/extract_line_feature.cpp
    src/narrow_controller/narrow_drawer.cpp
    src/path_planner/twist_publisher.cpp
  )

  ament_add_gtest(${PROJECT_NAME}_narrow_path_planner_test
    test/narrow_path_planner.cpp
    src/path_planner/narrow_path_planner.cpp
    src/path_planner/reduced_twist_service_client.cpp
    src/narrow_controller/laser_feature_ros.cpp
    src/narrow_controller/extract_line_feature.cpp
    src/narrow_controller/narrow_drawer.cpp
    src/path_planner/twist_publisher.cpp
  )

  target_include_directories(${PROJECT_NAME}_mannual_marker_test PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )

  target_include_directories(${PROJECT_NAME}_narrow_path_planner_test PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )

  ament_target_dependencies(${PROJECT_NAME}_mannual_marker_test
    rclcpp
    geometry_msgs
    OpenCV
    nav_msgs
    tf2
    tf2_ros
    visualization_msgs
    sensor_msgs
  )

  ament_target_dependencies(${PROJECT_NAME}_narrow_path_planner_test
    rclcpp
    navigator_interfaces
    tf2
    tf2_ros
    visualization_msgs
    sensor_msgs
    geometry_msgs
    OpenCV
  )

  ament_add_gtest(${PROJECT_NAME}_follow_path_planner_test
    test/follow_path_planner.cpp
    src/path_planner/narrow_path_planner.cpp
    src/path_planner/reduced_twist_service_client.cpp
    src/path_planner/path_planner.cpp
    src/path_planner/follow_path_planner.cpp
    src/path_planner/virtual_path_manager.cpp
    src/path_planner/virtual_path_helper.cpp
    src/path_planner/local_path_planner.cpp
    src/path_planner/global_path_planner.cpp
    src/path_planner/odom_subscriber.cpp
    src/path_planner/twist_publisher.cpp
    src/path_planner/path_publisher.cpp
    src/navigation_controller/navigation_controller.cpp
    src/navigation_controller/marking_system_service_server.cpp
    src/navigation_controller/position_mode_service_server.cpp
    src/navigation_controller/tf_subscriber.cpp
    src/navigation_controller/follow_path_action_server.cpp
    src/navigation_controller/virtual_path_service_server.cpp
    src/navigation_controller/navigation_action_server.cpp
    src/navigation_controller/exception_subscriber.cpp
    src/dwa/alignment_cost_function.cpp
    src/dwa/binary_cost_map.cpp
    src/dwa/cell.cpp
    src/dwa/dwa_planner.cpp
    src/dwa/dwa_util.cpp
    src/dwa/grid_map.cpp
    src/dwa/goal_cost_function.cpp
    src/dwa/goal_front_cost_function.cpp
    src/dwa/grid_map_cost_function.cpp
    src/dwa/obstacle_cost_function.cpp
    src/dwa/oscillation_cost_function.cpp
    src/dwa/path_cost_function.cpp
    src/dwa/trajectory.cpp
    src/dwa/trajectory_generator.cpp
    src/dwa/trajectory_scorer.cpp
    src/dwa/trajectory_drawer.cpp
    src/dwa/twirling_cost_function.cpp
    src/dwa/velocity_space_iterator.cpp
    src/dwa/local_path_planner_limits.cpp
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
    src/narrow_controller/laser_feature_ros.cpp
    src/narrow_controller/extract_line_feature.cpp
    src/narrow_controller/narrow_drawer.cpp
    src/narrow_controller/pid_controller.cpp
    src/narrow_controller/pid.cpp
  )

  target_include_directories(${PROJECT_NAME}_follow_path_planner_test PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${PROJECT_SOURCE_DIR}/include
  )

  ament_target_dependencies(${PROJECT_NAME}_follow_path_planner_test
   "nav_msgs"
    "nav2_msgs"
    "geometry_msgs"
    "rclcpp"
    "rclcpp_action"
    "std_msgs"
    "rcutils"
    "navigator_interfaces"
    "tf2"
    "nav_2d_msgs"
    "tf2_ros"
    "tf2_geometry_msgs"
    "amr_interfaces"
    "OpenCV"
    "sensor_msgs"
    "visualization_msgs"
  )

  target_link_libraries(${PROJECT_NAME}_follow_path_planner_test
    tinyxml2
  )

  install(TARGETS ${PROJECT_NAME}_follow_path_planner_test
    RUNTIME DESTINATION lib/${PROJECT_NAME}
  )

  target_link_libraries(${PROJECT_NAME}_mannual_marker_test
    tinyxml2
  )

  install(TARGETS ${PROJECT_NAME}_narrow_path_planner_test
    RUNTIME DESTINATION lib/${PROJECT_NAME}
  )
endif()

ament_package()
