cmake_minimum_required(VERSION 3.8)
project(amr_daemon)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(amr_interfaces REQUIRED)
find_package(navigator_interfaces REQUIRED)
find_package(arm_interfaces REQUIRED)
find_package(qti_arm_interfaces REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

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

include_directories("${PROJECT_SOURCE_DIR}/include")

add_executable(amr_daemon_service
  src/amr_daemon_service.cpp
  src/api_service_client_node.cpp
  src/amr_status_subscriber_node.cpp
  src/cmd_action_client_node.cpp
  src/sub_cmd_service_client_node.cpp
  src/marking_system_service_client.cpp
  src/virtual_path_service_client.cpp
  src/arm_service_client.cpp
  src/position_mode_service_client.cpp)

ament_target_dependencies(
  amr_daemon_service
  rclcpp geometry_msgs
  nav_msgs
  amr_interfaces
  navigator_interfaces
  arm_interfaces
  qti_arm_interfaces
  tf2
  tf2_ros
  tf2_geometry_msgs
  rclcpp_action)

install(TARGETS
  amr_daemon_service
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
