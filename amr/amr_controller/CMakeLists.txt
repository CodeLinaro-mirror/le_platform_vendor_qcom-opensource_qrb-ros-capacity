cmake_minimum_required(VERSION 3.8)
project(amr_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(amr_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rcutils REQUIRED)
find_package(jsoncpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(qti_amr_ros2_control_interfaces REQUIRED)

include_directories(${PROJECT_SOURCE_DIR}/include)
include_directories(${JSON_INC_PATH})

set(source
  src/demo.cpp
  src/amr_state_machine.cpp
  src/amr_status_transporter.cpp
  src/api_service_server.cpp
  src/auto_mapper_action_client.cpp
  src/cmd_action_server.cpp
  src/control_center.cpp
  src/developer_mode_subscriber.cpp
  src/exception_subscriber.cpp
  src/low_power_manager.cpp
  src/map_subscriber.cpp
  src/navigator_action_client.cpp
  src/sub_cmd_service_server.cpp
  src/cartographer_service_client.cpp
  src/amr_mode_service_client.cpp
)
add_executable(demo ${source})

ament_target_dependencies(demo
  "amr_interfaces"
  "nav_msgs"
  "nav2_msgs"
  "geometry_msgs"
  "rclcpp"
  "rclcpp_action"
  "std_msgs"
  "rcutils"
  "tf2"
  "tf2_ros"
  "tf2_geometry_msgs"
  "sensor_msgs"
  "qti_amr_ros2_control_interfaces"
)

target_link_libraries(demo
  jsoncpp
)

IF (CMAKE_BUILD_TYPE STREQUAL test)

add_executable(amr-test src/test/test_node.cpp)

ament_target_dependencies(amr-test
  "amr_interfaces"
  "nav_msgs"
  "nav2_msgs"
  "geometry_msgs"
  "rclcpp"
  "rclcpp_action"
  "std_msgs"
  "rcutils"
  "sensor_msgs"
  "qti_amr_ros2_control_interfaces"
)

install(TARGETS amr-test
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

ENDIF()

install(TARGETS demo
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
