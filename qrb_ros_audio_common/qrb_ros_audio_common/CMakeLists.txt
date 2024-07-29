cmake_minimum_required(VERSION 3.8)

project(qrb_ros_audio_common)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(qrb_ros_audio_common_msgs REQUIRED)
find_package(ament_cmake_auto REQUIRED)

ament_auto_find_build_dependencies()

include_directories(include)

add_library(ros_audio_common_component SHARED src/audio_common.cpp)

ament_target_dependencies(ros_audio_common_component rclcpp std_msgs rclcpp_action qrb_ros_audio_common_msgs rclcpp_components)

rclcpp_components_register_node(
  ros_audio_common_component
  PLUGIN "qrb_ros::audio_common::AudioCommonNode"
  EXECUTABLE audio_common_node_exec
)

target_link_libraries(ros_audio_common_component qrb_audio_common_lib)

target_include_directories(ros_audio_common_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>/)

install(TARGETS
  ros_audio_common_component
  EXPORT export_ros_audio_common_component
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_auto_package(INSTALL_TO_SHARE launch)
