cmake_minimum_required(VERSION 3.8)

project(qrb_ros_voice_activation)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(QRB_ROS_VA_INCLUDE
  include
)
include_directories(${QRB_ROS_VA_INCLUDE})

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_library(ros_voice_activation_component SHARED src/ros_voice_activation.cpp)

target_link_libraries(ros_voice_activation_component qrb_voice_activation)

rclcpp_components_register_node(
  ros_voice_activation_component
  PLUGIN "qrb_ros::voice_activation::VoiceActivationNode"
  EXECUTABLE voice_activation_node_exec
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_auto_package(INSTALL_TO_SHARE launch)
