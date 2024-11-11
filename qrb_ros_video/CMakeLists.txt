cmake_minimum_required(VERSION 3.8)
project(qrb_ros_video)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(ament_cmake_auto REQUIRED)

find_package(PkgConfig REQUIRED)
pkg_check_modules(V4L2CODECS REQUIRED v4l2codecs)

include_directories(std_msgs_INCLUDE_DIRS)
include_directories(sensor_msgs_INCLUDE_DIRS)
include_directories(rclcpp_components_INCLUDE_DIRS)
include_directories(${V4L2CODECS_INCLUDE_DIRS})

ament_auto_find_build_dependencies()

ament_auto_add_library(ros2video_component SHARED src/video_decoder.cpp src/video_encoder.cpp)
target_include_directories(ros2video_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(ros2video_component PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
target_link_libraries(ros2video_component lib_mem_dmabuf qrb_ros_transport ${V4L2CODECS_LIBRARIES})
ament_target_dependencies(
  ros2video_component
  "std_msgs"
  "sensor_msgs"
  "rclcpp"
  "rclcpp_components"
)

rclcpp_components_register_nodes(
        ros2video_component
        "qrb_ros::video::Decoder"
        "qrb_ros::video::Encoder"
)

ament_auto_package(INSTALL_TO_SHARE launch)
