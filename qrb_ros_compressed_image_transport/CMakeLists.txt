cmake_minimum_required(VERSION 3.8)

project(qrb_ros_compressed_image_transport)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# export compile_commands.json for IDE support
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# find dependencies
find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

# add targets
ament_auto_add_library(${PROJECT_NAME} SHARED
  src/compressed_publisher.cpp
  src/compressed_subscriber.cpp
  src/manifest.cpp
)

target_link_libraries(${PROJECT_NAME}
  qrb_offline_jpeg_lib
)

pluginlib_export_plugin_description_file(image_transport qrb_ros_compressed_plugins.xml)

ament_auto_package()
