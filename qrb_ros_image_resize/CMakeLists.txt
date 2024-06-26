cmake_minimum_required(VERSION 3.8)
project(qrb_ros_image_resize VERSION 1.0.0)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -std=c++17)
endif()

find_package(OpenCV REQUIRED)
if(OpenCV_VERSION VERSION_LESS "3.2.0")
  message(FATAL "Minimum OpenCV version is 3.2.0 (found version ${OpenCV_VERSION})")
endif()

# find dependencies
find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

# check whether the eva lib existed
find_library(BUILD_EVA_ENABLE
  NAMES eva
  PATHS /usr/lib
  NO_DEFAULT_PATH
)

# Add targets resize library. if HW support EVA that EVA as default.
# BUILD_EVA_DISABLE_FORCE != ON and BUILD_EVA_ENABLE is not empty then choice EVA.
if(NOT BUILD_EVA_DISABLE_FORCE STREQUAL "ON" AND BUILD_EVA_ENABLE)
  ament_auto_add_library(qrb_ros_image_resize SHARED
  src/qti_resize.cpp
  )
else()
  ament_auto_add_library(qrb_ros_image_resize SHARED
  src/resize.cpp
  )
endif()

target_compile_definitions(qrb_ros_image_resize
  PRIVATE "COMPOSITION_BUILDING_DLL"
)
target_link_libraries(qrb_ros_image_resize
  qrb_resize_acceleration_lib
  qrb_ros_transport
  lib_mem_dmabuf
)
rclcpp_components_register_nodes(qrb_ros_image_resize "qrb_ros::resize::ResizeNode")
set(node_plugins "${node_plugins}qrb_ros::resize::ResizeNode;$<TARGET_FILE:resize>\n")

set_target_properties(${PROJECT_NAME} PROPERTIES VERSION ${PROJECT_VERSION} SOVERSION 1)

if(BUILD_TESTING)
  # add targets
  ament_auto_add_executable(resize_test_node
    test/resize_test.cpp
  )
  target_link_libraries(resize_test_node
    qrb_resize_acceleration_lib
    qrb_ros_transport
    opencv_core
  )
  install(TARGETS
    resize_test_node
    DESTINATION lib/${PROJECT_NAME}
  )
endif()

ament_auto_package(INSTALL_TO_SHARE launch)
