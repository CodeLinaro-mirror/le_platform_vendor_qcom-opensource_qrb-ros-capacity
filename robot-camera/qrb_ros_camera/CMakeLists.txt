cmake_minimum_required(VERSION 3.8.2)
project(qrb_ros_camera
        LANGUAGES C CXX)

set(CMAKE_INCLUDE_CURRENT_DIR ON)

# Default to C99
if (NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif ()
# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -g)
endif()

include_directories (./include)

include_directories (${SYSROOT_INCDIR}/qmmf-sdk/common/utils PRIVATE)
include_directories (${SYSROOT_INCDIR}/qmmf-sdk/include PRIVATE)
include_directories (${SYSROOT_INCDIR}/qmmf-sdk PRIVATE)
include_directories (${SYSROOT_INCDIR}/opencv4)
include_directories (${SYSROOT_INCDIR}/camx-api/camx/service)
include_directories (${SYSROOT_INCDIR}/glib-2.0)
include_directories (${SYSROOT_LIBDIR}/glib-2.0/include)

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_executable(qrb_ros_camera src/main.cpp)

ament_auto_add_library(image_type_adapter SHARED src/qrb_ros_image_type.cpp)

target_link_libraries(image_type_adapter
  dmabuf_transport
  opencv_core
  opencv_imgproc
  opencv_highgui
)

ament_auto_add_library(camera_component SHARED
  src/camera_ros2_config.cpp
  src/camera_ros2_node.cpp
  src/qmmf_camera_parameters.cpp
  src/qmmf_camera.cpp
  src/qmmf_ros2_pipeline.cpp)

  ament_auto_add_library(test_component SHARED
  src/camera_ros2_config.cpp
  src/test_ros2_node.cpp
  src/test_ros2_out_node.cpp)

rclcpp_components_register_nodes(camera_component "qrb_ros_camera::CameraNode")
rclcpp_components_register_nodes(test_component "qrb_ros_camera::TestNode")
rclcpp_components_register_nodes(test_component "qrb_ros_camera::TestOutNode")

target_link_libraries(camera_component dl pthread camera_metadata)

target_link_libraries( camera_component
  camera_metadata
  qmmf_recorder_client
  glib-2.0
  qmmf_utils
  # propertyvault
  image_type_adapter
  yaml-cpp
)

target_link_libraries( test_component
  image_type_adapter
)

target_link_libraries(qrb_ros_camera
  camera_component
  test_component
)

if(BUILD_TESTING)
  include_directories (./include)

  include_directories (${SYSROOT_INCDIR}/qmmf-sdk/common/utils PRIVATE)
  include_directories (${SYSROOT_INCDIR}/qmmf-sdk/include PRIVATE)
  include_directories (${SYSROOT_INCDIR}/qmmf-sdk PRIVATE)
  include_directories (${SYSROOT_INCDIR}/opencv4)
  include_directories (${SYSROOT_INCDIR}/camx-api/camx/service)
  include_directories (${SYSROOT_INCDIR}/glib-2.0)
  include_directories (${SYSROOT_LIBDIR}/glib-2.0/include)

  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_auto REQUIRED)

  ament_lint_auto_find_test_dependencies()
  ament_auto_find_build_dependencies()

  ament_auto_add_library(image_type_adapter SHARED src/qrb_ros_image_type.cpp)

  target_link_libraries(image_type_adapter
    dmabuf_transport
    opencv_core
    opencv_imgproc
    opencv_highgui
  )

  include_directories (./include)

  set(TESTFILES
      test/main.cpp
      test/test.cpp
      )

  ament_auto_add_gtest(${PROJECT_NAME}_test ${TESTFILES})

  target_link_libraries(${PROJECT_NAME}_test
    image_type_adapter
  )
endif()

ament_auto_package(INSTALL_TO_SHARE config launch)
















