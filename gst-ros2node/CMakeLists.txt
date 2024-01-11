cmake_minimum_required(VERSION 3.8.2)

project(gst-ros2node
        LANGUAGES C CXX)

set(CMAKE_INCLUDE_CURRENT_DIR ON)

# Default to C99
if (NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif ()

# Default to C++14
if (NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif ()

# Common compiler flags.
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -Wextra -Werror")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wno-unused-parameter")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wno-unused-variable")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wno-unused-function")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wno-format-extra-args")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wno-missing-field-initializers")

if (NOT GNU)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wno-c99-designator")
endif ()

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wno-c99-designator")

if (ENABLE_LIBLOG)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -DENABLE_LIBLOG")
endif ()

include_directories (./ PRIVATE)
include_directories (./include/ PRIVATE)

if (CMAKE_CROSSCOMPILING)
set(ament_cmake_core_DIR "${ROS_NATIVE_DIR}/share/ament_cmake_core/cmake")
include (${ROS_NATIVE_DIR}/share/ament_cmake_core/cmake/ament_cmake_coreConfig.cmake)
include_directories (${SYSROOT_INCDIR} PRIVATE)
include_directories (${SYSROOT_INCDIR}/../lib/glib-2.0/include PRIVATE)
include_directories (${SYSROOT_INCDIR}/gstreamer-1.0 PRIVATE)
include_directories (${SYSROOT_INCDIR}/glib-2.0 PRIVATE)
include_directories (${KERNEL_INCDIR}/usr/include PRIVATE)
include_directories (${ROS_DIR}/include PRIVATE)
include_directories (${SYSROOT_INCDIR}/Poco PRIVATE)
include_directories (${SYSROOT_INCDIR}/linux-msm/usr/include/ PRIVATE)
link_directories(${SYSROOT_LIBDIR})
link_directories(${ROS_DIR}/lib)
link_directories(${ROS_DIR}/lib/aarch64-linux-gnu)
else ()
# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(image_transport REQUIRED)

include_directories (/usr/src/qrb5165-linux-headers-4.19.113/usr/include/ PRIVATE)
include_directories (/usr/include/qrb5165 PRIVATE)

include_directories (/usr/include/gstreamer-1.0 PRIVATE)
include_directories (/usr/include/glib-2.0 PRIVATE)
include_directories (/usr/lib/aarch64-linux-gnu/glib-2.0/include PRIVATE)
endif ()
link_directories(/usr/lib)
link_directories(/usr/lib/aarch64-linux-gnu)

set(GSTREAMER
  gstreamer-1.0
  gobject-2.0
  glib-2.0
  gstallocators-1.0
)
set(LIBTINYXML2-6 tinyxml2)
set(LIBPOCO-DEV PocoFoundation)

if (CMAKE_CROSSCOMPILING)
if (ROS_VERSION STREQUAL "foxy")
set(ROS-VERSION-LIBS
  libstatistics_collector
  statistics_msgs__rosidl_typesupport_cpp
  tracetools
)
elseif (ROS_VERSION STREQUAL "dashing")
set(ROS-VERSION-LIBS
    rosidl_generator_c
    PocoFoundation
)
else ()
 # TODO for error condition
endif ()

set(ROS-COMMON-LIBS
  rclcpp
  rcutils
  rcpputils
  yaml
  rcl
  rcl_interfaces__rosidl_generator_c
  rcl_interfaces__rosidl_typesupport_c
  rcl_interfaces__rosidl_typesupport_cpp
  rcl_yaml_param_parser
  rosgraph_msgs__rosidl_typesupport_cpp
  nav_msgs__rosidl_typesupport_cpp
  message_filters
  ament_index_cpp
  class_loader
  rmw
  rmw_implementation
  rosidl_runtime_c
  rosidl_typesupport_c
  rosidl_typesupport_cpp
  rcl_logging_spdlog
  std_msgs__rosidl_generator_c
  std_msgs__rosidl_typesupport_c
  std_msgs__rosidl_typesupport_cpp
  sensor_msgs__rosidl_typesupport_cpp
  console_bridge
  builtin_interfaces__rosidl_generator_c
  image_transport
  cv_bridge
  libstatistics_collector
  statistics_msgs__rosidl_typesupport_cpp
  tracetools
)
endif ()

if (CMAKE_CROSSCOMPILING)
set(INSTALL_PATH ${INSTALL_LIBDIR}/${PROJECT_NAME})
else ()
set(INSTALL_PATH lib/${PROJECT_NAME})
endif ()
############################################################################################
add_library( gst-ros2
  src/GstRos2Config.cpp
  src/GstRos2Msg.cpp
  src/GstRos2SharedMem.cpp
  src/GstRos2Socket.cpp
)

if (CMAKE_CROSSCOMPILING)
target_link_libraries( gst-ros2 PRIVATE
  pthread
  ${LIBTINYXML2-6}
  ${LIBPOCO-DEV}
  ${ROS-COMMON-LIBS}
  ${ROS-VERSION-LIBS}
)

if (ENABLE_LIBLOG)
target_link_libraries( gst-ros2 PRIVATE
  log
)
endif ()

else ()

ament_target_dependencies( gst-ros2
  rclcpp
  std_msgs
  image_transport
)

endif ()

#install(TARGETS gst-ros2 LIBRARY DESTINATION ${INSTALL_PATH})
############################################################################################
add_executable( gst-ros2node
  src/GstRos2Node.cpp
  src/GstRos2Mgr.cpp
  src/GstRos2PipelineMgr.cpp
  src/GstRos2Pipeline.cpp
)

if (CMAKE_CROSSCOMPILING)
target_link_libraries( gst-ros2node PRIVATE
  gst-ros2
  ${GSTREAMER}
  ${LIBTINYXML2-6}
  ${LIBPOCO-DEV}
  ${ROS-COMMON-LIBS}
  ${ROS-VERSION-LIBS}
)

else ()
target_link_libraries( gst-ros2node
  gst-ros2
  ${GSTREAMER}
  ${ROS-COMMON-LIBS}
  ${ROS-VERSION-LIBS}
)
ament_target_dependencies( gst-ros2node
  rclcpp
  std_msgs
  image_transport
)
endif ()

install(TARGETS gst-ros2node RUNTIME DESTINATION ${INSTALL_PATH})

############################################################################################
add_executable( gst-ros2test
  src/GstRos2Test.cpp
)

if (CMAKE_CROSSCOMPILING)
target_link_libraries( gst-ros2test
  gst-ros2
  ${LIBTINYXML2-6}
  ${LIBPOCO-DEV}
  ${ROS-COMMON-LIBS}
  ${ROS-VERSION-LIBS}
)

else ()
target_link_libraries( gst-ros2test
  gst-ros2
)
ament_target_dependencies( gst-ros2test
  rclcpp
  std_msgs
  image_transport
)
endif ()

install(TARGETS gst-ros2test RUNTIME DESTINATION ${INSTALL_PATH})

############################################################################################

ament_package()
