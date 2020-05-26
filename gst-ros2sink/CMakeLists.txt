cmake_minimum_required(VERSION 3.8.2)
project(GST_PLUGIN_QTI_OSS_GSTROS2SINK
  VERSION ${GST_PLUGINS_QTI_OSS_VERSION}
  LANGUAGES C CXX
)

set(CMAKE_INCLUDE_CURRENT_DIR ON)

include_directories (./include)
include_directories(${SYSROOT_INCDIR})
link_directories(${SYSROOT_LIBDIR})

find_package(PkgConfig)

# Get the pkgconfigs exported by the automake tools
pkg_check_modules(GST
  REQUIRED gstreamer-1.0>=${GST_VERSION_REQUIRED})
pkg_check_modules(GST_VIDEO
  REQUIRED gstreamer-video-1.0>=${GST_VERSION_REQUIRED})

# Generate configuration header file.
configure_file(config.h.in config.h @ONLY)

# Precompiler definitions.
add_definitions(-DHAVE_CONFIG_H)

# Common compiler flags.
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -Wextra -Werror")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wno-unused-parameter")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wno-unused-variable")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wno-unused-function")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wno-missing-field-initializers")

# GStreamer plugin.
set(GST_PLUGIN_ROS2_SINK gstros2sink)

#########################################################################
add_library(${GST_PLUGIN_ROS2_SINK} SHARED
  src/ros2sink.cc
  src/ros2sink_video_pad.cc
)

target_include_directories(${GST_PLUGIN_ROS2_SINK} PRIVATE
  ${GST_INCLUDE_DIRS}
)

target_link_libraries(${GST_PLUGIN_ROS2_SINK} PRIVATE
  ${GST_LIBRARIES}
  ${GST_VIDEO_LIBRARIES}
)

install(
  TARGETS ${GST_PLUGIN_ROS2_SINK}
  LIBRARY DESTINATION ${GST_PLUGINS_QTI_OSS_INSTALL_LIBDIR}
  PERMISSIONS OWNER_EXECUTE OWNER_WRITE OWNER_READ
              GROUP_EXECUTE GROUP_READ
              GROUP_EXECUTE GROUP_READ
)
#########################################################################
add_executable( ros2sink_test
  src/ros2sink_test.cc
)

target_include_directories( ros2sink_test PRIVATE
  ${GST_INCLUDE_DIRS}
)

target_link_libraries( ros2sink_test PRIVATE
  ${GST_LIBRARIES}
)

install(TARGETS ros2sink_test RUNTIME DESTINATION /usr/bin/ )