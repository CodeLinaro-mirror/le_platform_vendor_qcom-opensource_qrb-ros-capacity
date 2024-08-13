cmake_minimum_required(VERSION 3.9)
project(qrb_arm_manager)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -std=c++17)
endif()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT DEFINED CMAKE_SUPPRESS_DEVELOPER_WARNINGS)
  set(CMAKE_SUPPRESS_DEVELOPER_WARNINGS 1 CACHE INTERNAL "No dev warnings")
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(glog REQUIRED)
find_package(PCL REQUIRED )
find_package(OpenCV REQUIRED)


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

include_directories(
  ${PROJECT_SOURCE_DIR}/include
  ${PROJECT_SOURCE_DIR}/include/qrb_arm_manager
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

aux_source_directory(src/pose_compensation SOURCES_POSE_COMPENASTION)
aux_source_directory(src/arm_record_playback SOURCES_ARM_RECORD_PLAYBACK)

add_library(${PROJECT_NAME} SHARED
  src/base/file_manager.cpp
  src/base/timer.cpp

  src/state_machine_manager/state_machine_manager.cpp
  src/manipulator_control_manager/manipulator_control_manager.cpp
  src/arm_manual_control/arm_manual_control.cpp
  src/system_status_monitor/system_status_monitor.cpp
  src/arm_manager_interface.cpp

  ${SOURCES_POSE_COMPENASTION}
  ${SOURCES_ARM_RECORD_PLAYBACK}
)

target_link_libraries (${PROJECT_NAME}
  glog::glog
  ${PCL_LIBRARIES}
  ${OpenCV_LIBS}
  rt
)

SET_TARGET_PROPERTIES(${PROJECT_NAME} PROPERTIES VERSION 1.0.0 SOVERSION 1)

install(
  FILES 
  include/qrb_arm_manager/base/common.hpp 
  DESTINATION include/qrb_arm_manager/base
)

install(
  FILES 
  include/qrb_arm_manager/manipulator_control_manager/manipulator_control_manager_data_type.hpp 
  include/qrb_arm_manager/manipulator_control_manager/manipulator_control_manager_interface.hpp 
  DESTINATION include/qrb_arm_manager/manipulator_control_manager
)

install(
  FILES 
  include/qrb_arm_manager/arm_manual_control/arm_manual_control_interface.hpp 
  DESTINATION include/qrb_arm_manager/arm_manual_control
)

install(
  FILES 
  include/qrb_arm_manager/arm_record_playback/arm_record_playback_data_type.hpp
  include/qrb_arm_manager/arm_record_playback/arm_record_playback_interface.hpp 
  DESTINATION include/qrb_arm_manager/arm_record_playback
)

install(
  FILES 
  include/qrb_arm_manager/pose_compensation/pose_compensation_data_type.hpp
  include/qrb_arm_manager/pose_compensation/pose_compensation_interface.hpp 
  DESTINATION include/qrb_arm_manager/pose_compensation
)

install(
  FILES include/qrb_arm_manager/system_status_monitor/system_status_monitor_interface.hpp 
  DESTINATION include/qrb_arm_manager/system_status_monitor
)

install(
  FILES include/qrb_arm_manager/arm_manager_interface.hpp 
  DESTINATION include/qrb_arm_manager
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

ament_package()
