cmake_minimum_required(VERSION 3.8)
project(qrb_robot_arm_manager VERSION 1.0.0)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# find dependencies
find_package(glog REQUIRED)
find_package(PCL REQUIRED )
find_package(OpenCV REQUIRED)

include_directories(
  ${PROJECT_SOURCE_DIR}/include
  ${PROJECT_SOURCE_DIR}/include/${PROJECT_NAME}
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

aux_source_directory(src/pose_compensation SOURCES_POSE_COMPENASTION)
aux_source_directory(src/arm_record_playback SOURCES_ARM_RECORD_PLAYBACK)

add_library(${PROJECT_NAME} SHARED
  src/utils/file_manager.cpp
  src/utils/timer.cpp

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

SET_TARGET_PROPERTIES(${PROJECT_NAME} PROPERTIES VERSION ${PROJECT_VERSION} SOVERSION 1)

install(
  FILES 
  include/${PROJECT_NAME}/utils/common.hpp 
  DESTINATION include/${PROJECT_NAME}/utils
)

install(
  FILES 
  include/${PROJECT_NAME}/manipulator_control_manager/manipulator_control_manager_interface.hpp 
  DESTINATION include/${PROJECT_NAME}/manipulator_control_manager
)

install(
  FILES 
  include/${PROJECT_NAME}/arm_manual_control/arm_manual_control_interface.hpp 
  DESTINATION include/${PROJECT_NAME}/arm_manual_control
)

install(
  FILES 
  include/${PROJECT_NAME}/arm_record_playback/arm_record_playback_interface.hpp 
  DESTINATION include/${PROJECT_NAME}/arm_record_playback
)

install(
  FILES 
  include/${PROJECT_NAME}/pose_compensation/pose_compensation_interface.hpp 
  DESTINATION include/${PROJECT_NAME}/pose_compensation
)

install(
  FILES include/${PROJECT_NAME}/system_status_monitor/system_status_monitor_interface.hpp 
  DESTINATION include/${PROJECT_NAME}/system_status_monitor
)

install(
  FILES include/${PROJECT_NAME}/arm_manager_interface.hpp 
  DESTINATION include/${PROJECT_NAME}
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)
