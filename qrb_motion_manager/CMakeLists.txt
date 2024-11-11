cmake_minimum_required(VERSION 3.8)
project(qrb_motion_manager VERSION 1.0.0)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()


include_directories (./include)
include_directories(${YAML_CPP_INCLUDE_DIR})

find_package(yaml-cpp)

set(LIBRARY_SOURCES
  src/motion_service.cpp
  src/common/config_manager.cpp
  src/motion_manager/motion_manager.cpp
  src/status_monitor/status_monitor.cpp
  src/motion_machine/motion_machine.cpp
  src/motion_planner/planner_controller.cpp
  src/motion_planner/planner.cpp
  src/motion_planner/global_motion_planner.cpp
  src/motion_planner/local_path_tracer.cpp
  src/motion_planner/rotation_tracer.cpp
  src/motion_algorithm/motion_splitter.cpp
  src/motion_algorithm/path_planner.cpp
  src/motion_algorithm/pure_pursuit.cpp
  )

add_library(${PROJECT_NAME} SHARED
  ${LIBRARY_SOURCES}
  )

set_target_properties(${PROJECT_NAME} PROPERTIES VERSION ${PROJECT_VERSION} SOVERSION 1)
target_include_directories(${PROJECT_NAME} PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)

target_link_libraries(${PROJECT_NAME}
  yaml-cpp
  )

install(TARGETS ${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  )

install(DIRECTORY include/
  DESTINATION include
  )

install(FILES config/motion_manager_config.conf
  DESTINATION /etc
  )
