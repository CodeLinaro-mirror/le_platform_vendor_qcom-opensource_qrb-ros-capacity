cmake_minimum_required(VERSION 3.8)
project(semantic_navigation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(semantic_navigation_service_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(map_service_interface REQUIRED)

include_directories(
  ../../../robotics-prop/rvsdk/inc
  include/)

link_directories(../../../robotics-prop/rvsdk/lib)

set(SEMANTIC_NAVIGATION_SERVICE semantic_navigation_service)
add_executable(${SEMANTIC_NAVIGATION_SERVICE}
          src/main.cpp
          include/semantic_navigation/semantic_navigation.hpp
          src/semantic_navigation.cpp)

ament_target_dependencies(${SEMANTIC_NAVIGATION_SERVICE}
                          rclcpp
                          nav_msgs
                          tf2
                          tf2_ros
                          tf2_geometry_msgs
                          map_service_interface
                          semantic_navigation_service_msgs)

target_link_libraries(${SEMANTIC_NAVIGATION_SERVICE}
  rv
  mv1
  mv3
)

install(TARGETS ${SEMANTIC_NAVIGATION_SERVICE}
        DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
        DESTINATION share/${PROJECT_NAME})

install(DIRECTORY config
        DESTINATION share/${PROJECT_NAME})

ament_package()

