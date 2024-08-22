cmake_minimum_required(VERSION 3.8)
project(object_manipulation_service)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rm_ros_interfaces REQUIRED)
find_package(manipulator_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(tf2 REQUIRED) 
find_package(tf2_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(yaml-cpp REQUIRED)

include_directories(
  include/
  # /usr/include
  ${OpenCV_INCLUDE_DIRS}
  ${cv_bridge_INCLUDE_DIRS}
  ${tf2_ros_INCLUDE_DIRS}
)


 
# Add executable
set(OBJECT_MANIPULATION_SERVICE object_manipulation_service)
set(GENERATE_ITEM_LIST generate_item_list)

add_executable(${OBJECT_MANIPULATION_SERVICE}
     src/robot_algorithms.cpp
     src/pose_estimator.cpp
     src/rv_item.cpp
     src/object_manipulation_service.cpp)
add_executable(${GENERATE_ITEM_LIST}
     src/rv_item.cpp
     src/generate_item_list.cpp)

ament_target_dependencies(${OBJECT_MANIPULATION_SERVICE}
     rclcpp
     std_msgs
     moveit_ros_planning_interface
     rm_ros_interfaces
     #realman_interface
     cv_bridge
     sensor_msgs
     tf2
     tf2_ros
     pcl_conversions
     pcl_ros
     manipulator_interfaces
     yaml-cpp)

ament_target_dependencies(${GENERATE_ITEM_LIST}
     rclcpp
     std_msgs
     yaml-cpp)

target_link_libraries(${OBJECT_MANIPULATION_SERVICE}
      rv
      mv1
      mv3
      yaml-cpp
      ${OpenCV_LIBS})

target_link_libraries(${GENERATE_ITEM_LIST}
      yaml-cpp)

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

install(TARGETS ${OBJECT_MANIPULATION_SERVICE}
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS ${GENERATE_ITEM_LIST}
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config
        DESTINATION share/${PROJECT_NAME})

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
