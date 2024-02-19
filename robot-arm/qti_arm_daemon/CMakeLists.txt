cmake_minimum_required(VERSION 3.8)
project(qti_arm_daemon)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)

find_package(rclcpp REQUIRED)
find_package(qti_arm_interfaces REQUIRED)
find_package(qti_arm_manager REQUIRED)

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

include_directories("${PROJECT_SOURCE_DIR}/include")

add_executable(qti_arm_daemon
  src/arm_daemon.cpp
  src/arm_service_server_node.cpp
  )

ament_target_dependencies(qti_arm_daemon
  qti_arm_interfaces
  qti_arm_manager
  rclcpp
  )

install(TARGETS
  qti_arm_daemon
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
