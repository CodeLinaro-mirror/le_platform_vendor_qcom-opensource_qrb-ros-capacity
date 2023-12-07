cmake_minimum_required(VERSION 3.8)
project(amr_daemon)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies

# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

find_package(amr_interfaces REQUIRED)

if(BUILD_TESTING)

  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files

  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files

endif()

include_directories("${PROJECT_SOURCE_DIR}/include")

add_executable(amr_daemon_service
  src/amr_daemon_service.cpp
  src/api_service_client_node.cpp
  src/amr_status_subscriber_node.cpp
  src/cmd_action_client_node.cpp
  src/sub_cmd_service_client_node.cpp
  src/marking_system_service_client.cpp)

ament_target_dependencies(amr_daemon_service amr_interfaces)

install(TARGETS
  amr_daemon_service
  DESTINATION lib/${PROJECT_NAME})

ament_package()
