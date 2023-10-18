cmake_minimum_required(VERSION 3.8)
project(amr_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(amr_interfaces REQUIRED)


include_directories(${PROJECT_SOURCE_DIR}/include)
include_directories(${JSON_INC_PATH})

set(source
  src/demo.cpp
  src/amr_state_machine.cpp
  src/amr_status_transporter.cpp
  src/api_service_server.cpp
  src/auto_mapper_action_client.cpp
  src/cmd_action_server.cpp
  src/control_center.cpp
  src/developer_mode_subscriber.cpp
  src/exception_subscriber.cpp
  src/low_power_manager.cpp
  src/map_subscriber.cpp
  src/navigator_action_client.cpp
  src/sub_cmd_service_server.cpp
  src/cartographer_service_client.cpp
  src/amr_mode_service_client.cpp
)
add_executable(demo ${source})

ament_target_dependencies(demo
  "amr_interfaces"
)

target_link_libraries(demo
  jsoncpp
)

IF (CMAKE_BUILD_TYPE STREQUAL test)

add_executable(amr-test src/test/test_node.cpp)

ament_target_dependencies(amr-test
  "amr_interfaces"
)

install(TARGETS amr-test
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

ENDIF()

install(TARGETS demo
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

ament_package()
