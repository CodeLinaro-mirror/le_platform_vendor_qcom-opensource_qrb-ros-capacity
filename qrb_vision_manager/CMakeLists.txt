cmake_minimum_required(VERSION 3.0)
project(qrb_vision_manager VERSION 1.0.0)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -g -std=c++17)
endif()

find_package(OpenCV)
find_package(yaml-cpp)

include_directories(${PROJECT_SOURCE_DIR}/include)
include_directories(${OpenCV_INCLUDE_DIRS})
include_directories(${YAML_CPP_INCLUDE_DIR})

set(LIBRARY_SOURCES
  src/camera_manager.cpp
  src/mission_manager.cpp
  src/parameter_manager.cpp
  src/request_manager.cpp
  src/executor/camera.cpp
  src/executor/executor_base.cpp
  src/executor/qr_code_detect.cpp
  src/executor/video.cpp
  src/executor/object_detect.cpp
  src/executor/image_segment.cpp
)

add_library(${PROJECT_NAME} SHARED
  ${LIBRARY_SOURCES}
)

target_link_libraries(${PROJECT_NAME}
  yaml-cpp
)

set_target_properties(${PROJECT_NAME} PROPERTIES VERSION ${PROJECT_VERSION} SOVERSION 1)
target_include_directories(${PROJECT_NAME} PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)

install(TARGETS ${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
)

install(DIRECTORY include/
  DESTINATION include
)

install(FILES config/vision_manager_node.conf
  DESTINATION /etc/${PROJECT_NAME}
)
