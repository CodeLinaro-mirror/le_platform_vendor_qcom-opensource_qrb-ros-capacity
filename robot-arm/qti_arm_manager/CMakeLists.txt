cmake_minimum_required(VERSION 3.5)
project(qti_arm_manager)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

SET(INC_DIR /usr/include/lebai)
SET(LINK_DIR /usr/lib/liblebai-cpp.so)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(dependencies
  lebai
)

option(ENABLE_TEST "Enable test specific functions" OFF)
if(ENABLE_TEST)
  add_definitions(-DENABLE_TEST)
endif()

include_directories(
  include
  ${INC_DIR}
  )

# find dependencies
find_package(ament_cmake REQUIRED)
#find_package(lebai REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/arm_lebai.cpp
  src/arm_manager.cpp
)

install(
  DIRECTORY include/
  DESTINATION include
)


install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

target_link_libraries(${PROJECT_NAME}
${LINK_DIR}
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
