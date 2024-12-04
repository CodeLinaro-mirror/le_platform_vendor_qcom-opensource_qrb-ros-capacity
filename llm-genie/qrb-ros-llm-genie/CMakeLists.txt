cmake_minimum_required(VERSION 3.10)
project(llm_genie)

set(CMAKE_C_STANDARD_COMPUTED_DEFAULT "17")
set(CMAKE_C_EXTENSIONS_COMPUTED_DEFAULT "ON")
set(CMAKE_C_STANDARD_LATEST "23")
set(CMAKE_C_COMPILE_FEATURES "c_std_90;c_function_prototypes;c_std_99;c_restrict;c_variadic_macros;c_std_11;c_static_assert;c_std_17;c_std_23")
set(CMAKE_C90_COMPILE_FEATURES "c_std_90;c_function_prototypes")
set(CMAKE_C99_COMPILE_FEATURES "c_std_99;c_restrict;c_variadic_macros")
set(CMAKE_C11_COMPILE_FEATURES "c_std_11;c_static_assert")
set(CMAKE_C17_COMPILE_FEATURES "c_std_17")
set(CMAKE_C23_COMPILE_FEATURES "c_std_23")

message("CMAKE_SYSROOT: \"${CMAKE_SYSROOT}\"")
message("CMAKE_HOST_SYSTEM_PROCESSOR: \"${CMAKE_HOST_SYSTEM_PROCESSOR}\"")
message("CMAKE_CXX_COMPILER_ID: \"${CMAKE_CXX_COMPILER_ID}\"")

message("CMAKE_INSTALL_PREFIX: \"${CMAKE_INSTALL_PREFIX}\"")
message("CMAKE_INSTALL_RPATH: \"${CMAKE_INSTALL_RPATH}\"")

# Default to C++20
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()


# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(llm_genie_interface REQUIRED)

# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

#define
add_definitions(-DARM_BASED)


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # remove the line when a copyright and license is present in all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # remove the line when this package is a git repo
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

if(${CMAKE_HOST_SYSTEM_PROCESSOR} MATCHES "x86_64")
  set(SYS_ARCHITECTURE x64-ubuntu-2204)
else()
  set(SYS_ARCHITECTURE arm64-ubuntu-2204)
endif()

message("SYS_ARCHITECTURE: \"${SYS_ARCHITECTURE}\"")
include_directories(
        include
)
link_directories(${CMAKE_SYSROOT}/opt/ros/humble/lib)
link_directories(pre-built/${SYS_ARCHITECTURE}/lib)

add_definitions(-DROS_BASED)
add_definitions(-DROS_BASED_WITH_TF_PUBLISH)


###################################################################
set(LLM_GENIE llm_genie)
add_executable(${LLM_GENIE}
        src/main.cpp
        src/llm_genie.cpp
)


  target_link_libraries(${LLM_GENIE} Genie
    QnnHtp
    QnnHtpNetRunExtensions
    QnnSystem
  )
ament_target_dependencies(${LLM_GENIE}
        rclcpp
        std_msgs
        llm_genie_interface
)
install(TARGETS ${LLM_GENIE}
        DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
        DESTINATION share/${PROJECT_NAME})

install(DIRECTORY pre-built
        DESTINATION share/${PROJECT_NAME})
ament_package()


