cmake_minimum_required(VERSION 3.8.2)
project(qrb_ros_battery
    LANGUAGES C CXX)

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

include_directories(
    ./include
    ${SYSROOT_LIBDIR}/dbus-1.0/include
    ${SYSROOT_INCDIR}/dbus-1.0
    ${SYSROOT_INCDIR}/dbus/
    ${SYSROOT_LIBDIR}/aarch64-linux-gnu/dbus-1.0/include
)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rclcpp_components REQUIRED)

add_executable(qrb_ros_battery src/battery_node.cpp)

ament_target_dependencies(qrb_ros_battery
  rclcpp
  sensor_msgs
)

target_link_libraries(qrb_ros_battery
    battery_client
    rclcpp
    rcl
    tracetools
    rcutils
    class_loader
    std_msgs__rosidl_typesupport_cpp
    sensor_msgs__rosidl_typesupport_cpp
    dbus-1)

install(TARGETS
    qrb_ros_battery
    RUNTIME DESTINATION lib/${PROJECT_NAME}
    )

ament_package()