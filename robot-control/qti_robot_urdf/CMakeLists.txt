cmake_minimum_required(VERSION 3.5)
project(qti_robot_urdf)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

add_compile_options(-g -Wall -Wextra -Wpedantic -O0)

find_package(ament_cmake REQUIRED)
find_package(urdf REQUIRED)

install(DIRECTORY urdf
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY conf/
  DESTINATION /data/
)

ament_package()
