cmake_minimum_required(VERSION 3.5)
project(pose_compensator)
#set(CMAKE_BUILD_TYPE debug)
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

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav_2d_msgs REQUIRED)
find_package(PCL REQUIRED )
find_package(Eigen3)
find_package(OpenCV REQUIRED)
find_package(arm_interfaces REQUIRED)
include_directories( ${PCL_INCLUDE_DIRS} )
include_directories( ${OpenCV_INCLUDE_DIRS} )

include_directories( ${PROJECT_SOURCE_DIR} )
include_directories("/usr/local/include/lebai/") 
include_directories("/home/mengwei/pose_compensator_ws/install/arm_interfaces/include/") 

add_definitions( ${PCL_DEFINITIONS} )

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




add_executable(compensator_service src/final_navi_service.cpp  src/local_pose_estimator.cpp src/arm_controller.cpp src/arm_node.cpp)

add_executable(compensator_client src/final_navi_client.cpp)




target_link_libraries(compensator_service ${PCL_LIBRARIES})
target_link_libraries(compensator_service ${OpenCV_LIBS})
target_link_libraries(compensator_service "/usr/local/lib/liblebai-cpp.so.1.1.7")





ament_target_dependencies(
        compensator_service
        "rclcpp"
        "std_msgs"
        "sensor_msgs"
        "nav_msgs"
        "arm_interfaces"
)

ament_target_dependencies(
        compensator_client
        "rclcpp"
        "std_msgs"
        "sensor_msgs"
        "nav_msgs"
        "arm_interfaces"
)


install(TARGETS
        compensator_service  
        DESTINATION lib/${PROJECT_NAME}) 
install(TARGETS
        compensator_client  
        DESTINATION lib/${PROJECT_NAME})               
ament_package()
