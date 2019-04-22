# User Variables
set (SUPPORT_FUNCTION_CALL_TRACE 1)

#add_definitions( -Wl,--allow-shlib-undefined )
include (${CMAKE_CURRENT_LIST_DIR}/../common.cmake)

include_directories (.)
include_directories (../camera1/inc/)
include_directories (../camera1/src/camera_hal1)

################################################################################
add_executable( camera1-test
     camera1_test.cpp
)

target_link_libraries (camera1-test cutils)
target_link_libraries (camera1-test utils)
target_link_libraries (camera1-test log)
target_link_libraries (camera1-test camera1_bridge)

install(TARGETS camera1-test RUNTIME DESTINATION /usr/bin/ )
################################################################################
add_executable( camera1-concurrency-test
     camera1_concurrency_test.cpp
)

target_link_libraries (camera1-concurrency-test cutils)
target_link_libraries (camera1-concurrency-test utils)
target_link_libraries (camera1-concurrency-test log)
target_link_libraries (camera1-concurrency-test camera1_bridge)

install(TARGETS camera1-concurrency-test RUNTIME DESTINATION /usr/bin/ )
################################################################################
add_executable( ros-camera-test
     ros_camera_test.cpp
)
target_link_libraries (ros-camera-test cutils)
target_link_libraries (ros-camera-test utils)
target_link_libraries (ros-camera-test log)
target_link_libraries (ros-camera-test camera1_bridge)
target_link_libraries (ros-camera-test camera1_instance)
target_link_libraries (ros-camera-test camera_app_interface)

install(TARGETS ros-camera-test RUNTIME DESTINATION /usr/bin/ )
