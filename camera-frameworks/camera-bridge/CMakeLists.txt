cmake_minimum_required(VERSION 2.6)

include (${CMAKE_CURRENT_LIST_DIR}/common.cmake)

project (camera-bridge)

set (LIBCAMERA_API_PATH  ${CMAKE_CURRENT_LIST_DIR}/libcamera1_bridge)
set (CAMERA_TEST_PATH    ${CMAKE_CURRENT_LIST_DIR}/test)
set (CAMERA_API_OUT_PATH ${PROJECT_BINARY_DIR})

###################################camera1_bridge################################################
# User Variables
set (SUPPORT_FUNCTION_CALL_TRACE 1)

include (${CMAKE_CURRENT_LIST_DIR}/common.cmake)

add_library( camera1_bridge SHARED
    camera1/src/Camera1Interface.cpp
    camera1/src/Camera1FWI.cpp
)

add_library( camera1_instance SHARED
    camera1/src/Camera1Instance.cpp
)

add_library( camera_app_interface SHARED
    camera1/src/CameraAPPInterface.cpp
)

# Libraries to compile
target_link_libraries (camera1_bridge cutils)
target_link_libraries (camera1_bridge utils)
target_link_libraries (camera1_bridge glib-2.0)
target_link_libraries (camera1_bridge stdc++)
target_link_libraries (camera1_bridge camera1_client)
target_link_libraries (camera1_bridge binder)

# Libraries to compile
target_link_libraries (camera1_instance cutils)
target_link_libraries (camera1_instance utils)
target_link_libraries (camera1_instance log)
target_link_libraries (camera1_instance camera1_bridge)

# Libraries to compile
target_link_libraries (camera_app_interface cutils)
target_link_libraries (camera_app_interface utils)
target_link_libraries (camera_app_interface log)
target_link_libraries (camera_app_interface camera1_bridge)
target_link_libraries (camera_app_interface camera1_instance)

# Include Paths
include_directories (.)
include_directories (${CMAKE_CURRENT_LIST_DIR}/camera1/inc)
include_directories (${SYSTEM_INC_PATH}/system/core/include)

# frameworks headers need to be installed to SYSTEM_INC_PATH
include_directories (${WORKSPACE}/vendor/qcom/opensource/robotics-oss/camera-frameworks/camera-server/include)
include_directories (${WORKSPACE}/frameworks/binder/include)

add_definitions( -g )

install(TARGETS camera1_bridge LIBRARY DESTINATION /usr/lib/ )
install(TARGETS camera1_instance LIBRARY DESTINATION /usr/lib/ )
install(TARGETS camera_app_interface LIBRARY DESTINATION /usr/lib/ )

#######################################camera1_test##########################################################
add_subdirectory (${CAMERA_TEST_PATH} ${CAMERA_API_OUT_PATH}/test)
