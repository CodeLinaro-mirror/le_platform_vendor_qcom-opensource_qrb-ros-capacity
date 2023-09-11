cmake_minimum_required(VERSION 3.8)
project(api_so)
set(library_name amr_api)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-g -Wall -Wextra -Wpedantic)
endif()

include_directories(
    ${PROJECT_SOURCE_DIR}/include
    )

install(DIRECTORY include/
  DESTINATION include
)
add_library(${library_name} SHARED
	src/amr_callback_base.cpp
	src/amr_manager.cpp
  src/amr_manager_c.cpp
)

aux_source_directory(./src SRC_LIST)

