cmake_minimum_required(VERSION 3.5)
project(qrchal)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

add_compile_options(-g -Wall -Wextra -Wpedantic -O0 -fPIC)

include_directories(
  include
)

add_library(qrchal SHARED src/qti_qrc_hal.c src/qti_qrc_uart.c)
SET_TARGET_PROPERTIES(qrchal PROPERTIES VERSION 1.0)
target_link_libraries(qrchal gpiod)
set_target_properties(qrchal PROPERTIES PUBLIC_HEADER include/qti_qrc_hal.h)


add_executable(libqrchal_test test/qti_qrc_test.c)
target_link_libraries(libqrchal_test qrchal)

install(TARGETS
    qrchal
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
    PUBLIC_HEADER DESTINATION include
)

install(TARGETS
    libqrchal_test
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
)
