cmake_minimum_required(VERSION 3.20)

# Host build (default):   unit tests, coverage, simulation library
#   cmake -B build -G Ninja && cmake --build build && ctest --test-dir build
#
# Target build:           bootloader + application for the STM32G474RE
#   cmake -B build-arm -G Ninja -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake
#   cmake --build build-arm

project(foc_servo_drive VERSION 0.1.0 LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

include(cmake/version.cmake)

option(FOC_WERROR "Treat warnings as errors" ON)
option(FOC_COVERAGE "Build host tests with gcov coverage" OFF)

set(FOC_WARNINGS -Wall -Wextra -Wshadow -Wdouble-promotion -Wconversion -Wno-sign-conversion
                 -Wformat=2 -Wundef -Wstrict-prototypes)
if(FOC_WERROR)
    list(APPEND FOC_WARNINGS -Werror)
endif()

add_subdirectory(firmware)

if(NOT CMAKE_CROSSCOMPILING)
    enable_testing()
    add_subdirectory(tests)
endif()
