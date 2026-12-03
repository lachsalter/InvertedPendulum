cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Bench build: text console over the ST-LINK virtual COM port, see spec.md "Bench mode"
#   cmake --preset Debug -B build/DebugBench -DBENCH_MODE=ON
option(BENCH_MODE "Build the bench-mode firmware (Commander-style console instead of the F4 protocol)" OFF)

# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME esc)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM, C and C++ (application code in Core/Src/*.cpp)
enable_language(C CXX ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/app.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/analog_monitor.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/irq_handlers.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/motor_controller.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/pwm3.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/rotor_encoder.cpp
    $<$<BOOL:${BENCH_MODE}>:${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/bench_console.cpp>
    $<$<NOT:$<BOOL:${BENCH_MODE}>>:${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/esc_link.cpp>
    # Shared by both firmwares (firmware/common): UART, IRQ dispatcher, frame layer
    ${CMAKE_CURRENT_SOURCE_DIR}/../common/com.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../common/irq_dispatcher.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../common/packet.cpp
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    ${CMAKE_CURRENT_SOURCE_DIR}/../common
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
    $<$<BOOL:${BENCH_MODE}>:BENCH_MODE>
)

# printf with floats for the bench console (newlib-nano leaves it out by default)
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
    $<$<BOOL:${BENCH_MODE}>:-u _printf_float>
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
