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


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME rebotarm_executor)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# The STM32H7 OTG core can leave TXFFLSH asserted during a host bus reset.
# Bound the HAL polling loop so one reset interrupt cannot block EP0 for ~16 s.
add_compile_definitions(HAL_USB_TIMEOUT=100000U)
include(cmake/joint7-bench.cmake)
include(cmake/posvel-profile.cmake)
option(MOTOR_TIMING_TRACE "Collect local DWT timing records in RAM_D1" OFF)
if(MOTOR_TIMING_TRACE)
    add_compile_definitions(MOTOR_TIMING_TRACE=1)
endif()

option(MOTOR_TRACK_SMOOTHING "Apply a two-step ramp to enabled TRACK positions" OFF)
if(MOTOR_TRACK_SMOOTHING)
    add_compile_definitions(MOTOR_TRACK_SMOOTHING=1)
endif()
option(MOTOR_COMPACT_FEEDBACK "Replace the high-rate JointState with CompactJointState" OFF)
if(MOTOR_COMPACT_FEEDBACK)
    add_compile_definitions(MOTOR_COMPACT_FEEDBACK=1)
endif()

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

option(STM32_ICACHE "Enable Cortex-M7 instruction cache at startup" OFF)
if(STM32_ICACHE)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE STM32_ICACHE=1)
endif()

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    User/motor_timing.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
