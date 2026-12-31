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
set(CMAKE_PROJECT_NAME Sentry_Chassis)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}
        HLY/application/Inc/app_chassis.h
        HLY/application/Src/app_chassis.c
        HLY/application/Inc/app_data_exchange.h
        HLY/application/Src/app_data_exchange.c
        HLY/application/Inc/app_remote_control.h
        HLY/application/Src/app_remote_control.c
        HLY/device/Inc/dvc_power_meter.h
        HLY/device/Src/dvc_power_meter.c
        HLY/algorithm/Inc/alg_fourier_filter.h)

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
        HLY/algorithm/Src/alg_chassis_following.c
        HLY/algorithm/Src/alg_finite_state_machine.c
        HLY/algorithm/Src/alg_fourier_filter.c
        HLY/algorithm/Src/alg_kalman_filter.c
        HLY/algorithm/Src/alg_omni_wheel_chassis.c
        HLY/algorithm/Src/alg_PID.c
        HLY/algorithm/Src/alg_power_management.c
        HLY/algorithm/Src/alg_queue.c
        HLY/algorithm/Src/alg_rotation_matrix.c
        HLY/algorithm/Src/alg_slope_constrained_planner.c
        HLY/algorithm/Src/alg_spin_top.c
        HLY/algorithm/Src/alg_timer.c
        HLY/algorithm/Src/alg_torque_compensation.c
        HLY/application/Src/app_IMU.c
        HLY/application/Src/app_motor.c
        HLY/device/Src/dvc_BMI088.c
        HLY/device/Src/dvc_DJI_M3508.c
        HLY/driver/Src/drv_can.c
        HLY/driver/Src/drv_math.c
        HLY/driver/Src/drv_pwm.c
        HLY/driver/Src/drv_spi.c
        HLY/driver/Src/drv_wdg.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
        HLY/algorithm/Inc
        HLY/application/Inc
        HLY/device/Inc
        HLY/driver/Inc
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
