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
set(CMAKE_PROJECT_NAME TEXNITIS-F767ETHER)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# zenoh-pico (FreeRTOS + LWIP)
set(BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)
set(WITH_FREERTOS_LWIP ON CACHE BOOL "" FORCE)
set(WITH_FREERTOS_PLUS_TCP OFF CACHE BOOL "" FORCE)
set(WITH_ZEPHYR OFF CACHE BOOL "" FORCE)
set(CHECK_THREADS OFF CACHE STRING "" FORCE)
# Reduce zenoh-pico buffer sizes for MCU memory constraints
set(BATCH_UNICAST_SIZE 2048 CACHE STRING "" FORCE)
set(FRAG_MAX_SIZE 4096 CACHE STRING "" FORCE)
add_subdirectory(Lib/zenoh-pico)
if(TARGET zenohpico_static)
    target_include_directories(zenohpico_static PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/Core/Inc
        ${CMAKE_CURRENT_SOURCE_DIR}/LWIP/App
        ${CMAKE_CURRENT_SOURCE_DIR}/LWIP/Target
        ${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/Third_Party/LwIP/src/include
        ${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/Third_Party/LwIP/system
        ${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/Third_Party/LwIP/system/arch
        ${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/Third_Party/FreeRTOS/Source/include
        ${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS
        ${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM7
        ${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM7/r0p1
        ${CMAKE_CURRENT_SOURCE_DIR}/Drivers/CMSIS/Include
        ${CMAKE_CURRENT_SOURCE_DIR}/Drivers/CMSIS/Device/ST/STM32F7xx/Include
        ${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32F7xx_HAL_Driver/Inc
    )
    target_compile_definitions(zenohpico_static PUBLIC
        USE_HAL_DRIVER
        STM32F767xx
    )
endif()

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    Core/Src/imu_lsm6dsv16x.c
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
    zenohpico::static
)
