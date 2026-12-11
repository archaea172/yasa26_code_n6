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

message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Compiler options
set(STM32_MCU_FLAGS  "-mcpu=cortex-m55 -mfpu=fpv5-d16 -mfloat-abi=hard -mcmse " )

#Linker options
set(STM32_LINKER_SCRIPT STM32N657XX_LRUN.ld)
set(STM32_LINKER_OPTION  )

# Set the project name
set(CMAKE_PROJECT_NAME yasa26_code_n6_Appli)
project(${CMAKE_PROJECT_NAME})

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Include mx-generated
include("mx-generated.cmake")


# In order to use CMake for cross-compiling
set(CMAKE_CXX_COMPILER_FORCED "true")

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
    USE_RETARGET_IO_FROM_TOOL=1
)

# Enable CMake support for ASM and C languages
enable_language(C ASM)

set(LD19_ROOT
    "${CMAKE_CURRENT_SOURCE_DIR}/../Drivers/LD19"
)

set(VL53L5CX_ROOT
    "${CMAKE_CURRENT_SOURCE_DIR}/../Drivers/VL53L5CX"
)

# CMSIS-DSP
set(CMSISCORE
    "${CMAKE_CURRENT_SOURCE_DIR}/../Drivers/CMSIS"
)

# Cortex-M55 Helium
set(HELIUM ON)
set(LOOPUNROLL ON)

add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../ThirdParty/CMSIS-DSP/Source"
                 "${CMAKE_CURRENT_BINARY_DIR}/CMSIS-DSP")

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    "${LD19_ROOT}/Inc"
    "${VL53L5CX_ROOT}/VL53L5CX_ULD_API/inc"
    "${VL53L5CX_ROOT}/Platform"
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    "${CMAKE_CURRENT_SOURCE_DIR}/../Drivers/STM32N6xx_HAL_Driver/Src/stm32n6xx_hal_cacheaxi.c"
    "${LD19_ROOT}/Src/ld19.c"
    "${VL53L5CX_ROOT}/VL53L5CX_ULD_API/src/vl53l5cx_api.c"
    "${VL53L5CX_ROOT}/Platform/platform.c"
    "${CMAKE_SOURCE_DIR}/Core/Src/tof_app.c"
    "${CMAKE_SOURCE_DIR}/Core/Src/vl53_ai.c"
    "${CMAKE_SOURCE_DIR}/Core/Src/dynamixel.c"
    "${CMAKE_SOURCE_DIR}/Core/Src/robot_drive.c"
    "${CMAKE_SOURCE_DIR}/Core/Src/mcl_n6.c"
    "${CMAKE_SOURCE_DIR}/Core/Src/pursuit.c"
)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    # Add user defined libraries
    CMSISDSP
)

target_compile_options(CMSISDSP PRIVATE
    -O3
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Validate that STM32CubeMX code is compatible with C standard
if((CMAKE_C_STANDARD EQUAL 90) OR (CMAKE_C_STANDARD EQUAL 99))
    message(ERROR "Generated code requires C11 or higher")
endif()

include(STM32CubeAIStudio.cmake)
set_property(TARGET ${CMAKE_PROJECT_NAME} APPEND PROPERTY LINK_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/${STM32_LINKER_SCRIPT}")







