cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Use pre-CMP0125 lookup for cached tools in non-ASCII Windows paths.
# On Windows this can abort CMake when the working path contains Chinese.
if(CMAKE_HOST_WIN32 AND NOT CMAKE_SOURCE_DIR MATCHES "^[ -~]+$")
    cmake_policy(VERSION 3.20)
endif()

# Keep Core inside the source tree for native object paths on Windows.
option(RESCUE_HOST_TESTS "Build native tests instead of STM32 firmware" OFF)
if(RESCUE_HOST_TESTS)
    project(RescueTests LANGUAGES C)
    enable_testing()
    add_subdirectory(Tests)
    return()
endif()

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME NUEPIACi)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
if(NOT CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_SOURCE_DIR}/cmake/gcc-arm-none-eabi.cmake")
endif()
project(${CMAKE_PROJECT_NAME} LANGUAGES C ASM)
message("Build type: " ${CMAKE_BUILD_TYPE})


# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})
option(GIMBAL_STANDALONE "Build standalone gimbal debug firmware" OFF)
if(GIMBAL_STANDALONE)
    target_compile_definitions(NUEPIACi PRIVATE GIMBAL_STANDALONE)
    target_sources(NUEPIACi PRIVATE Tools/gimbal_debug/gimbal_debug.c)
endif()
# Windows GDB can fail to reopen an ELF under a non-ASCII path.
# Keep a local copy for tools that read build/Debug directly.
if(CMAKE_HOST_WIN32 AND CMAKE_BINARY_DIR STREQUAL "${CMAKE_SOURCE_DIR}/build/Debug"
   AND NOT CMAKE_BINARY_DIR MATCHES "^[ -~]+$")
    set(elf_root "${CMAKE_BINARY_DIR}")
    while(NOT elf_root MATCHES "^[ -~]+$")
        get_filename_component(elf_root "${elf_root}" DIRECTORY)
    endwhile()
    string(SHA256 build_id "${CMAKE_BINARY_DIR}")
    string(SUBSTRING "${build_id}" 0 10 build_id)
    set_target_properties(NUEPIACi PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${elf_root}/NUEPIACi-build/gdb-${build_id}")
    add_custom_command(TARGET NUEPIACi POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "$<TARGET_FILE:NUEPIACi>" "${CMAKE_BINARY_DIR}/NUEPIACi.elf"
        BYPRODUCTS NUEPIACi.elf
        VERBATIM)
endif()

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    Core/Src/Motor/motor_control.c
    Core/Src/Communication/communication.c
    Core/Src/Motor/chassis.c
    Core/Src/Robot/robot_app.c
    Core/Src/IMU/imu.c
    Core/Src/Encoder/encoder.c
    Core/Src/Servo/servo_control.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    Core/Inc
    Core/Inc/Motor
    Core/Inc/Communication
    Core/Inc/Servo
    Core/Inc/IMU
    Core/Inc/Encoder
    Core/Inc/Robot
    Core/Inc/Common
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

include(cmake/rescue.cmake)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

# USB DFU programming through the STM32 ROM bootloader.
# Enter DFU with BT0 high and BT1 low before invoking this explicit target.
find_program(STM32_PROGRAMMER_CLI
    NAMES STM32_Programmer_CLI
    HINTS "/opt/ST/STM32CubeCLT_1.22.0/STM32CubeProgrammer/bin"
    DOC "Path to the STM32CubeProgrammer command-line tool"
)
set(STM32_DFU_PORT "USB1" CACHE STRING "STM32CubeProgrammer USB DFU port")

if(STM32_PROGRAMMER_CLI)
    add_custom_target(flash_usb
        COMMAND "${STM32_PROGRAMMER_CLI}"
                -c "port=${STM32_DFU_PORT}"
                -w "$<TARGET_FILE:${CMAKE_PROJECT_NAME}>" -v
        COMMAND "${CMAKE_COMMAND}" -E echo
                "Download verified. Set BT0 to GND and reset the board to run."
        DEPENDS ${CMAKE_PROJECT_NAME}
        COMMENT "Downloading and verifying firmware over USB DFU"
        USES_TERMINAL
        VERBATIM
    )
else()
    message(STATUS "STM32CubeProgrammer CLI not found; flash_usb target unavailable")
endif()
