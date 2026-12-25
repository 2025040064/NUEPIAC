cmake_minimum_required(VERSION 3.22)
if(CMAKE_HOST_WIN32 AND NOT CMAKE_SOURCE_DIR MATCHES "^[ -~]+$")
    cmake_policy(VERSION 3.20)
endif()
if(NOT CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_SOURCE_DIR}/cmake/gcc-arm-none-eabi.cmake")
endif()
project(GimbalDebug LANGUAGES C ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(HAL_DIR Drivers/STM32F4xx_HAL_Driver)
add_executable(GimbalDebug
    Core/Src/main.c
    Core/Src/gimbal_debug.c
    Core/Src/tim.c
    Core/Src/usart.c
    Core/Src/dma.c
    Core/Src/stm32f4xx_it.c
    Core/Src/stm32f4xx_hal_msp.c
    Core/Src/stm32f4xx_hal_timebase_tim.c
    Core/Src/system_stm32f4xx.c
    Core/Src/syscalls.c
    Core/Src/sysmem.c
    startup_stm32f407xx.s
)
foreach(module hal hal_cortex hal_dma hal_dma_ex hal_flash hal_flash_ex
               hal_flash_ramfunc hal_gpio hal_pwr hal_pwr_ex hal_rcc
               hal_rcc_ex hal_tim hal_tim_ex hal_uart)
    target_sources(GimbalDebug PRIVATE ${HAL_DIR}/Src/stm32f4xx_${module}.c)
endforeach()
target_include_directories(GimbalDebug PRIVATE
    Core/Inc
    ${HAL_DIR}/Inc
    ${HAL_DIR}/Inc/Legacy
    Drivers/CMSIS/Device/ST/STM32F4xx/Include
    Drivers/CMSIS/Include
)
target_compile_definitions(GimbalDebug PRIVATE USE_HAL_DRIVER STM32F407xx)
target_link_libraries(GimbalDebug PRIVATE m)
# Keep the debugger's ELF in an ASCII path when the project path contains Chinese.
if(CMAKE_HOST_WIN32 AND NOT CMAKE_BINARY_DIR MATCHES "^[ -~]+$")
    set(elf_root "${CMAKE_BINARY_DIR}")
    while(NOT elf_root MATCHES "^[ -~]+$")
        get_filename_component(elf_root "${elf_root}" DIRECTORY)
    endwhile()
    string(SHA256 build_id "${CMAKE_BINARY_DIR}")
    string(SUBSTRING "${build_id}" 0 10 build_id)
    set_target_properties(GimbalDebug PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${elf_root}/NUEPIACi-build/gimbal-debug-${build_id}")
    add_custom_command(TARGET GimbalDebug POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "$<TARGET_FILE:GimbalDebug>" "${CMAKE_BINARY_DIR}/GimbalDebug.elf"
        VERBATIM)
endif()
find_program(ARM_OBJCOPY NAMES arm-none-eabi-objcopy HINTS "${ARM_BIN}" REQUIRED)
add_custom_command(TARGET GimbalDebug POST_BUILD
    COMMAND "${ARM_OBJCOPY}" -O ihex "$<TARGET_FILE:GimbalDebug>" "${CMAKE_BINARY_DIR}/GimbalDebug.hex"
    COMMAND "${ARM_OBJCOPY}" -O binary "$<TARGET_FILE:GimbalDebug>" "${CMAKE_BINARY_DIR}/GimbalDebug.bin"
    VERBATIM
)
