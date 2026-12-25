set(app_sources
    Core/Src/Robot/runtime.c
    Core/Src/Robot/vehicle.c
    Core/Src/BSP/board.c
    Core/Src/BSP/drive.c
    Core/Src/BSP/oled.c
    Core/Src/Communication/wire.c
    Core/Src/Communication/transport.c
    Core/Src/Gimbal/gimbal.c
    Core/Src/Collector/collector.c
    Core/Src/Odometry/odometry.c
)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${app_sources})
foreach(dir BSP Gimbal Collector Odometry)
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE Core/Inc/${dir})
endforeach()
set_source_files_properties(${app_sources} PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra;-Werror")
add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${CMAKE_PROJECT_NAME}> ${CMAKE_PROJECT_NAME}.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${CMAKE_PROJECT_NAME}> ${CMAKE_PROJECT_NAME}.bin
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
    BYPRODUCTS ${CMAKE_PROJECT_NAME}.hex ${CMAKE_PROJECT_NAME}.bin
    VERBATIM
)
