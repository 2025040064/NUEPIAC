cmake_minimum_required(VERSION 3.22)
project(RescueTests C)
enable_testing()
set(CMAKE_C_STANDARD 11)
set(core ../Core)
add_executable(rescue_tests tests.c
  ${core}/Src/Communication/communication.c ${core}/Src/Communication/wire.c
  ${core}/Src/Robot/vehicle.c ${core}/Src/Robot/robot_app.c
  ${core}/Src/Motor/chassis.c ${core}/Src/Motor/motor_control.c
  ${core}/Src/Gimbal/gimbal.c ${core}/Src/Servo/servo_control.c
  ${core}/Src/Collector/collector.c ${core}/Src/Odometry/odometry.c)
foreach(module Common Motor Servo Robot Collector Gimbal Communication Odometry)
  target_include_directories(rescue_tests PRIVATE ${core}/Inc/${module})
endforeach()
target_compile_options(rescue_tests PRIVATE -Wall -Wextra -Werror -UNDEBUG)
target_link_libraries(rescue_tests PRIVATE m)
add_test(NAME rescue COMMAND rescue_tests)
get_target_property(test_sources rescue_tests SOURCES)
list(REMOVE_ITEM test_sources tests.c)
add_executable(replay replay.c ${test_sources})
target_include_directories(replay PRIVATE $<TARGET_PROPERTY:rescue_tests,INCLUDE_DIRECTORIES>)
target_compile_options(replay PRIVATE -Wall -Wextra -Werror -UNDEBUG)
target_link_libraries(replay PRIVATE m)
find_package(Python3 COMPONENTS Interpreter REQUIRED)
add_test(NAME simulation COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/replay.py $<TARGET_FILE:replay>)
