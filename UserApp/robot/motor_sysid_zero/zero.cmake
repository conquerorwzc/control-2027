# Only for the isolated policy-zero bench builds, never the default CLion entry.
cmake_minimum_required(VERSION 3.19)
function(select_zero_runner)
    if(NOT ROBOT_TYPE STREQUAL "motor_sysid" OR NOT MCU_TYPE STREQUAL "stm32-h7" OR
       SYSID_INIT_ALL OR SYSID_RIGHT_CAN_DIAG OR SYSID_LEFT_MAKEUP OR
       COMMAND select_horizontal_runner OR COMMAND select_spring_runner)
        message(FATAL_ERROR "Use a separate H7 motor_sysid single-leg build")
    endif()
    if(NOT ZERO_SIDE MATCHES "^(1|2)$" OR NOT ZERO_VERTICAL MATCHES "^[01]$" OR
       NOT ZERO_PLAN MATCHES "^(GRID|SHORT|MID|LONG|DYNAMIC|FULL)$" OR
       NOT ZERO_SPAN MATCHES "^[0-9]+$" OR ZERO_SPAN LESS 30 OR ZERO_SPAN GREATER 80)
        message(FATAL_ERROR "Invalid zero sweep configuration; use build.ps1")
    endif()
    set(runner "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/zero.c")
    set(entry "${CMAKE_SOURCE_DIR}/UserApp/robot/motor_sysid/robot.c")
    set(logger "${CMAKE_SOURCE_DIR}/UserApp/robot/motor_sysid/vofa_watch.c")
    get_target_property(files control-2026.elf SOURCES)
    if(NOT entry IN_LIST files OR NOT logger IN_LIST files)
        message(FATAL_ERROR "Missing robot or VOFA entry")
    endif()
    target_sources(control-2026.elf PRIVATE "${runner}")
    set_property(SOURCE "${entry}" APPEND PROPERTY COMPILE_DEFINITIONS SYSID_HORIZONTAL=1)
    math(EXPR version "4+${ZERO_VERTICAL}")
    set_property(SOURCE "${logger}" APPEND PROPERTY COMPILE_DEFINITIONS SYSID_VOFA_VERSION=${version})
    set_source_files_properties("${runner}" PROPERTIES
        COMPILE_OPTIONS "-fno-fast-math"
        COMPILE_DEFINITIONS "SYSID_TEST_SIDES=${ZERO_SIDE};ZERO_PLAN=PLAN_${ZERO_PLAN};ZERO_VERTICAL=${ZERO_VERTICAL};ZERO_SPAN=${ZERO_SPAN}")
    message(STATUS "Zero spring-off: side=${ZERO_SIDE}, vertical=${ZERO_VERTICAL}, plan=${ZERO_PLAN}, span=${ZERO_SPAN}")
endfunction()
cmake_language(DEFER CALL select_zero_runner)
