# Horizontal rig only. Loaded by build.ps1 in a dedicated build directory.
cmake_minimum_required(VERSION 3.19)
function(select_horizontal_runner)
    if(NOT ROBOT_TYPE STREQUAL "motor_sysid" OR NOT MCU_TYPE STREQUAL "stm32-h7" OR
       SYSID_RIGHT_CAN_DIAG OR SYSID_LEFT_MAKEUP OR SYSID_INIT_ALL)
        message(FATAL_ERROR "The horizontal runner needs the H7 motor_sysid single-leg target")
    endif()
    if(NOT HORIZONTAL_SIDE MATCHES "^(1|2)$" OR NOT HORIZONTAL_PLAN MATCHES "^(CHECK|GRID|DYNAMIC|FULL)$")
        message(FATAL_ERROR "Use build.ps1 to choose the leg and the test plan")
    endif()
    set(runner "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/horizontal.c")
    set(original "${CMAKE_SOURCE_DIR}/UserApp/robot/motor_sysid/robot.c")
    get_target_property(files control-2026.elf SOURCES)
    if(NOT original IN_LIST files)
        message(FATAL_ERROR "motor_sysid entry point not found")
    endif()
    target_sources(control-2026.elf PRIVATE "${runner}")
    set_property(SOURCE "${original}" APPEND PROPERTY COMPILE_DEFINITIONS SYSID_HORIZONTAL=1)
    set_source_files_properties("${runner}" PROPERTIES
        COMPILE_OPTIONS "-fno-fast-math"
        COMPILE_DEFINITIONS "SYSID_TEST_SIDES=${HORIZONTAL_SIDE};HORIZONTAL_${HORIZONTAL_PLAN}=1")
    message(STATUS "Horizontal spring-off: side=${HORIZONTAL_SIDE}, plan=${HORIZONTAL_PLAN}")
endfunction()
cmake_language(DEFER CALL select_horizontal_runner)
