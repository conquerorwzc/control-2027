# Loaded only by the spring-on script. Use the existing RobotGet / RobotTask wrapper.
cmake_minimum_required(VERSION 3.19)
function(select_spring_runner)
    if(NOT ROBOT_TYPE STREQUAL "motor_sysid" OR NOT MCU_TYPE STREQUAL "stm32-h7" OR
       SYSID_INIT_ALL OR SYSID_UPRIGHT OR SYSID_LEFT_MAKEUP OR SYSID_RIGHT_CAN_DIAG OR COMMAND select_horizontal_runner)
        message(FATAL_ERROR "Spring-on needs an independent H7 motor_sysid single-leg build")
    endif()
    if(NOT SPRING_SIDE MATCHES "^(1|2)$" OR NOT SPRING_PLAN MATCHES "^(PART1|PART2|MAKEUP|RETEST|CHECK|GRID|DYNAMIC|FULL|EXTENDED|EXTENDED_GRID|EXTENDED_DYNAMIC)$"
       OR (SPRING_PLAN MATCHES "^(MAKEUP|RETEST)$" AND NOT SPRING_SIDE STREQUAL "2"))
        message(FATAL_ERROR "Use motor_sysid_spring/build.ps1 to select one side and plan")
    endif()
    set(src "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/spring.c")
    set(entry "${CMAKE_SOURCE_DIR}/UserApp/robot/motor_sysid/robot.c")
    get_target_property(files control-2026.elf SOURCES)
    if(NOT entry IN_LIST files)
        message(FATAL_ERROR "Missing motor_sysid entry")
    endif()
    target_sources(control-2026.elf PRIVATE "${src}")
    set_property(SOURCE "${entry}" APPEND PROPERTY COMPILE_DEFINITIONS SYSID_HORIZONTAL=1)
    set_source_files_properties("${src}" PROPERTIES COMPILE_OPTIONS "-fno-fast-math"
        COMPILE_DEFINITIONS "SYSID_TEST_SIDES=${SPRING_SIDE};SYSID_BATCH_PART=1;SPRING_${SPRING_PLAN}=1")
    message(STATUS "Horizontal spring-on: side=${SPRING_SIDE}, plan=${SPRING_PLAN}")
endfunction()
cmake_language(DEFER CALL select_spring_runner)
