set(MCU_TYPE "stm32-h7")
set(CHASSIS_DIR "${CMAKE_SOURCE_DIR}/UserApp/components/chassis/chassis_wheelleg_demo")
set(LEG_LENGTH_DIR "${CMAKE_SOURCE_DIR}/UserApp/components/chassis/leg_length_control")
include_directories(BEFORE "${CMAKE_CURRENT_LIST_DIR}" "${CHASSIS_DIR}" "${LEG_LENGTH_DIR}")
add_compile_definitions(CHASSIS_BOARD FRICTION_NUM=2)
option(SYSID_INIT_ALL "Read all six motors while driving only the selected trial" OFF)
# CLion Debug 使用右腿横放无簧 386 项扩展辨识，横放 build.ps1 独立选择计划。
if(CMAKE_BINARY_DIR STREQUAL "${CMAKE_SOURCE_DIR}/cmake-build-debug" AND NOT COMMAND select_horizontal_runner)
    set(SYSID_UPRIGHT OFF)
    set(HORIZONTAL_SIDE 2)
    set(HORIZONTAL_PLAN EXTENDED)
    include("${CMAKE_CURRENT_LIST_DIR}/../motor_sysid_horizontal/horizontal.cmake")
endif()
if(SYSID_INIT_ALL)
    add_compile_definitions(SYSID_INIT_ALL=1 VOFA_MAX_CHANNELS=39)
endif()
set(SYSID_SOURCES
    "${CMAKE_CURRENT_LIST_DIR}/robot.c"
    "${CMAKE_CURRENT_LIST_DIR}/vofa_watch.c"
    "${CHASSIS_DIR}/chassis.c"
    "${LEG_LENGTH_DIR}/length_control.c"
)
list(APPEND SOURCES ${SYSID_SOURCES})
set_source_files_properties(${SYSID_SOURCES} PROPERTIES COMPILE_OPTIONS "-fno-fast-math")
foreach(setting SYSID_EXPERIMENT SYSID_TEST_SIDES SYSID_BATCH_PART SYSID_HIP_PATTERN SYSID_TRIAL_DIRECTION HIP_SWEEP_AMPLITUDE_RAD)
    if(DEFINED ${setting})
        set_property(SOURCE "${CMAKE_CURRENT_LIST_DIR}/robot.c" APPEND PROPERTY COMPILE_DEFINITIONS "${setting}=${${setting}}")
    endif()
endforeach()
