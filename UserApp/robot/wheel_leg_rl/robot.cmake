set(MCU_TYPE "stm32-h7")
set(CHASSIS_DIR "${CMAKE_SOURCE_DIR}/UserApp/components/chassis/chassis_wheel_legged_rl")
add_compile_definitions(CHASSIS_BOARD FRICTION_NUM=2)
include_directories("${CMAKE_CURRENT_LIST_DIR}" "${CHASSIS_DIR}")
list(APPEND SOURCES
    "${CMAKE_CURRENT_LIST_DIR}/robot.c"
    "${CHASSIS_DIR}/chassis.c"
)
