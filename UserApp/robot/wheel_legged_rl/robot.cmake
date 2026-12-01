set(MCU_TYPE "stm32-h7")
set(CHASSIS_TYPE chassis_wheel_legged_rl)
add_compile_definitions(CHASSIS_BOARD FRICTION_NUM=2)

include_sub_directories_recursively(${CMAKE_CURRENT_LIST_DIR})
include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/UserApp/components/chassis/${CHASSIS_TYPE})

file(GLOB ROBOT_SOURCES
    "${CMAKE_CURRENT_LIST_DIR}/*.c"
    "${CMAKE_SOURCE_DIR}/UserApp/components/chassis/${CHASSIS_TYPE}/*.c"
)

list(APPEND SOURCES ${ROBOT_SOURCES})
