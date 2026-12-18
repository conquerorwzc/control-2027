# Set the type of chassis, gimbal and shooter modules for infantry robot
#set(CHASSIS_TYPE chassis_mecanum)
set(GIMBAL_TYPE gimbal_standard)
#set(GIMBAL_TYPE gimbal_steering_infantry)
set(SHOOT_TYPE shoot_standard)
add_compile_definitions(FRICTION_NUM=3)

# 开发板类型: 由 -DBOARD_TYPE 传入, 未指定默认 GIMBAL_BOARD
if (NOT DEFINED BOARD_TYPE)
    set(BOARD_TYPE "GIMBAL_BOARD")
endif ()

if (BOARD_TYPE STREQUAL "ONE_BOARD")
    set(MCU_TYPE "stm32-h7")
elseif (BOARD_TYPE STREQUAL "GIMBAL_BOARD")
    set(MCU_TYPE "stm32-f4")
elseif (BOARD_TYPE STREQUAL "CHASSIS_BOARD")
    set(MCU_TYPE "stm32-h7")
else ()
    message(FATAL_ERROR "Unknown BOARD_TYPE '${BOARD_TYPE}' (expected ONE_BOARD / GIMBAL_BOARD / CHASSIS_BOARD)")
endif ()

add_compile_definitions(${BOARD_TYPE})

# Include directories for header file searching
include_sub_directories_recursively(${CMAKE_CURRENT_LIST_DIR})
include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/UserApp/components/shoot/${SHOOT_TYPE})
include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/UserApp/components/gimbal/${GIMBAL_TYPE})
include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/UserApp/components/chassis/${CHASSIS_TYPE})

# Define source files for the robot application
# 机器人自己的源码(含 comm/ ctrl/ gimbal_ik/ ui/ 子文件夹)递归收集
file(GLOB_RECURSE ROBOT_LOCAL_SOURCES
        CONFIGURE_DEPENDS
        "${CMAKE_CURRENT_LIST_DIR}/*.c"
)
# 组件目录保持非递归, 与改动前一致(避免 CHASSIS_TYPE 为空时误收其它底盘)
file(GLOB ROBOT_COMPONENT_SOURCES
        "${CMAKE_SOURCE_DIR}/UserApp/components/chassis/${CHASSIS_TYPE}/*.c"
        "${CMAKE_SOURCE_DIR}/UserApp/components/gimbal/${GIMBAL_TYPE}/*.c"
        "${CMAKE_SOURCE_DIR}/UserApp/components/shoot/${SHOOT_TYPE}/*.c"
)

# Add the robot source files to the global SOURCES list
list(APPEND SOURCES ${ROBOT_LOCAL_SOURCES} ${ROBOT_COMPONENT_SOURCES})