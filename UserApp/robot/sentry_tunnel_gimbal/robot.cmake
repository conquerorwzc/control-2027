# 四轴云台 + J4310 拨弹盘 + 三只 M2006 摩擦轮。
set(GIMBAL_TYPE gimbal_four_axis)

# 云台板使用 DM-MC02（STM32H723）
set(MCU_TYPE "stm32-h7")
set(SHOOT_TYPE shoot_dm_single)
add_compile_definitions(FRICTION_NUM=3)
# 竖直/连发恢复纯力矩顶靠位（依赖重力前馈和顶靠位力矩标定）
add_compile_definitions(GIMBAL_BIG_PITCH_TORQUE_MODE=1)
# 暂时取消小 Pitch 编码器窗口限位，仅保留 IMU 限位
add_compile_definitions(SMALL_PITCH_ENCODER_LIMIT_ENABLE=0)
# 竖直 Yaw 控制版本：0 = 大 Yaw 虚拟 IMU 世界闭环；1 = 小 Yaw 优先。
add_compile_definitions(SENTRY_YAW_SMALL_PRIORITY=0)

include_sub_directories_recursively(${CMAKE_CURRENT_LIST_DIR})
include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/UserApp/components/gimbal/${GIMBAL_TYPE})
include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/UserApp/components/shoot/${SHOOT_TYPE})
file(GLOB ROBOT_SOURCES
        "${CMAKE_CURRENT_LIST_DIR}/*.c"
        "${CMAKE_SOURCE_DIR}/UserApp/components/gimbal/${GIMBAL_TYPE}/*.c"
        "${CMAKE_SOURCE_DIR}/UserApp/components/shoot/${SHOOT_TYPE}/*.c"
)
list(APPEND SOURCES ${ROBOT_SOURCES})
