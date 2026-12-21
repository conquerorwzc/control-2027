# 四轴云台 + J4310 拨弹盘 + 三只 M2006 摩擦轮。
set(GIMBAL_TYPE gimbal_four_axis)

# 云台板使用 DM-MC02（STM32H723）
set(MCU_TYPE "stm32-h7")
set(SHOOT_TYPE shoot_dm_single)
add_compile_definitions(FRICTION_NUM=3)
# 重力前馈重新标定前，竖直/连发也先用位置环，避免纯力矩顶靠位抖动
add_compile_definitions(GIMBAL_BIG_PITCH_TORQUE_MODE=0)
# 暂时取消小 Pitch 编码器窗口限位，仅保留 IMU 限位
add_compile_definitions(SMALL_PITCH_ENCODER_LIMIT_ENABLE=0)
# 遥控左拨杆控制模式：
# 0 = 水平折叠模式：左[中]仅导航、左[上]水平折叠、无射击
# 1 = 摩擦轮模式：左[中]摩擦轮、左[上]摩擦轮+拨弹/视觉开火
add_compile_definitions(SENTRY_RC_MODE=1)
include_sub_directories_recursively(${CMAKE_CURRENT_LIST_DIR})
include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/UserApp/components/gimbal/${GIMBAL_TYPE})
include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/UserApp/components/shoot/${SHOOT_TYPE})
file(GLOB ROBOT_SOURCES
        "${CMAKE_CURRENT_LIST_DIR}/*.c"
        "${CMAKE_SOURCE_DIR}/UserApp/components/gimbal/${GIMBAL_TYPE}/*.c"
        "${CMAKE_SOURCE_DIR}/UserApp/components/shoot/${SHOOT_TYPE}/*.c"
)
list(APPEND SOURCES ${ROBOT_SOURCES})
