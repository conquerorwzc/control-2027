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
# 遥控左拨杆控制模式：
# 0 = 水平折叠模式：左[中]仅导航、左[上]水平折叠、无射击
# 1 = 组合模式：左[中]自瞄+导航、左[上]自瞄+导航+摩擦轮+视觉开火、
#     左[下]手动、左[下]+右[上]水平折叠；左[中]/[上]+右[上]无目标 0.5s 扫头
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
