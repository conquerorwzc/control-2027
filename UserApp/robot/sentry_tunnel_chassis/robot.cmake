# Set the type of chassis, gimbal and shooter modules for infantry robot
set(CHASSIS_TYPE chassis_omni)
set(GIMBAL_TYPE gimbal_standard)
set(SHOOT_TYPE shoot_standard)
add_compile_definitions(FRICTION_NUM=2)


# 底盘板直连远程遥控器（旧款 DJI DBUS，接 USART3）。
#add_compile_definitions(USE_LOCAL_RC)
# 暂时关闭速度观测器与三轴速度闭环；需要恢复时注释掉这一行。
#add_compile_definitions(DISABLE_SPEED_OBSERVER)
# 暂时关闭航向保持，避免摇杆回中后 yaw PID 自行给 wz；需要恢复时注释掉这一行。
add_compile_definitions(DISABLE_YAW_HOLD)
# USE_DUAL_RC 选择旧款 DBUS 遥控器数据格式；USE_DUAL_RC_NEW 为 VT13。
add_compile_definitions(USE_DUAL_RC)
#add_compile_definitions(USE_DUAL_RC_NEW)
# 与 sentry_tunnel_gimbal 的 SENTRY_RC_MODE 保持一致：左[中]/[上]进入导航。
add_compile_definitions(SENTRY_RC_MODE=1)




# Include directories for header file searching
include_sub_directories_recursively(${CMAKE_CURRENT_LIST_DIR})
include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/UserApp/components/shoot/${SHOOT_TYPE})
include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/UserApp/components/gimbal/${GIMBAL_TYPE})
include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/UserApp/components/chassis/${CHASSIS_TYPE})

# Define source files for the robot application
file(GLOB ROBOT_SOURCES
        "${CMAKE_CURRENT_LIST_DIR}/*.c"
        "${CMAKE_SOURCE_DIR}/UserApp/components/chassis/${CHASSIS_TYPE}/*.c"
        "${CMAKE_SOURCE_DIR}/UserApp/components/chassis/${CHASSIS_TYPE}/speed_observer/*.c"
        "${CMAKE_SOURCE_DIR}/UserApp/components/gimbal/${GIMBAL_TYPE}/*.c"
        "${CMAKE_SOURCE_DIR}/UserApp/components/shoot/${SHOOT_TYPE}/*.c"
)

# Add the robot source files to the global SOURCES list
list(APPEND SOURCES ${ROBOT_SOURCES})
