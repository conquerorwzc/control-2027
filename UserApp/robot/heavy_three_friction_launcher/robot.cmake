# H7 解码 DBUS，C 板只接收 CAN1 下行，所有电机连接 CAN2。
set(GIMBAL_TYPE gimbal_dm)
set(SHOOT_TYPE shoot_standard)

# shoot.c 单独包含 shoot.h，须在声明数组之前引入本车型的轮数。
set_property(SOURCE "${CMAKE_SOURCE_DIR}/UserApp/components/shoot/${SHOOT_TYPE}/shoot.c"
             APPEND PROPERTY COMPILE_OPTIONS "-include" "${CMAKE_CURRENT_LIST_DIR}/launcher_layout.h")

# 头文件搜索路径
include_sub_directories_recursively(${CMAKE_CURRENT_LIST_DIR})
include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/UserApp/components/gimbal/${GIMBAL_TYPE})
include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/UserApp/components/shoot/${SHOOT_TYPE})

# 源文件: 本目录 + 云台组件 + 发射组件
file(GLOB ROBOT_SOURCES
        CONFIGURE_DEPENDS
        "${CMAKE_CURRENT_LIST_DIR}/*.c"
        "${CMAKE_SOURCE_DIR}/UserApp/components/gimbal/${GIMBAL_TYPE}/*.c"
        "${CMAKE_SOURCE_DIR}/UserApp/components/shoot/${SHOOT_TYPE}/*.c"
)

list(APPEND SOURCES ${ROBOT_SOURCES})
