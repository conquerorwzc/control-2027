# ============================================================
# heavy_three_friction_launcher —— 发射机构 + 云台台架测试目标
# 只编译「云台 + 发射」两个组件，不编译底盘、不编译超级电容
# 选型方式: 根 CMakeLists.txt 的 ROBOT_TYPE 指向本目录
# ============================================================

# 组件选型: 云台用标准云台, 发射用标准发射(三摩擦轮)
# 拨盘电机是达妙 DM-J4310, 不走 shoot 组件的 3508 通道, 由 UserApp/robot/robot.c 直接驱动;
# shoot_standard 在这里只负责三只摩擦轮(它内部那只 loader_motor 是占位配置, 见 robot_config.h)
set(GIMBAL_TYPE gimbal_standard)
set(SHOOT_TYPE  shoot_standard)

# 三摩擦轮 + 旧版 DJI 遥控(DBUS, 走 USART3)
add_compile_definitions(FRICTION_NUM=3)
add_compile_definitions(USE_DUAL_RC)
# 台架实测的 pitch 前馈(只在 gimbal_standard 里用 BENCH_PITCH_FF 开关)
add_compile_definitions(BENCH_PITCH_FF=1)
# pitch 硬限位(-15~0°): 目标夹紧 + 越界强制回拉
add_compile_definitions(BENCH_PITCH_LIMIT=1)
# pitch 用达妙 DM 电机(由 gimbal_standard 直接初始化与驱动)
add_compile_definitions(GIMBAL_PITCH_DM=1)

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
