# Set the type of chassis, gimbal and shooter modules for infantry wheel legged
set(CHASSIS_TYPE chassis_steering)

# 底盘板使用 H7，覆盖 CMakeLists.txt 里的默认值
set(MCU_TYPE "stm32-h7")
set(GIMBAL_TYPE gimbal_standard)
set(SHOOT_TYPE shoot_standard)
add_compile_definitions(FRICTION_NUM=2)

option(CHASSIS_STEERING_HKUST "Use the HKUST supercap protocol for the steering chassis" ON)
if (CHASSIS_STEERING_HKUST)
    add_compile_definitions(CHASSIS_STEERING_HKUST)
endif ()

# Include directories for header file searching
include_sub_directories_recursively(${CMAKE_CURRENT_LIST_DIR})
include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/UserApp/components/shoot/${SHOOT_TYPE})
include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/UserApp/components/gimbal/${GIMBAL_TYPE})
include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/UserApp/components/chassis/${CHASSIS_TYPE})

# Define source files for the robot application
file(GLOB_RECURSE ROBOT_SOURCES
        "${CMAKE_CURRENT_LIST_DIR}/*.c"
        "${CMAKE_SOURCE_DIR}/UserApp/components/chassis/${CHASSIS_TYPE}/*.c"
        "${CMAKE_SOURCE_DIR}/UserApp/components/gimbal/${GIMBAL_TYPE}/*.c"
        "${CMAKE_SOURCE_DIR}/UserApp/components/shoot/${SHOOT_TYPE}/*.c"
)

# Add the robot source files to the global SOURCES list
list(APPEND SOURCES ${ROBOT_SOURCES})
