
set(MCU_TYPE "stm32-f4") #大疆C板(STM32F407IGH6); 切回MC-02用下一行
#set(MCU_TYPE "stm32-h7") #采用DM MC02(H723)控制板

# 自定义控制器(主臂)执行组件
set(CustomController_TYPE custom_controller_6dof)

# 头文件搜索路径
include_sub_directories_recursively(${CMAKE_CURRENT_LIST_DIR})
include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/UserApp/components/custom_controller/${CustomController_TYPE})

# 本目录 + 组件源文件加入全局编译列表
file(GLOB ROBOT_SOURCES
        "${CMAKE_CURRENT_LIST_DIR}/*.c"
        "${CMAKE_SOURCE_DIR}/UserApp/components/custom_controller/${CustomController_TYPE}/*.c"
)

list(APPEND SOURCES ${ROBOT_SOURCES})
