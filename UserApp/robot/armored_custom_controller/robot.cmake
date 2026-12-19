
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

# 台架测试门控(CC_TEST_BENCH): 跳过上电自动标零/初始位姿 + ESTOP 下 Ozone 写 CC_TestTrig 触发堵转标零
# + RUN 入口锚定当前位姿. 组件头 custom_controller.h 有完整说明; 删除本行即整体回正式流程.
add_compile_definitions(CC_TEST_BENCH=1)

# 数字孪生遥测(CC_TWIN_ENABLE): 关节角/前馈经 USART1 发 PC 网页面板对拍模型(arm_model/twin, 启动孪生_ctrl.bat).
# 与 0x0302 链路共用 USART1 二选一(组件头 #error 强制): 调参开孪生, 联调开链路(删这两行, CC_LINK_ENABLE 头内默认 1).
add_compile_definitions(CC_TWIN_ENABLE=1 CC_LINK_ENABLE=0)
