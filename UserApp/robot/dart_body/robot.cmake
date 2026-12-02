# 飞镖控制板 V1.2 : STM32F405RGT6 + 8MHz 晶振, 与 C 板(F407IGHx)不共用硬件层
set(MCU_TYPE "stm32-f4-dart")

include_directories(${CMAKE_CURRENT_LIST_DIR})

list(APPEND SOURCES
        "${CMAKE_CURRENT_LIST_DIR}/dart_bench.c"
        "${CMAKE_CURRENT_LIST_DIR}/robot.c"
        "${CMAKE_CURRENT_LIST_DIR}/wing.c"
)
