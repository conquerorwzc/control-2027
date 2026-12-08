set(MCU_TYPE "stm32-h7")
add_compile_definitions(ONE_BOARD)

include_directories(${CMAKE_CURRENT_LIST_DIR})
list(APPEND SOURCES "${CMAKE_CURRENT_LIST_DIR}/robot.c")
