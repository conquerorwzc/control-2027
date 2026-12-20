# 在仓库根目录用主机 GCC 运行，独立于固件交叉编译。
# cmake -S tests/armored_chassis -B build/board-test -G Ninja -DCMAKE_C_COMPILER=gcc
# cmake --build build/board-test
# ctest --test-dir build/board-test --output-on-failure
cmake_minimum_required(VERSION 3.16)
project(armored_board_test C)
enable_testing()

# 硬件接口由测试文件提供。空头文件只在独立构建目录生成。
set(stubs "${CMAKE_CURRENT_BINARY_DIR}/stubs")
foreach(header main usart bsp_usart bsp_can bsp_dwt bsp_log buzzer controller dji_motor dmmotor ins_task FreeRTOS)
    file(WRITE "${stubs}/${header}.h" "")
endforeach()

set(root "${CMAKE_CURRENT_LIST_DIR}/../..")
add_executable(board_test board_test.c)
target_include_directories(board_test PRIVATE
    "${stubs}"
    "${root}/UserApp/robot/armored_chassis"
    "${root}/UserApp/components/chassis/chassis_armored"
    "${root}/Modules/algorithm/crc8"
    "${root}/Modules/can_comm"
    "${root}/Modules/daemon"
    "${root}/Modules/message_center"
    "${root}/Modules/motor"
    "${root}/Modules/referee"
    "${root}/Modules/remote")
target_compile_options(board_test PRIVATE -Wall -Wextra -UNDEBUG)
target_link_libraries(board_test PRIVATE m)
add_test(NAME armored_chassis COMMAND board_test)
