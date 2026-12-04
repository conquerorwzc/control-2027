set(MCU_TYPE "stm32-h7")
option(RL_CACHEABLE_D1 "Cache AXI SRAM; explicitly maintain DMA buffers" ON)
if(RL_CACHEABLE_D1)
    add_compile_definitions(RL_CACHEABLE_D1=1)
endif()
set(CHASSIS_TYPE chassis_wheel_legged_rl)
add_compile_definitions(CHASSIS_BOARD FRICTION_NUM=2 USE_CUBE_AI ROBOT_TYPE_wheel_legged_rl)

include_sub_directories_recursively(${CMAKE_CURRENT_LIST_DIR})
include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/UserApp/components/chassis/${CHASSIS_TYPE})
set(P1_NETWORK_DIR "${CMAKE_SOURCE_DIR}/UserApp/components/chassis/${CHASSIS_TYPE}/generated/p1_flat_1127/cubeai")
include_directories(BEFORE "${P1_NETWORK_DIR}")

set(X_CUBE_AI_ROOT
    "$ENV{USERPROFILE}/STM32Cube/Repository/Packs/STMicroelectronics/X-CUBE-AI/10.2.1"
    CACHE PATH "Path to the installed X-CUBE-AI 10.2.1 pack"
)
set(X_CUBE_AI_DIR "${X_CUBE_AI_ROOT}/Middlewares/ST/AI")
set(X_CUBE_AI_RUNTIME "${X_CUBE_AI_DIR}/Lib/GCC/STM32H7/NetworkRuntime1020_CM7_GCC.a")
if(NOT EXISTS "${X_CUBE_AI_DIR}/Inc/ai_platform.h" OR NOT EXISTS "${X_CUBE_AI_RUNTIME}")
    message(FATAL_ERROR "Install X-CUBE-AI 10.2.1 or set X_CUBE_AI_ROOT to its pack directory: ${X_CUBE_AI_ROOT}")
endif()
include_directories("${X_CUBE_AI_DIR}/Inc")
list(APPEND ROBOT_LIBRARIES "${X_CUBE_AI_RUNTIME}")

file(GLOB_RECURSE ROBOT_SOURCES
        CONFIGURE_DEPENDS
        "${CMAKE_CURRENT_LIST_DIR}/*.c"
        "${CMAKE_SOURCE_DIR}/UserApp/components/chassis/${CHASSIS_TYPE}/*.c"
)

# Link the generated P1 network exactly once.
list(FILTER ROBOT_SOURCES EXCLUDE REGEX "/generated/")
list(APPEND SOURCES ${ROBOT_SOURCES}
     "${P1_NETWORK_DIR}/shu_p1_1127.c"
     "${P1_NETWORK_DIR}/shu_p1_1127_data.c"
     "${P1_NETWORK_DIR}/shu_p1_1127_data_params.c")
