# =============================================================================
#  FeiBiao control board V1.2  (STM32F405RGT6, LQFP64, HSE 8MHz)
# -----------------------------------------------------------------------------
#  HAL / FreeRTOS / SEGGER RTT / USB Device middleware are reused from ../stm32-f4
#  so adding a board does not duplicate 9MB of HAL sources.
# =============================================================================

set(STM32_F4_SHARED "${CMAKE_CURRENT_LIST_DIR}/../stm32-f4")

# board specific settings, arch/fpu/instruction
set(MCU_FLAGS -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16)
set(LINKER_SCRIPT "${CMAKE_CURRENT_LIST_DIR}/STM32F407IGHX_FLASH.ld")
set(DSP_NAME "libCMSISDSP.a")
link_directories(${STM32_F4_SHARED}/Middlewares/ST/ARM/DSP/Lib)

set(ASM_SOURCES
        ${CMAKE_CURRENT_LIST_DIR}/Startup/startup_stm32f407ighx.s
        ${STM32_F4_SHARED}/Middlewares/Third_Party/SEGGER/RTT/SEGGER_RTT_ASM_ARMv7M.s
)

# F405 shares the F407 register headers; keep STM32F407xx so existing
# #ifdef STM32F407xx branches in Modules/ keep compiling unchanged.
#
# Board capability switches consumed by shared code:
#   BOARD_IMU_ICM42688 IMU is an ICM-42688-P on SPI2 (icm42688 driver, no heater)
#   BOARD_NO_BUZZER    no buzzer on this board, and TIM4 is used by the servos
add_definitions(
        -DUSE_HAL_DRIVER
        -DSTM32F407xx
        -DARM_MATH_CM4
        -D__FPU_PRESENT=1U
        -DBOARD_NO_BUZZER
        -DBOARD_IMU_ICM42688
)

include_directories(
        ${STM32_F4_SHARED}/Drivers/STM32F4xx_HAL_Driver/Inc
        ${STM32_F4_SHARED}/Drivers/STM32F4xx_HAL_Driver/Inc/Legacy
        ${STM32_F4_SHARED}/Drivers/CMSIS/Device/ST/STM32F4xx/Include
        ${STM32_F4_SHARED}/Drivers/CMSIS/Include
        ${STM32_F4_SHARED}/Middlewares/Third_Party/FreeRTOS/Source/include
        ${STM32_F4_SHARED}/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS
        ${STM32_F4_SHARED}/Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F
        ${STM32_F4_SHARED}/Middlewares/Third_Party/SEGGER/RTT
        ${STM32_F4_SHARED}/Middlewares/Third_Party/SEGGER/Config
        ${STM32_F4_SHARED}/Middlewares/ST/STM32_USB_Device_Library/Core/Inc
        ${STM32_F4_SHARED}/Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc
        ${STM32_F4_SHARED}/Middlewares/ST/ARM/DSP/Inc
)

# shared sources: the root CMakeLists only globs Hardware/${MCU_TYPE}, so the
# reused HAL / RTOS / RTT / USB files have to be appended here.
file(GLOB STM32_F4_SHARED_SOURCES
        ${STM32_F4_SHARED}/Drivers/STM32F4xx_HAL_Driver/Src/*.c
        ${STM32_F4_SHARED}/Middlewares/Third_Party/FreeRTOS/Source/*.c
        ${STM32_F4_SHARED}/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS/cmsis_os.c
        ${STM32_F4_SHARED}/Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F/port.c
        ${STM32_F4_SHARED}/Middlewares/Third_Party/FreeRTOS/Source/portable/MemMang/heap_4.c
        ${STM32_F4_SHARED}/Middlewares/Third_Party/SEGGER/RTT/SEGGER_RTT.c
        ${STM32_F4_SHARED}/Middlewares/Third_Party/SEGGER/RTT/SEGGER_RTT_printf.c
        ${STM32_F4_SHARED}/Middlewares/ST/STM32_USB_Device_Library/Core/Src/*.c
        ${STM32_F4_SHARED}/Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Src/*.c
)
list(APPEND SOURCES ${STM32_F4_SHARED_SOURCES})