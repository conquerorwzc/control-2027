#ifndef BSP_INIT_h
#define BSP_INIT_h

#include "bsp_dwt.h"
#include "bsp_log.h"
#include "bsp_usb.h"

#if defined(USE_CUBE_AI) && defined(STM32H723xx)
#include "stm32h7xx_hal.h"
#endif

/**
 * @brief bsp层初始化统一入口,这里仅初始化必须的bsp组件,其他组件的初始化在各自的模块中进行
 *        需在实时系统启动前调用,目前由RobotoInit()调用
 *
 * @note 其他实例型的外设如CAN和串口会在注册实例的时候自动初始化,不注册不初始化
 */
//
void BSPInit() {
#if defined(USE_CUBE_AI) && defined(STM32H723xx)
  // CubeAI 的 CRC 时钟须在网络初始化之前开启，由 BSP 统一管理硬件。
  __HAL_RCC_CRC_CLK_ENABLE();
#endif
#ifdef STM32F407xx
  DWT_Init(168);
#elifdef STM32H7
  DWT_Init(480);
#endif
  BSPLogInit();
}

#endif  // !BSP_INIT_h
