/**
 ******************************************************************************
 * @file    custom_controller_twin_stream.c
 * @brief   主臂数字孪生遥测 (说明见 custom_controller_twin_stream.h)
 ******************************************************************************
 */
#include "custom_controller_twin_stream.h"

#if CC_TWIN_ENABLE

#include "cmsis_os.h"

static CustomControllerInstance *twin_master;      // 只读快照来源
float cc_twin_ch[CC_TWIN_CH_NUM];  // 非 static: 调试器 watch 惯例

void CustomControllerTwinStreamInit(CustomControllerInstance *cc)
{
    twin_master = cc;
    CC_TWIN_UART.Init.BaudRate = CC_TWIN_BAUD;  // CubeMX 默认 115200, 此处提频
    HAL_UART_Init(&CC_TWIN_UART);
    VOFAInit(&CC_TWIN_UART);
}

void CustomControllerTwinStreamTick(void)
{
    static uint32_t last_tick;
    uint32_t now = osKernelSysTick();
    if ((uint32_t)(now - last_tick) < CC_TWIN_PERIOD_MS)
        return;
    last_tick = now;  // 不补发积压帧

    // vofa 模块单一静态缓冲 DMA 发送: 忙则丢帧, 否则覆盖在途数据
    if (CC_TWIN_UART.gState != HAL_UART_STATE_READY)
        return;

    for (uint8_t i = 0; i < twin_master->motor_num; i++)
    {
        CustomController_Joint_s *j = &twin_master->joint[i];
        cc_twin_ch[TWIN_Q0 + i] = j->q;
        cc_twin_ch[TWIN_W0 + i] = j->omega;
        cc_twin_ch[TWIN_FF0 + i] = j->grav_ff;
        cc_twin_ch[TWIN_TAU0 + i] = j->tau_motor;
    }
    cc_twin_ch[TWIN_MODE] = (float)twin_master->cmd.mode;
    VOFAJustFloatSend(cc_twin_ch, CC_TWIN_CH_NUM);
}

#else

void CustomControllerTwinStreamInit(CustomControllerInstance *cc) { (void)cc; }
void CustomControllerTwinStreamTick(void) {}

#endif
