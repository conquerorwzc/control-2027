/**
 ******************************************************************************
 * @file    grab_twin_stream.c
 * @brief   机械臂数字孪生遥测 (说明见 grab_twin_stream.h)
 ******************************************************************************
 */
#include "grab_twin_stream.h"

#if GRAB_TWIN_ENABLE

#include "cmsis_os.h"

static GrabInstance *twin_grab;               // 只读快照来源
float grab_twin_ch[GRAB_TWIN_CH_NUM];         // 非 static: 调试器 watch 惯例

void GrabTwinStreamInit(GrabInstance *grab)
{
    twin_grab = grab;
    GRAB_TWIN_UART.Init.BaudRate = GRAB_TWIN_BAUD; // CubeMX 默认 115200, 此处提频(同 sentry_gimbal)
    HAL_UART_Init(&GRAB_TWIN_UART);
    VOFAInit(&GRAB_TWIN_UART);
}

void GrabTwinStreamTick(void)
{
    static uint32_t last_tick;
    uint32_t now = osKernelSysTick();
    if ((uint32_t)(now - last_tick) < GRAB_TWIN_PERIOD_MS)
        return;
    last_tick = now; // 不补发积压帧

    // vofa 模块单一静态缓冲 DMA 发送: 忙则丢帧, 否则 memcpy 会覆盖在途数据
    if (GRAB_TWIN_UART.gState != HAL_UART_STATE_READY)
        return;

    uint8_t n = twin_grab->grab_param.motor_num;

    for (uint8_t i = 0; i < n; i++)
    {
        if (twin_grab->joint[i].motor == NULL)
        { // 未启用关节填 0, 解包布局不变
            grab_twin_ch[TWIN_Q0 + i] = grab_twin_ch[TWIN_W0 + i] = 0.0f;
            grab_twin_ch[TWIN_FF0 + i] = grab_twin_ch[TWIN_TAU0 + i] = 0.0f;
            continue;
        }

        Grab_Joint_s *j = &twin_grab->joint[i];
        float r = (j->reduction != 0.0f) ? j->reduction : 1.0f;
        grab_twin_ch[TWIN_Q0 + i] = j->q;
        grab_twin_ch[TWIN_W0 + i] = j->motor->measure.velocity / r;
        grab_twin_ch[TWIN_FF0 + i] = j->grav_ff;
        grab_twin_ch[TWIN_TAU0 + i] = j->motor->motor_controller.final_output;
    }
    grab_twin_ch[TWIN_MODE] = (float)twin_grab->grab_ctrl_cmd.grab_mode;
    VOFAJustFloatSend(grab_twin_ch, GRAB_TWIN_CH_NUM);
}

#else

void GrabTwinStreamInit(GrabInstance *grab) { (void)grab; }
void GrabTwinStreamTick(void) {}

#endif
