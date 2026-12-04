#include "rl_vofa.h"
#include "bsp_dwt.h"
#include "usart.h"
#include "vofa.h"

bool RlVofaInit(void)
{
    huart7.Init.BaudRate = 921600;
    if (HAL_UART_Init(&huart7) != HAL_OK)
        return false;
    VOFAInit(&huart7);
    return true;
}

void RlVofaSend(const ChassisInstance *c, uint32_t control_us)
{
    static uint16_t seq;
    const uint16_t tick = seq++;
    if (huart7.gState != HAL_UART_STATE_READY)
        return; // Do not overwrite the module's active DMA frame.

    const uint32_t us = (uint32_t)DWT_GetTimeline_us();
    const PolicyState *s = &c->policy.state;
    // 0..7: tick, timestamp high/low, whole control time (us), mode, vx, wz, height.
    float f[26] = {tick, us >> 16, us & 0xffffu, control_us, c->chassis_ctrl_cmd.chassis_mode,
                   s->command[0], s->command[2], s->command[3]};
    for (unsigned i = 0; i < 6; ++i) {
        f[8+i] = c->chassis_ctrl_cmd.motor_ref[i];
        // Same units as reference: hip angle relative to default (rad), wheel speed (rad/s).
        f[14+i] = i%3 == 2 ? s->velocity_rad_s[i] : s->hip_delta_rad[2*(i/3) + i%3];
    }
    for (unsigned i = 0; i < 3; ++i) {
        f[20+i] = s->gyro_rad_s[i];
        f[23+i] = s->gravity_b[i];
    }
    VOFAJustFloatSend(f, 26);
}
