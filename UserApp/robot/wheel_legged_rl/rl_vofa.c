#include "rl_vofa.h"
#include "vofa.h"
#include "usart.h"
#include "cmsis_os.h"
#include <string.h>

static bool ready;
static float policy[8]; // sequence, mode, sampled gyro_y, L/R wheel targets, vx/wz/height commands
void RlVofaInit(void)
{
    huart7.Init.BaudRate = 921600;
    if (HAL_UART_Init(&huart7) != HAL_OK) return;
    VOFAInit(&huart7);
    ready = true;
}
void RlVofaPolicy(const ChassisInstance *c)
{
    static uint16_t seq;
    const PolicyState *s = &c->policy.state;
    const float snapshot[] = {++seq, c->chassis_ctrl_cmd.chassis_mode, s->gyro_rad_s[1],
        c->chassis_ctrl_cmd.motor_ref[2], c->chassis_ctrl_cmd.motor_ref[5],
        s->command[0], s->command[2], s->command[3]};
    taskENTER_CRITICAL();
    memcpy(policy, snapshot, sizeof(policy));
    taskEXIT_CRITICAL();
}
void RlVofaOff(void)
{
    policy[1] = CHASSIS_POWER_OFF; // other policy fields then refer to the last active tick
}
void RlVofaImu(const INS_t *imu, uint32_t sample_us)
{
    static uint16_t seq;
    if (!ready) return;
    const uint16_t n = seq++;
    if (huart7.gState != HAL_UART_STATE_READY) return;
    // INS task is the only UART7 producer and has higher priority than RobotTask.
    float f[21] = {n, sample_us >> 16, sample_us & 65535u};
    memcpy(f+3, imu->Gyro, sizeof(imu->Gyro));
    memcpy(f+6, imu->Accel, sizeof(imu->Accel));
    memcpy(f+9, imu->q, sizeof(imu->q));
    memcpy(f+13, policy, sizeof(policy));
    VOFAJustFloatSend(f, 21);
}
