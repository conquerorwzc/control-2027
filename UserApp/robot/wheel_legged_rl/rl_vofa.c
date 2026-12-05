#include "rl_vofa.h"
#include "vofa.h"
#include "usart.h"
#include "cmsis_os.h"
#include <string.h>

static bool ready;
static float policy[3][12]; // published together; each page begins with the same policy tick
void RlVofaInit(void)
{
    huart7.Init.BaudRate = 921600;
    if (HAL_UART_Init(&huart7) != HAL_OK) return;
    VOFAInit(&huart7);
    ready = true;
}
void RlVofaPolicy(const ChassisInstance *c, uint32_t read_us)
{
    static uint16_t seq;
    const PolicyState *s = &c->policy.state;
    const float *ref = c->chassis_ctrl_cmd.motor_ref;
    const float n = ++seq;
    float pages[3][12] = {
        {n, c->chassis_ctrl_cmd.chassis_mode, read_us >> 16, read_us & 65535u, s->gyro_rad_s[1],
         ref[2], ref[5], s->velocity_rad_s[2], s->velocity_rad_s[5], s->command[3], s->command[0], s->command[2]},
        {n, ref[0], ref[1], ref[3], ref[4], s->hip_delta_rad[0], s->hip_delta_rad[1],
         s->hip_delta_rad[2], s->hip_delta_rad[3], s->gravity_b[0], s->gravity_b[1], s->gravity_b[2]},
        {n, c->leg[0].joint_motor[0]->measure.torque, c->leg[0].joint_motor[1]->measure.torque,
         c->leg[1].joint_motor[0]->measure.torque, c->leg[1].joint_motor[1]->measure.torque,
         c->leg[0].wheel_motor->measure.real_current, c->leg[1].wheel_motor->measure.real_current}
    };
    taskENTER_CRITICAL();
    memcpy(policy, pages, sizeof(policy));
    taskEXIT_CRITICAL();
}
void RlVofaOff(void)
{
    policy[0][1] = CHASSIS_POWER_OFF;
}
void RlVofaImu(const INS_t *imu, uint32_t sample_us)
{
    static uint16_t seq;
    if (!ready) return;
    const uint16_t n = seq++;
    if (n & 1u) return; // Export only even INS samples (~500 Hz).
    if (huart7.gState != HAL_UART_STATE_READY) return;
    const unsigned page = n % 3u;
    float f[21] = {n, sample_us >> 16, sample_us & 65535u};
    memcpy(f+3, imu->Gyro, sizeof(imu->Gyro));
    memcpy(f+6, imu->Accel, sizeof(imu->Accel));
    memcpy(f+9, policy[page], sizeof(policy[page]));
    if (page == 2) {
        memcpy(f+16, imu->q, sizeof(imu->q));
        f[20] = 6602; // format signature
    }
    VOFAJustFloatSend(f, 21);
}
