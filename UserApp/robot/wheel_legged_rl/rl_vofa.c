#include "rl_vofa.h"
#include "vofa.h"
#include "usart.h"
#include "cmsis_os.h"
#include <string.h>

#include "queue.h"

// Single-slot, by-value mailbox. A late logger drops samples, never stalls INS.
typedef struct {
    uint32_t us;
    uint16_t seq;
    float gyro[3], accel[3], q[4], page[12];
} VofaSample;
static QueueHandle_t mailbox;
static float policy[3][12]; // published together; each page begins with the same policy tick
static void VofaTask(void const *arg)
{
    (void)arg;
    huart7.Init.BaudRate = 921600;
    if (HAL_UART_Init(&huart7) != HAL_OK) {
        vTaskDelete(NULL);
        return;
    }
    VOFAInit(&huart7);
    VofaSample v;
    for (;;) {
        if (xQueueReceive(mailbox, &v, portMAX_DELAY) != pdPASS) continue;
        if (huart7.gState != HAL_UART_STATE_READY) continue;
        float f[21] = {v.seq, v.us >> 16, v.us & 65535u};
        memcpy(f+3, v.gyro, sizeof(v.gyro));
        memcpy(f+6, v.accel, sizeof(v.accel));
        memcpy(f+9, v.page, sizeof(v.page));
        if (v.seq % 3u == 2) {
            memcpy(f+16, v.q, sizeof(v.q));
            f[20] = 6602;
        }
        VOFAJustFloatSend(f, 21);
    }
}

void RlVofaInit(void)
{
    mailbox = xQueueCreate(1, sizeof(VofaSample));
    if (!mailbox) return;
    osThreadDef(rlvofa, VofaTask, osPriorityLow, 0, 512);
    if (!osThreadCreate(osThread(rlvofa), NULL)) {
        QueueHandle_t unused = mailbox;
        mailbox = NULL;
        vQueueDelete(unused);
    }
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
    const uint16_t n = seq++;
    if ((n & 1u) || !mailbox) return;
    VofaSample v = {.seq = n, .us = sample_us};
    memcpy(v.gyro, imu->Gyro, sizeof(v.gyro));
    memcpy(v.accel, imu->Accel, sizeof(v.accel));
    memcpy(v.q, imu->q, sizeof(v.q));
    memcpy(v.page, policy[n % 3u], sizeof(v.page));
    xQueueOverwrite(mailbox, &v);
}
