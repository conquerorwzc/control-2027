#include "rl_vofa.h"
#include "bsp_dwt.h"
#include "vofa.h"
#include "usart.h"
#include "cmsis_os.h"
#include <string.h>

#include "queue.h"

// Single-slot, by-value mailbox. A late logger drops samples, never stalls INS.
typedef struct {
    uint32_t us;
    uint16_t seq;
    uint16_t trip;
    float gyro[3], accel[3], q[4], page[12];
} VofaSample;
static QueueHandle_t mailbox;
static float policy[3][12]; // published together; each page begins with the same policy tick
enum { STALE_US = 10000 };
static unsigned trip; // bits 0..3 missing/stale, 4..7 state !=1 or unexpected feedback ID
static unsigned age_us(const DMMotorInstance *m, uint32_t now)
{
    return m->diag_rx_count ? now - m->diag_rx_us : UINT32_MAX;
}

bool RlVofaGuard(const ChassisInstance *c)
{
    if (!trip && c->chassis_ctrl_cmd.chassis_mode != CHASSIS_POWER_OFF) {
        taskENTER_CRITICAL();
        const uint32_t now = (uint32_t)DWT_GetTimeline_us();
        for (unsigned i=0; i<4; ++i) {
            const DMMotorInstance *m = c->leg[i/2].joint_motor[i%2];
            if (age_us(m, now) >= STALE_US) trip |= 1u << i;
            if (m->measure.state != 1 || m->measure.id != i+1) trip |= 16u << i;
        }
        taskEXIT_CRITICAL();
    }
    return trip != 0; // no automatic re-enable
}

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
        float f[23] = {v.seq, v.us >> 16, v.us & 65535u};
        memcpy(f+3, v.gyro, sizeof(v.gyro));
        memcpy(f+6, v.accel, sizeof(v.accel));
        memcpy(f+9, v.page, sizeof(v.page));
        if (v.seq % 3u == 2) {
            memcpy(f+16, v.q, sizeof(v.q));
            f[20] = 6602; // retained legacy page tag
        }
        f[21] = v.trip;
        f[22] = 6612;
        VOFAJustFloatSend(f, 23);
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
    VofaSample v = {.seq = n, .us = sample_us, .trip = (uint16_t)trip};
    memcpy(v.gyro, imu->Gyro, sizeof(v.gyro));
    memcpy(v.accel, imu->Accel, sizeof(v.accel));
    memcpy(v.q, imu->q, sizeof(v.q));
    memcpy(v.page, policy[n % 3u], sizeof(v.page));
    xQueueOverwrite(mailbox, &v);
}
