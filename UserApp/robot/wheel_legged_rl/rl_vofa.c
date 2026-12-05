#include "rl_vofa.h"
#include "bsp_dwt.h"
#include "cmsis_os.h"
#include "queue.h"
#include "usart.h"
#include "vofa.h"

enum { STALE_US = 10000, CHANNELS = 27 };
_Static_assert(CHANNELS <= VOFA_MAX_CHANNELS, "JustFloat limit");
static QueueHandle_t mailbox;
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
    if (HAL_UART_Init(&huart7) != HAL_OK) { vTaskDelete(NULL); return; }
    VOFAInit(&huart7);
    float f[CHANNELS];
    for (;;) {
        if (xQueueReceive(mailbox, f, portMAX_DELAY) != pdPASS) continue;
        if (huart7.gState == HAL_UART_STATE_READY) VOFAJustFloatSend(f, CHANNELS);
    }
}
void RlVofaInit(void)
{
    mailbox = xQueueCreate(1, CHANNELS*sizeof(float));
    if (!mailbox) return;
    osThreadDef(rlvofa, VofaTask, osPriorityLow, 0, 512);
    if (!osThreadCreate(osThread(rlvofa), NULL)) {
        vQueueDelete(mailbox);
        mailbox = NULL;
    }
}
void RlVofaTick(const ChassisInstance *c)
{
    static uint16_t seq;
    if (!mailbox) return;
    const uint16_t n=seq++;
    const unsigned page=n%4;
    float f[CHANNELS]={0};
    taskENTER_CRITICAL();
    const uint32_t now=(uint32_t)DWT_GetTimeline_us();
    f[0]=n; f[1]=now>>16; f[2]=now&65535u; f[3]=page;
    f[4]=c->chassis_ctrl_cmd.chassis_mode; f[5]=trip; f[26]=6606;
    for (unsigned i=0;i<4;++i) {
        const DMMotorInstance *m=c->leg[i/2].joint_motor[i%2];
        // High-priority fields in every frame, including after a trip.
        f[6+i]=m->diag_rx_count ? (float)age_us(m,now) : -1;
        f[10+i]=m->measure.state;
        if (page==0) {
            f[14+i]=m->measure.total_angle; f[18+i]=m->measure.torque;
            f[22+i]=c->chassis_ctrl_cmd.motor_ref[i+i/2];
        } else if (page==1) {
            f[14+i]=m->diag_tx_ok; f[18+i]=m->diag_tx_fail;
            f[22+i]=m->diag_wire_torque; // last HAL-accepted torque field, unsigned 12-bit
        } else if (page==2) {
            f[14+i]=m->diag_rx_count & 65535u;
            f[18+i]=m->diag_fault_state; f[22+i]=m->diag_mode_attempts;
        } else {
            f[14+i]=diag_can1_fifo[0][i]; f[18+i]=diag_can1_fifo[1][i];
            f[22+i]=m->diag_rx_count & 65535u; // same snapshot as FIFO counters
        }
    }
    taskEXIT_CRITICAL();
    xQueueOverwrite(mailbox,f);
}
