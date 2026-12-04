#include "rl_vofa.h"
#include "usart.h"
#include "vofa.h"

enum { CHANNELS = 27 };
_Static_assert(sizeof(float) == 4 && CHANNELS <= VOFA_MAX_CHANNELS, "JustFloat frame does not fit");
static bool ready;

void RlVofaInit(unsigned baud)
{
    huart7.Init.BaudRate = baud;
    if (HAL_UART_Init(&huart7) != HAL_OK || !huart7.hdmatx)
        return;
    VOFAInit(&huart7);
    ready = true;
}

static float FeedbackAge(uint32_t stamp)
{
    // A feed_cnt is the CYCCNT sample taken inside the receive callback, not a frame count.
    if (!stamp)
        return -1.0f;
    return (float)(uint32_t)(DWT->CYCCNT - stamp) / (float)(SystemCoreClock / 1000000u);
}

void RlVofaTick(const ChassisInstance *c, uint32_t start_us, uint32_t done_us)
{
    static uint16_t seq;
    static unsigned page;
    const unsigned n = seq++;
    if (!ready || huart7.gState != HAL_UART_STATE_READY)
        return; // never wait, and never overwrite the module's in-flight DMA buffer
    const PolicyState *s = &c->policy.state;
    float f[CHANNELS] = {0};
    f[0] = n;
    f[1] = done_us >> 16;
    f[2] = done_us & 0xffffu;
    f[3] = page;
    f[4] = (unsigned)c->chassis_ctrl_cmd.chassis_mode;
    f[5] = done_us - start_us;
    if (page == 0)
    {
        for (unsigned i = 0; i < 6; ++i)
        {
            f[6+i] = c->chassis_ctrl_cmd.motor_ref[i];
            f[12+i] = i%3 == 2 ? s->velocity_rad_s[i] : s->hip_delta_rad[2*(i/3)+i%3];
        }
        for (unsigned i = 0; i < 3; ++i)
        {
            f[18+i] = s->gyro_rad_s[i];
            f[21+i] = s->gravity_b[i];
        }
        f[24] = s->command[0]; f[25] = s->command[2]; f[26] = s->command[3];
    }
    else if (page == 1)
    {
        for (unsigned i = 0; i < 6; ++i)
        {
            f[6+i] = s->action[i]; f[12+i] = s->velocity_rad_s[i];
        }
        for (unsigned i = 0; i < 2; ++i)
        {
            const LegInstance *leg = &c->leg[i];
            for (unsigned j = 0; j < 2; ++j)
                f[18+3*i+j] = leg->joint_motor[j]->measure.torque;
            f[20+3*i] = leg->wheel_motor->measure.real_current;
            f[24+i] = leg->leg_length_m;
        }
        f[26] = c->leg[0].geometry_valid + 2u*c->leg[1].geometry_valid;
    }
    else
    {
        for (unsigned i = 0; i < 2; ++i)
        {
            const LegInstance *leg = &c->leg[i];
            for (unsigned j = 0; j < 2; ++j)
            {
                const DMMotorInstance *m = leg->joint_motor[j];
                f[6+3*i+j] = FeedbackAge(m->feed_cnt);
                f[12+3*i+j] = m->dt * 1e6f;
                f[18+3*i+j] = m->motor_controller.final_output;
            }
            f[8+3*i] = FeedbackAge(leg->wheel_motor->feed_cnt);
            f[14+3*i] = leg->wheel_motor->dt * 1e6f;
            f[20+3*i] = leg->wheel_motor->motor_controller.final_output;
        }
        f[24] = c->policy.inference_seq;
        f[25] = (float)c->policy.inference_cycles / (float)(SystemCoreClock / 1000000u);
#ifdef RL_CACHEABLE_D1
        f[26] = 3; // cacheable D1, explicit UART DMA maintenance
#else
        f[26] = 2; // A/B baseline: D1 non-cacheable
#endif
    }
    VOFAJustFloatSend(f, CHANNELS);
    page = (page + 1u) % 3u;
}
