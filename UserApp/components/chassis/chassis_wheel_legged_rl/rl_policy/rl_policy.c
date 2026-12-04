#include "rl_policy.h"

#include "general_def.h"
#include "shu_p1_1127.h"
#include "user_lib.h"
#include <math.h>
#include <stdint.h>
#include <string.h>

// P1 obs v4：缩放系数与导出策略的 policy_meta.yaml 一致。
static const PolicyScales p1_scales = {
    .command = {3.0f, 1.0f, 0.5f, 5.0f},
    .gyro = 0.5f, .gravity = 1.0f, .hip_position = 1.0f,
    .joint_velocity = 0.1f, .previous_action = 1.0f,
    .action = {0.5f, 0.5f, 10.0f, 0.5f, 0.5f, 10.0f},
};

float PolicyHipDeltaRad(float offset_rad, float encoder_rad)
{
    // 在 CAD 坐标下取主值，再减去 P1 的默认髋角。
    return remainderf(offset_rad - encoder_rad + DEFAULT_RAD, PI2) - DEFAULT_RAD;
}

static float ObsClip(float value, float lower, float upper)
{
    return fminf(fmaxf(value, lower), upper);
}

bool PolicyInit(PolicyInstance *policy)
{
    policy->ready = false;
    policy->type = POLICY_P1_LOCOMOTION;
    policy->scales = &p1_scales;
    policy->history_ready = false;
    memset(policy->state.action, 0, sizeof(policy->state.action));

    const ai_handle activation_map[] = {AI_HANDLE_PTR(policy->activations)};
    ai_error error = ai_shu_p1_1127_create_and_init(&policy->network, activation_map, NULL);
    if (error.type != AI_ERROR_NONE)
        return false;

    policy->inputs = ai_shu_p1_1127_inputs_get(policy->network, NULL);
    policy->outputs = ai_shu_p1_1127_outputs_get(policy->network, NULL);
    policy->ready = true;
    return true;
}

static void PolicyObsBuild(PolicyInstance *policy)
{
    const PolicyState *state = &policy->state;
    const PolicyScales *scale = policy->scales;
    float *base = policy->obs;
    for (unsigned int i = 0; i < 3; ++i)
        base[i] = ObsClip(state->command[i], -100.0f, 100.0f) * scale->command[i];
    base[3] = ObsClip(state->command[3], 0.0f, 1.0f) * scale->command[3];

    for (unsigned int i = 0; i < 3; ++i)
    {
        base[4 + i] = ObsClip(state->gyro_rad_s[i], -100.0f, 100.0f) * scale->gyro;

        base[7 + i] = ObsClip(state->gravity_b[i], -100.0f, 100.0f) * scale->gravity;
    }

    for (unsigned int i = 0; i < 4; ++i)
    {
        base[10 + i] = ObsClip(state->hip_delta_rad[i], -100.0f, 100.0f) * scale->hip_position;
    }

    for (unsigned int i = 0; i < 6; ++i)
    {
        base[14 + i] = ObsClip(state->velocity_rad_s[i], -200.0f, 200.0f) * scale->joint_velocity;

        /* 此时 action 保存的是上一策略拍的原始输出。 */
        base[20 + i] = ObsClip(state->action[i], -100.0f, 100.0f) * scale->previous_action;
    }
}

/*
 * base 是已经完成限幅和缩放的当前基础帧。
 * 每个策略周期调用一次，也就是每 10 ms 一次。
 */
static void PolicyObsUpdate(PolicyInstance *policy)
{
    const float *base = policy->obs;
    policy->obs[26] = 0.0f; // 当前使用 P1，跳高请求固定为零

    if (!policy->history_ready)
    {
        /* 第一拍没有过去的数据，用第一帧填满五个位置。 */
        for (unsigned int i = 0; i < 5; ++i)
        {
            memcpy(&policy->obs_history[i * 26], base, 26 * sizeof(float));
        }

        policy->history_ready = true;
        return;
    }

    /*
     * 丢掉最旧的一帧，后四帧往前移动。
     * 源地址和目标地址有重叠，因此使用 memmove。
     */
    memmove(&policy->obs_history[0], &policy->obs_history[26], 104 * sizeof(float));

    /* 最后一个位置写入当前帧。 */
    memcpy(&policy->obs_history[104], base, 26 * sizeof(float));
}

static bool RunP1Locomotion(PolicyInstance *policy)
{
    if (!policy->ready)
        return false;

    PolicyObsBuild(policy);
    PolicyObsUpdate(policy);

    /* 获取网络缓冲区的实际地址。 */
    ai_float *obs_buffer = AI_BUFFER_DATA(&policy->inputs[0], ai_float);

    ai_float *history_buffer = AI_BUFFER_DATA(&policy->inputs[1], ai_float);

    ai_float *action_buffer = AI_BUFFER_DATA(&policy->outputs[0], ai_float);

    /* 把这一拍的数据交给网络。 */
    memcpy(obs_buffer, policy->obs, AI_SHU_P1_1127_IN_1_SIZE_BYTES);
    memcpy(history_buffer, policy->obs_history, AI_SHU_P1_1127_IN_2_SIZE_BYTES);

    /* 真正执行神经网络，成功时返回处理的 batch 数 1。 */
    const uint32_t start_cycles = DWT->CYCCNT;
    ai_i32 batches = ai_shu_p1_1127_run(policy->network, policy->inputs, policy->outputs);
    const uint32_t elapsed_cycles = DWT->CYCCNT - start_cycles;
    if (batches == 1) {
        policy->inference_cycles = elapsed_cycles;
        ++policy->inference_seq;
    }

    if (batches != 1)
        return false;

    /* 检查六个结果，全部有效后再交给调用方。 */
    for (unsigned int i = 0; i < 6; ++i)
    {
        // Release 使用 -Ofast，直接检查 float32 指数，保留 NaN/Inf 判定。
        uint32_t bits;
        memcpy(&bits, &action_buffer[i], sizeof(bits));
        if ((bits & 0x7f800000u) == 0x7f800000u)
            return false;
    }

    memcpy(policy->state.action, action_buffer, sizeof(policy->state.action));
    return true;
}

static bool RunP2Spin(PolicyState *state)
{
    (void)state;
    return false;
}

static bool RunP3Jump(PolicyState *state)
{
    (void)state;
    return false;
}

bool PolicySelect(PolicyInstance *policy, PolicyType type)
{
    if (policy->type == type)
        return false;
    policy->type = type;
    policy->history_ready = false;
    memset(policy->state.action, 0, sizeof(policy->state.action));
    return true;
}

bool PolicyRun(PolicyInstance *policy, float motor_ref[6])
{
    bool success;
    switch (policy->type)
    {
        case POLICY_P1_LOCOMOTION: success = RunP1Locomotion(policy); break;
        case POLICY_P2_SPIN: success = RunP2Spin(&policy->state); break;
        case POLICY_P3_JUMP: success = RunP3Jump(&policy->state); break;
        default: return false;
    }
    if (!success)
        return false;

    // 每侧依次为前髋、后髋、轮。髋的 CAD 绝对目标范围已包含训练的 0.05 rad 边距。
    static const float lower_rad[2] = {-2.76f, -2.03f};
    static const float upper_rad[2] = {1.78f, 2.51f};
    for (unsigned first_axis = 0; first_axis < 6; first_axis += 3)
    {
        for (unsigned joint = 0; joint < 2; ++joint)
        {
            const unsigned axis = first_axis + joint;
            const float cad_target = DEFAULT_RAD + policy->state.action[axis] * policy->scales->action[axis];
            motor_ref[axis] = float_constrain(cad_target, lower_rad[joint], upper_rad[joint]) - DEFAULT_RAD;
        }
        const unsigned wheel_axis = first_axis + 2;
        motor_ref[wheel_axis] =
            float_constrain(policy->state.action[wheel_axis] * policy->scales->action[wheel_axis], -68.0f, 68.0f);
    }
    return true;
}
