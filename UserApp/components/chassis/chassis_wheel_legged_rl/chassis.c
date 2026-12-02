#include "chassis.h"
#include "general_def.h"
#include "ins_task.h"
#include "kinematics.h"
#include "shu_p1_1127.h"
#include "shu_p1_1127_data.h"
#include "user_lib.h"
#include <math.h>
#include <stdbool.h>
#include <string.h>

static ChassisInstance *chassis;
static const Chassis_Init_Config_s *chassis_config;

static PolicyState state;
static bool policy_ready = false;
static ai_handle network = AI_HANDLE_NULL;
static ai_buffer *inputs;
static ai_buffer *outputs;
/* 当前观测：26 项基础帧 + 1 项跳高请求。 */
static float obs[27];
/* 五帧基础观测，按旧 → 新排列。 */
static float obs_history[130];
static float base[26];
static bool history_ready = false;

AI_ALIGNED(4)
static ai_u8 activations[AI_SHU_P1_1127_DATA_ACTIVATIONS_SIZE];

static float ObsClip(float value, float lower, float upper)
{
    return fminf(fmaxf(value, lower), upper);
}

static void LegInit(LegInstance *leg, Leg_Init_Config_s *config, const Leg_Param_s *param)
{
    leg->leg_param = param;
    for (unsigned joint = 0; joint < JOINT_COUNT; ++joint)
    {
        Motor_Init_Config_s *motor_config = &config->joint_motor_config[joint];
        motor_config->controller_param_init_config.other_angle_feedback_ptr = &leg->joint_angle_rad[joint];
        leg->joint_motor[joint] = DMMotorInit(motor_config);
        DMMotorStop(leg->joint_motor[joint]);
    }
    leg->wheel_motor = DJIMotorInit(&config->wheel_motor_config);
    DJIMotorStop(leg->wheel_motor);
}

ChassisInstance *ChassisInit(Chassis_Init_Config_s *config)
{
    chassis = zmalloc(sizeof(*chassis));
    chassis_config = config;
    for (unsigned side = 0; side < LEG_COUNT; ++side)
        LegInit(&chassis->leg[side], &config->leg_init_config[side], &config->leg_param);

    chassis->imu = INS_Init(&config->imu_config);
    history_ready = false;
    memset(state.action, 0, sizeof(state.action));
    const ai_handle activation_map[] = {AI_HANDLE_PTR(activations)};

    ai_error error = ai_shu_p1_1127_create_and_init(&network, activation_map, NULL);
    // 创建成功后，函数把网络句柄写进 network// 网络计算使用的 RAM 地址 // 使用生成文件里的内置权重
    if (error.type != AI_ERROR_NONE)
    {
        LOGERROR("CubeAI initialization failed");
        return chassis;
    }

    inputs = ai_shu_p1_1127_inputs_get(network, NULL);
    outputs = ai_shu_p1_1127_outputs_get(network, NULL);
    policy_ready = true;
    return chassis;
}

static void ChassisUpdate(void)
{
    for (unsigned side = 0; side < LEG_COUNT; ++side)
    {
        LegInstance *leg = &chassis->leg[side];
        const float *zero_rad = chassis_config->leg_init_config[side].joint_zero_rad;
        for (unsigned joint = 0; joint < JOINT_COUNT; ++joint)
            leg->joint_angle_rad[joint] = leg->joint_motor[joint]->measure.total_angle - zero_rad[joint];
        UpdateLegKinematic(leg);
    }
}

static void ChassisActuate(void)
{
    const Chassis_Ctrl_Cmd_s *cmd = &chassis->chassis_ctrl_cmd;
    for (unsigned side = 0; side < LEG_COUNT; ++side)
    {
        LegInstance *leg = &chassis->leg[side];
        for (unsigned joint = 0; joint < JOINT_COUNT; ++joint)
        {
            DMMotorInstance *motor = leg->joint_motor[joint];
            if (cmd->actuators_enabled)
            {
                const float angle_rad = leg->joint_angle_rad[joint];
                const float error_rad = remainderf(cmd->joint_target_rad[side][joint] - angle_rad, 2.0f * PI);
                DMMotorSetPIDRef(motor, angle_rad + error_rad);
                DMMotorEnable(motor);
            }
            else
                DMMotorStop(motor);
        }

        if (cmd->actuators_enabled)
        {
            const float motor_target_deg_s =
                cmd->wheel_target_rad_s[side] * leg->leg_param->wheel_reduction_ratio * RAD_2_DEGREE;
            DJIMotorSetPIDRef(leg->wheel_motor, motor_target_deg_s);
            DJIMotorEnable(leg->wheel_motor);
        }
        else
            DJIMotorStop(leg->wheel_motor);
    }
}

/*
 * base 是已经完成限幅和缩放的当前基础帧。
 * 每个策略周期调用一次，也就是每 10 ms 一次。
 */
static void PolicyObsUpdate(const float base[26])
{
    memcpy(obs, base, 26 * sizeof(float));
    obs[26] = 0.0f; // 当前使用 P1，跳高请求固定为零

    if (!history_ready)
    {
        /* 第一拍没有过去的数据，用第一帧填满五个位置。 */
        for (unsigned int i = 0; i < 5; ++i)
        {
            memcpy(&obs_history[i * 26], base, 26 * sizeof(float));
        }

        history_ready = true;
        return;
    }

    /*
     * 丢掉最旧的一帧，后四帧往前移动。
     * 源地址和目标地址有重叠，因此使用 memmove。
     */
    memmove(&obs_history[0], &obs_history[26], 104 * sizeof(float));

    /* 最后一个位置写入当前帧。 */
    memcpy(&obs_history[104], base, 26 * sizeof(float));
}
/* 输入为已经组帧、缩放完成的数据，输出为六维原始动作。 */
static bool PolicyRun(const float obs[27], const float history[130], PolicyState *state)
{
    if (!policy_ready)
        return false;

    /* 获取网络缓冲区的实际地址。 */
    ai_float *obs_buffer = AI_BUFFER_DATA(&inputs[0], ai_float);

    ai_float *history_buffer = AI_BUFFER_DATA(&inputs[1], ai_float);

    ai_float *action_buffer = AI_BUFFER_DATA(&outputs[0], ai_float);

    /* 把这一拍的数据交给网络。 */
    memcpy(obs_buffer, obs, AI_SHU_P1_1127_IN_1_SIZE_BYTES);
    memcpy(history_buffer, history, AI_SHU_P1_1127_IN_2_SIZE_BYTES);

    /* 真正执行神经网络，成功时返回处理的 batch 数 1。 */
    ai_i32 batches = ai_shu_p1_1127_run(network, inputs, outputs);

    if (batches != 1)
    {
        policy_ready = false;
        return false;
    }

    /* 检查六个结果，全部有效后再交给调用方。 */
    for (unsigned int i = 0; i < 6; ++i)
    {
        if (!isfinite(action_buffer[i]))
        {
            policy_ready = false;
            return false;
        }
    }

    memcpy(state->action, action_buffer, sizeof(state->action));
    return true;
}

static void PolicyObsBuild(const PolicyState *state)
{
    base[0] = ObsClip(state->command[0], -100.0f, 100.0f) * 3.0f;
    base[1] = ObsClip(state->command[1], -100.0f, 100.0f);
    base[2] = ObsClip(state->command[2], -100.0f, 100.0f) * 0.5f;
    base[3] = ObsClip(state->command[3], 0.0f, 1.0f) * 5.0f;

    for (unsigned int i = 0; i < 3; ++i)
    {
        base[4 + i] = ObsClip(state->gyro_rad_s[i], -100.0f, 100.0f) * 0.5f;

        base[7 + i] = ObsClip(state->gravity_b[i], -100.0f, 100.0f);
    }

    for (unsigned int i = 0; i < 4; ++i)
    {
        base[10 + i] = ObsClip(state->hip_delta_rad[i], -100.0f, 100.0f);
    }

    for (unsigned int i = 0; i < 6; ++i)
    {
        base[14 + i] = ObsClip(state->velocity_rad_s[i], -200.0f, 200.0f) * 0.1f;

        /* 此时 action 保存的是上一策略拍的原始输出。 */
        base[20 + i] = ObsClip(state->action[i], -100.0f, 100.0f);
    }
}
void ChassisTask(void)
{
    ChassisUpdate();
    ChassisActuate();
    const float gravity_n[3] = {0.0f, 0.0f, -1.0f};

    /*
     * TODO：通过实际转动核对 xyz 轴和正方向。
     * 安装修正在 INS 配置中统一完成，此处不再重复旋转。
     */
    memcpy(state.gyro_rad_s, chassis->imu->Gyro, sizeof(state.gyro_rad_s));

    /* 单位重力来自姿态，不使用归一化加速度计代替。 */
    EarthFrameToBodyFrame(gravity_n, state.gravity_b, chassis->imu->q);

    /* TODO：接入最终运动指令和站高，填写 state.command。 */
    /* TODO：接入四髋反馈，完成方向/零点转换并减训练默认角。 */
    /* TODO：接入六轴关节端速度，轮速完成减速比和方向换算。 */

    PolicyObsBuild(&state);
    PolicyObsUpdate(base);
    /* TODO：接入执行端时，用 PolicyRun 的返回值处理推理失败。 */
    (void)PolicyRun(obs, obs_history, &state);
    /* TODO：此函数按 100 Hz 调度，首次调用前 INS 应已完成更新。 */
}
