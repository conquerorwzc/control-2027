#include "dmmotor.h"

#include <float.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "bsp_dwt.h"
#include "cmsis_os.h"
#include "user_lib.h"

enum {
    kMitFrameSize = 8,
    kMotorTaskPeriodMs = 1,
    kEnableRetryIntervalMs = 100,
    kMotorTaskStackWords = 128,  // CAN 邮箱满时，RTT 日志也使用电机任务栈。
};

static const float kCanTxTimeoutMs = 1.0f;
static const float kEnableStartupDelayS = 0.1f;
static const float kZeroPositionDelayS = 0.3f;

typedef struct {
    DMMotorInstance* motor;
    DMMotor_MIT_Limits_s limits;
    volatile uint32_t feedback_count;
    uint32_t startup_feedback_count;
    volatile uint8_t task_started;
    uint8_t startup_enable_queued;
} DMMotorRuntime;

static uint8_t motor_count;
static DMMotorRuntime dm_motor_runtime[DM_MOTOR_CNT];
static osThreadId dm_task_handle[DM_MOTOR_CNT];

typedef struct {
    Motor_Type_e type;
    DMMotor_MIT_Limits_s default_limits;
} DMMotorProfile;

// 单位依次为 rad、rad/s、N·m。新增预设采用达妙 motor-sdk 的 USB2CAN 量程。
// 新型号若无可核对的 MIT 量程，初始化时必须显式传入驱动器寄存器值。
static const DMMotorProfile kMotorProfiles[] = {
    // 项目已有型号及量程。
    {J4310, {DM_P_MAX_J4310, DM_V_MAX_J4310, DM_T_MAX_J4310}},
    {H6215, {DM_P_MAX_H6215, DM_V_MAX_H6215, DM_T_MAX_H6215}},
    {J8009P, {DM_P_MAX_J8009P, DM_V_MAX_J8009P, DM_T_MAX_J8009P}},
    {J4340, {DM_P_MAX_J4340, DM_V_MAX_J4340, DM_T_MAX_J4340}},
    {J4310M, {12.5f, 30.0f, 20.0f}},
    {J6216P, {12.566f, 40.0f, 70.0f}},
    {J6248P, {12.566f, 20.0f, 120.0f}},

    {J3507, {12.566f, 50.0f, 5.0f}},
    {J4310_48V, {12.5f, 50.0f, 10.0f}},
    {J4340_48V, {12.5f, 10.0f, 28.0f}},
    {J6006, {12.5f, 45.0f, 20.0f}},
    {J8006, {12.5f, 45.0f, 40.0f}},
    {J8009, {12.5f, 45.0f, 54.0f}},
    {J10010L, {12.5f, 25.0f, 200.0f}},
    {J10010, {12.5f, 20.0f, 200.0f}},
    {H3510, {12.5f, 280.0f, 1.0f}},
    {G6220, {12.5f, 45.0f, 10.0f}},
    {JH11, {12.5f, 10.0f, 12.0f}},
    {S3519, {12.5f, 2000.0f, 2.0f}},  // 官方 USB2CANFD Python 例程。

    // 这些型号使用每台设备实际读取的 PMAX、VMAX、TMAX。
    {J4310P, {0}},
    {J4340P, {0}},
    {J6216L, {0}},
    {J8520P, {0}},
    {J10422P, {0}},
    {JH14, {0}},
    {JH17, {0}},
    {JH20, {0}},
    {H55, {0}},
    {H65, {0}},
    {G8518, {0}},
    {D5730, {0}},
    {S2325, {0}},
};

static DMMotorRuntime* DMMotorFindRuntime(const DMMotorInstance* motor) {
    for (size_t i = 0; i < motor_count; i++) {
        if (dm_motor_runtime[i].motor == motor) return &dm_motor_runtime[i];
    }
    return NULL;
}

static const DMMotorProfile* DMMotorFindProfile(Motor_Type_e type) {
    for (size_t i = 0; i < sizeof(kMotorProfiles) / sizeof(kMotorProfiles[0]); i++) {
        if (kMotorProfiles[i].type == type) {
            return &kMotorProfiles[i];
        }
    }
    return NULL;
}

static bool DMMotorLimitsAreValid(const DMMotor_MIT_Limits_s* limits) {
    // 为 16 位映射的 (x - offset) * 65535 保留浮点范围。
    const float kMaxLimit = FLT_MAX / 131072.0f;
    return limits->position_max > 0.0f && limits->position_max <= kMaxLimit && limits->velocity_max > 0.0f &&
           limits->velocity_max <= kMaxLimit && limits->torque_max > 0.0f && limits->torque_max <= kMaxLimit;
}

static uint16_t DMMotorEncodeUnsigned(float value, float min, float max, uint8_t bits) {
    const float span = max - min;
    const float raw_max = (float)((1 << bits) - 1);
    return (uint16_t)((value - min) * raw_max / span);
}

static float DMMotorDecodeUnsigned(uint16_t raw, float min, float max, uint8_t bits) {
    const float span = max - min;
    const float raw_max = (float)((1 << bits) - 1);
    return (float)raw * span / raw_max + min;
}

static uint8_t DMMotorSendMode(DMMotor_Mode_e cmd, DMMotorInstance* motor) {
    CANInstance* can = motor->motor_can_instance;
    // 模式命令的前 7 字节为 0xFF，最后一字节为命令码。
    memset(can->tx_buff, 0xFF, kMitFrameSize - 1);
    can->tx_buff[kMitFrameSize - 1] = (uint8_t)cmd;
    return CANTransmit(can, kCanTxTimeoutMs);
}

static void DMMotorDecode(CANInstance* motor_can) {
    if (motor_can->rx_len != kMitFrameSize) return;

    const uint8_t* frame = motor_can->rx_buff;
    DMMotorInstance* motor = (DMMotorInstance*)motor_can->id;
    DMMotorRuntime* runtime = DMMotorFindRuntime(motor);
    if (!runtime) return;

    DM_Motor_Measure_s* measure = &motor->measure;
    const DMMotor_MIT_Limits_s* limits = &runtime->limits;
    motor->dt = DWT_GetDeltaT(&motor->feed_cnt);

    const uint16_t position_raw = (uint16_t)((frame[1] << 8) | frame[2]);
    const uint16_t velocity_raw = (uint16_t)((frame[3] << 4) | (frame[4] >> 4));
    const uint16_t torque_raw = (uint16_t)(((frame[4] & 0x0f) << 8) | frame[5]);
    measure->last_position = measure->position;
    measure->position = DMMotorDecodeUnsigned(position_raw, -limits->position_max, limits->position_max, 16);
    measure->velocity = DMMotorDecodeUnsigned(velocity_raw, -limits->velocity_max, limits->velocity_max, 12);
    measure->torque = DMMotorDecodeUnsigned(torque_raw, -limits->torque_max, limits->torque_max, 12);
    measure->id = frame[0] & 0x0F;  // 低4位是电机ID

    measure->T_Mos = (float)frame[6];
    measure->T_Rotor = (float)frame[7];

    if (motor->motor_settings.feedback_reverse_flag == FEEDBACK_DIRECTION_REVERSE) {
        measure->position = -measure->position;
        measure->velocity = -measure->velocity;
        measure->torque = -measure->torque;
    }
    // 相邻采样运动小于半个映射跨度时，可用 PMAX 识别回绕。
    const float position_delta = measure->position - measure->last_position;
    if (position_delta > limits->position_max) {
        measure->total_round--;
    } else if (position_delta < -limits->position_max) {
        measure->total_round++;
    }
    measure->total_angle = measure->total_round * (2.0f * limits->position_max) + measure->position;

    const DMMotor_State_e state = (DMMotor_State_e)(frame[0] >> 4);
    measure->state = state;
    runtime->feedback_count++;
    // 主动失能时，状态 0 的反馈也能维持在线。
    if (state != DM_STATE_DISABLED || motor->stop_flag == MOTOR_STOP) {
        DaemonReload(motor->daemon);
    }
}

static DMMotorInstance* DMMotorInitInternal(Motor_Init_Config_s* config, const DMMotor_MIT_Limits_s* limits,
                                           Motor_Working_Type_e initial_state) {
    if (!config || motor_count >= DM_MOTOR_CNT) return NULL;
    const DMMotorProfile* profile = DMMotorFindProfile(config->motor_type);
    if (!profile) return NULL;
    if (!limits) {
        limits = &profile->default_limits;
    }
    if (!DMMotorLimitsAreValid(limits)) return NULL;

    DMMotorInstance* motor = calloc(1, sizeof(DMMotorInstance));
    if (!motor) return NULL;
    motor->motor_type = config->motor_type;
    motor->motor_settings = config->controller_setting_init_config;

    PIDInit(&motor->motor_controller.current_PID, &config->controller_param_init_config.current_PID);
    PIDInit(&motor->motor_controller.speed_PID, &config->controller_param_init_config.speed_PID);
    PIDInit(&motor->motor_controller.angle_PID, &config->controller_param_init_config.angle_PID);
    motor->motor_controller.other_angle_feedback_ptr = config->controller_param_init_config.other_angle_feedback_ptr;
    motor->motor_controller.other_speed_feedback_ptr = config->controller_param_init_config.other_speed_feedback_ptr;

    // 电机任务处理守护超时，避免回调与控制帧竞争同一发送缓冲区。
    Daemon_Init_Config_s daemon_config = {
        .owner_id = motor,
        .reload_count = 10,
    };
    motor->daemon = DaemonRegister(&daemon_config);
    if (!motor->daemon) {
        free(motor);
        return NULL;
    }

    // CAN 一旦注册就可能收到回调，先准备实例对应的量程。
    DMMotorRuntime* runtime = &dm_motor_runtime[motor_count];
    *runtime = (DMMotorRuntime){.motor = motor, .limits = *limits};
    motor_count++;
    config->can_init_config.can_module_callback = DMMotorDecode;
    config->can_init_config.id = motor;
    motor->motor_can_instance = CANRegister(&config->can_init_config);

    if (initial_state == MOTOR_STOP) {
        DMMotorStop(motor);
    } else {
        DMMotorEnable(motor);
        runtime->startup_feedback_count = runtime->feedback_count;
        runtime->startup_enable_queued = DMMotorSendMode(DM_CMD_MOTOR_MODE, motor);
        DWT_Delay(kEnableStartupDelayS);  // 每台电机忙等 100 ms。
    }
    return motor;
}

DMMotorInstance* DMMotorInit(Motor_Init_Config_s* config) { return DMMotorInitWithLimits(config, NULL); }

DMMotorInstance* DMMotorInitWithLimits(Motor_Init_Config_s* config, const DMMotor_MIT_Limits_s* limits) {
    return DMMotorInitInternal(config, limits, MOTOR_ENALBED);
}

DMMotorInstance* DMMotorInitStopped(Motor_Init_Config_s* config, const DMMotor_MIT_Limits_s* limits) {
    return DMMotorInitInternal(config, limits, MOTOR_STOP);
}

void DMMotorSetRef(DMMotorInstance* motor, float ref) { motor->motor_controller.final_output = ref; }

void DMMotorEnable(DMMotorInstance* motor) { motor->stop_flag = MOTOR_ENALBED; }

void DMMotorStop(DMMotorInstance* motor) {
    motor->stop_flag = MOTOR_STOP;
    // 初始化期间电机任务尚未启动，立即解除初始化时的使能。
    DMMotorRuntime* runtime = DMMotorFindRuntime(motor);
    if (runtime && !runtime->task_started) {
        runtime->startup_enable_queued = 0;
        DMMotorSendMode(DM_CMD_RESET_MODE, motor);
    }
}

void DMMotorCaliEncoder(DMMotorInstance* motor) {
    DMMotorSendMode(DM_CMD_ZERO_POSITION, motor);
    DWT_Delay(kZeroPositionDelayS);
}

void DMMotorOuterLoop(DMMotorInstance* motor, Closeloop_Type_e type) { motor->motor_settings.outer_loop_type = type; }

void DMMotorSetPIDRef(DMMotorInstance* motor, float ref) {
    Motor_Controller_s* controller = &motor->motor_controller;
    const Motor_Control_Setting_s* settings = &motor->motor_settings;
    const DM_Motor_Measure_s* measure = &motor->measure;

    controller->pid_ref = ref;
    float pid_ref = ref;

    // 使用电机角度反馈时取多圈角度，避免在单圈边界跳变。
    if ((settings->close_loop_type & ANGLE_LOOP) && settings->outer_loop_type == ANGLE_LOOP) {
        const float angle =
            settings->angle_feedback_source == OTHER_FEED ? *controller->other_angle_feedback_ptr : measure->total_angle;
        pid_ref = PIDCalculate(&controller->angle_PID, angle, pid_ref);
    }

    if ((settings->close_loop_type & SPEED_LOOP) && (settings->outer_loop_type & (ANGLE_LOOP | SPEED_LOOP))) {
        if (settings->feedforward_flag & SPEED_FEEDFORWARD) {
            pid_ref += *controller->speed_feedforward_ptr;
        }
        const float velocity =
            settings->speed_feedback_source == OTHER_FEED ? *controller->other_speed_feedback_ptr : measure->velocity;
        pid_ref = PIDCalculate(&controller->speed_PID, velocity, pid_ref);
    }

    if (settings->feedforward_flag & CURRENT_FEEDFORWARD) {
        pid_ref += *controller->current_feedforward_ptr;
    }
    if (settings->close_loop_type & CURRENT_LOOP) {
        pid_ref = PIDCalculate(&controller->current_PID, measure->torque, pid_ref);
    }

    controller->final_output = pid_ref;
}

static void DMMotorPackMitFrame(const DM_Motor_Send_s* command, uint8_t frame[kMitFrameSize]) {
    frame[0] = (uint8_t)(command->position_des >> 8);
    frame[1] = (uint8_t)(command->position_des);
    frame[2] = (uint8_t)(command->velocity_des >> 4);
    frame[3] = (uint8_t)(((command->velocity_des & 0xF) << 4) | (command->Kp >> 8));
    frame[4] = (uint8_t)(command->Kp);
    frame[5] = (uint8_t)(command->Kd >> 4);
    frame[6] = (uint8_t)(((command->Kd & 0xF) << 4) | (command->torque_des >> 8));
    frame[7] = (uint8_t)(command->torque_des);
}

__attribute__((noreturn)) void DMMotorTask(void const* argument) {
    DMMotorInstance* motor = (DMMotorInstance*)argument;
    DMMotorRuntime* runtime = DMMotorFindRuntime(motor);
    const DMMotor_MIT_Limits_s* limits = NULL;
    if (runtime) {
        limits = &runtime->limits;
    } else {
        const DMMotorProfile* profile = DMMotorFindProfile(motor->motor_type);
        if (profile && profile->default_limits.position_max > 0.0f) {
            limits = &profile->default_limits;
        }
    }
    // MIT 纯力矩控制，位置和速度使用对称量程的零点，Kp 和 Kd 为 0。
    DM_Motor_Send_s command = {.position_des = UINT16_MAX / 2U, .velocity_des = 0x7ffU};
    const uint32_t retry_interval_ticks = osKernelSysTickFrequency * kEnableRetryIntervalMs / 1000U;
    if (runtime) runtime->task_started = 1;
    bool enable_pending = runtime && !runtime->startup_enable_queued;
    uint32_t feedback_at_enable = runtime ? runtime->startup_feedback_count : 0;
    uint32_t last_enable_attempt_tick = osKernelSysTick();

    while (1) {
        if (!limits) {
            osDelay(kMotorTaskPeriodMs);
            continue;
        }
        if (motor->stop_flag == MOTOR_STOP) {
            // 保持失能并继续请求反馈，CAN 邮箱忙时下个周期重试。
            DMMotorSendMode(DM_CMD_RESET_MODE, motor);
            enable_pending = true;
            osDelay(kMotorTaskPeriodMs);
            continue;
        }

        const uint32_t now = osKernelSysTick();
        const uint32_t feedback_count = runtime ? runtime->feedback_count : 0;
        const DMMotor_State_e state = motor->measure.state;
        const bool feedback_timed_out = !DaemonIsOnline(motor->daemon);
        const bool drive_disabled = state == DM_STATE_DISABLED || state == DM_STATE_COMM_LOST;
        if (enable_pending ||
            (now - last_enable_attempt_tick >= retry_interval_ticks && (feedback_timed_out || drive_disabled))) {
            if (DMMotorSendMode(DM_CMD_MOTOR_MODE, motor)) {
                enable_pending = false;
                feedback_at_enable = feedback_count;
            }
            last_enable_attempt_tick = now;
            osDelay(kMotorTaskPeriodMs);
            continue;
        }

        // 使能尝试后至少收到一帧新反馈，才允许使用目标力矩。
        const bool waiting_for_feedback = runtime != NULL && feedback_count == feedback_at_enable;
        float torque_ref = 0.0f;
        if (state == DM_STATE_ENABLED && !feedback_timed_out && !waiting_for_feedback) {
            torque_ref = motor->motor_controller.final_output;
            if (motor->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE) {
                torque_ref = -torque_ref;
            }
            LIMIT_MIN_MAX(torque_ref, -limits->torque_max, limits->torque_max);
        }
        command.torque_des = DMMotorEncodeUnsigned(torque_ref, -limits->torque_max, limits->torque_max, 12);

        DMMotorPackMitFrame(&command, motor->motor_can_instance->tx_buff);
        CANTransmit(motor->motor_can_instance, kCanTxTimeoutMs);
        osDelay(kMotorTaskPeriodMs);
    }
}

void DMMotorTaskInit(void) {
    if (!motor_count) return;
    osThreadDef(dm_motor, DMMotorTask, osPriorityNormal, 0, kMotorTaskStackWords);
    for (size_t i = 0; i < motor_count; i++) {
        dm_task_handle[i] = osThreadCreate(osThread(dm_motor), dm_motor_runtime[i].motor);
    }
}
