#include "bench_friction.h"

#include <math.h>
#include <string.h>

#include "daemon.h"
#include "user_lib.h"

// 台架暂定保护阈值。角速度使用电机轴 °/s，电流使用 C620 指令单位。
static const uint32_t kSwitchConfirmMs = 120u;  // 超过一次 DBUS 在线保持时间
static const uint32_t kFeedbackTimeoutMs = 20u;
static const uint32_t kControlTimeoutMs = 20u;
static const uint32_t kLowSpeedTimeoutMs = 200u;
static const float kStoppedSpeed = 300.0f;
static const float kMaxSpeedRatio = 1.10f;
static const float kMinSpeedRatio = 0.10f;
static const uint8_t kMaxTemperatureC = 80u;

typedef enum {
    FRICTION_NEEDS_RESET,
    FRICTION_READY,
    FRICTION_RC_LOST,
    FRICTION_CONTROL_TIMEOUT,
    FRICTION_FEEDBACK_LOST,
    FRICTION_OVERSPEED,
    FRICTION_REVERSED,
    FRICTION_LOW_SPEED,
    FRICTION_OVERHEAT,
    FRICTION_INVALID_OUTPUT,
} FrictionStatus;

typedef struct {
    uint32_t last_feed;
    uint32_t last_feedback_ms;
    uint32_t last_motion_ms;
} WheelMonitor;

static ShootInstance *unit;
static const Shoot_Param_s *params;
static DaemonInstance *watchdog;
static WheelMonitor wheels[FRICTION_NUM];
static FrictionStatus friction_status;
static uint32_t last_control_ms;
static uint32_t switch_since_ms;
static LauncherStage last_stage;
static volatile uint8_t watchdog_expired;

static void StopMotors(void) {
    for (int i = 0; i < FRICTION_NUM; ++i) {
        DJIMotorStop(unit->friction_motor[i]);
        DJIMotorSetRef(unit->friction_motor[i], 0.0f);
    }
    DJIMotorStop(unit->loader_motor);
    DJIMotorSetRef(unit->loader_motor, 0.0f);
}

// 在独立的守护任务执行。控制任务卡住时，电机发送任务仍能看到 MOTOR_STOP。
static void ControlTimeout(void *owner) {
    (void)owner;
    watchdog_expired = 1;
    StopMotors();
}

void BenchFrictionInit(ShootInstance *instance, const Shoot_Param_s *param) {
    unit = instance;
    params = param;
    StopMotors();
    Daemon_Init_Config_s config = {.callback = ControlTimeout, .reload_count = kControlTimeoutMs / 10u};
    watchdog = DaemonRegister(&config);
    last_control_ms = HAL_GetTick();
}

// Release 使用 -Ofast，直接检查指数域，不能依赖 isfinite。
static uint8_t FiniteValue(float value) {
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return (bits & 0x7f800000u) != 0x7f800000u;
}

static FrictionStatus CheckWheels(uint32_t now, uint8_t *stopped) {
    *stopped = 1;
    for (int i = 0; i < FRICTION_NUM; ++i) {
        DJIMotorInstance *motor = unit->friction_motor[i];
        WheelMonitor *wheel = &wheels[i];
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        const uint32_t feed = motor->feed_cnt;
        const uint8_t complete = motor->motor_can_instance->rx_len == 8u;
        const uint8_t online = DaemonIsOnline(motor->daemon);
        const float speed = motor->measure.speed_aps;
        const uint8_t temperature = motor->measure.temperature;
        __set_PRIMASK(primask);

        // 注册时 daemon 已有非零计数，不能用它代替第一帧。feed_cnt 只在收到反馈时刷新。
        if (feed != wheel->last_feed) {
            wheel->last_feed = feed;
            wheel->last_feedback_ms = now;
        }
        if (!complete || !online || !FiniteValue(speed) ||
            (uint32_t)(now - wheel->last_feedback_ms) >= kFeedbackTimeoutMs) {
            return FRICTION_FEEDBACK_LOST;
        }
        if (temperature >= kMaxTemperatureC) return FRICTION_OVERHEAT;

        const float target = params->friction_speed * params->friction_coefficients[i];
        const float magnitude = fabsf(speed);
        if (magnitude > params->friction_speed_max || magnitude > fabsf(target) * kMaxSpeedRatio) {
            return FRICTION_OVERSPEED;
        }
        if (magnitude > kStoppedSpeed) {
            *stopped = 0;
            if (speed * target < 0.0f) return FRICTION_REVERSED;
        }
        // 正常加速有宽限期。即使 CAN 持续到帧，也不能一直对零速或堵转电机施加电流。
        if (unit->shoot_ctrl_cmd.friction_mode != FRICTION_ON || magnitude >= fabsf(target) * kMinSpeedRatio) {
            wheel->last_motion_ms = now;
        } else if ((uint32_t)(now - wheel->last_motion_ms) >= kLowSpeedTimeoutMs) {
            return FRICTION_LOW_SPEED;
        }
    }
    return FRICTION_READY;
}

static void LockFriction(FrictionStatus reason) {
    friction_status = reason;
    last_stage = LAUNCHER_OFF;
    StopMotors();
}

uint8_t BenchFrictionReady(const LauncherControl *control) {
    const uint32_t now = HAL_GetTick();
    uint8_t stopped;
    FrictionStatus status = CheckWheels(now, &stopped);
    if (!control->input_online) status = FRICTION_RC_LOST;
    else if (control->stage == LAUNCHER_OFF || control->stage == LAUNCHER_HOLD) status = FRICTION_NEEDS_RESET;
    if (!watchdog || watchdog_expired || (uint32_t)(now - last_control_ms) >= kControlTimeoutMs) {
        watchdog_expired = 0;
        status = FRICTION_CONTROL_TIMEOUT;
    }
    if (status != FRICTION_READY) {
        LockFriction(status);
        return 0;
    }

    // 左上选中本板。右中回中且三轮停稳后可复位，右上另行确认启动。
    const bool resetting = control->stage == LAUNCHER_GIMBAL;
    if (control->stage != last_stage || (resetting && (!stopped || !control->centered))) {
        last_stage = control->stage;
        switch_since_ms = now;
    }
    // 重复读取同一个下行包不能完成确认。
    const bool confirmed = (int32_t)(control->last_frame_ms - switch_since_ms) >= (int32_t)kSwitchConfirmMs;
    if (resetting && confirmed && control->centered && stopped) friction_status = FRICTION_READY;
    return control->stage == LAUNCHER_PREPARE && confirmed && friction_status == FRICTION_READY;
}

// 只有完整执行完一个控制周期才刷新看门狗，防止前馈或中途超时留下非零指令。
uint8_t BenchFrictionFinish(void) {
    const uint32_t now = HAL_GetTick();
    DaemonReload(watchdog);
    if (watchdog_expired || (uint32_t)(now - last_control_ms) >= kControlTimeoutMs) {
        LockFriction(FRICTION_CONTROL_TIMEOUT);
    }
    last_control_ms = now;
    if (friction_status != FRICTION_READY) {
        StopMotors();
        return 0;
    }
    for (int i = 0; i < FRICTION_NUM; ++i) {
        DJIMotorInstance *motor = unit->friction_motor[i];
        const float output = motor->motor_controller.final_output;
        if (!FiniteValue(output)) {
            LockFriction(FRICTION_INVALID_OUTPUT);
            return 0;
        }
        if (unit->shoot_ctrl_cmd.friction_mode != FRICTION_ON) {
            DJIMotorStop(motor);
            DJIMotorSetRef(motor, 0.0f);
        } else {
            DJIMotorSetRef(motor, float_constrain(output, -kC620CurrentLimit, kC620CurrentLimit));
        }
    }
    return 1;
}
