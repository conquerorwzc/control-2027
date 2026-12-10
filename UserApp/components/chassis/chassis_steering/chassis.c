/**
 * @file    chassis.c
 * @brief   四舵轮底盘：运动学解算、舵角控制、功率限制、超电管理与内部状态记录
 * @author  YZC / SRM-Control 2026
 * @copyright Copyright (c) SHU SRM 2026 all rights reserved
 */
#include "chassis.h"

#include <math.h>

#include "arm_math.h"
#include "bsp_dwt.h"
#include "bsp_log.h"
#include "referee.h"
#include "user_lib.h"

/* ============================== 常量 ============================== */

/* 指令死区、短弧换向阈值、舵角优先门控角度。 */
#define STEERING_CMD_DEADBAND 0.5f
#define STEERING_FLIP_ENTER_ANGLE 100.0f
#define STEERING_FLIP_EXIT_ANGLE 80.0f
#define STEERING_NO_ATTENUATION_ANGLE 8.0f
/* 云台跟随启停死区。 */
#define FOLLOW_START_DEADBAND 5.0f
#define FOLLOW_STOP_DEADBAND 2.0f
/* DJI 电流指令值 <-> 物理电流(A)。 */
#define WHEEL_CURRENT_OUT_PER_AMP (16384.0f / 20.0f)
/* 旧协议超电状态机的电压阈值(V)与各模式功率(W)。 */
#define SUPERCAP_SAFE_POWER 35U
#define SUPERCAP_ACTIVE_POWER 150U
#define SUPERCAP_FULL_VOLTAGE 18.0f
#define SUPERCAP_CHARGE_VOLTAGE 14.0f
#define SUPERCAP_FORCE_CHARGE_VOLTAGE 13.5f
#define SUPERCAP_SAFETY_VOLTAGE 13.0f
/* 无超电且裁判系统无有效功率时的兜底值；为 0 会把四轮电流削到 0。 */
#define CHASSIS_DEFAULT_NO_REFEREE_POWER 80U
#define CHASSIS_DEFAULT_NO_REFEREE_BUFFER 50U
/* 状态日志周期(ms)。 */
#define CHASSIS_LOG_PERIOD_MS 1000U

/** @brief 底盘坐标系下的二维速度/位置矢量。 */
typedef struct {
    float x;
    float y;
} WheelVector_s;

/* ==========================================================================
 * 坐标系：+x 向右、+y 前进、+wz 顺时针（俯视）。
 * 轮组位置：LF(-1,+1)  RF(+1,+1)  LB(-1,-1)  RB(+1,-1)。
 * 刚体约束 v_i = v + wz×r_i，wz×r_i = wz·(r_iy,-r_ix)；纯平移四轮同向，
 * 自转时轮速沿位置矢量切向。整体反向只改 kSteerCwSign。
 * 舵角 st 从 +y（正前方）量起，+90° 指向 +x；零偏必须按正前方标定。
 * @attention 改 kSteerPos/kSteerCwSign/atan2 参数顺序后重跑运动学测试
 *            tests/chassis_steering_kinematics.c。
 * ========================================================================== */

/* +wz = 顺时针时旋转分量取 +1；若实测自转方向相反，只改这一个常量。 */
#define kSteerCwSign (+1.0f)
static const WheelVector_s kSteerPos[WHEEL_COUNT] = {
    [LF] = {.x = -1.0f, .y = +1.0f}, // 左前
    [LB] = {.x = -1.0f, .y = -1.0f}, // 左后
    [RB] = {.x = +1.0f, .y = -1.0f}, // 右后
    [RF] = {.x = +1.0f, .y = +1.0f}, // 右前
};

/* ============================== 模块状态 ============================== */

/* 初始化后保持不变的共享对象。 */
static referee_info_t *referee_data;
static ChassisInstance *chassis;
static Chassis_Ctrl_Cmd_s *chassis_ctrl_cmd;
static Power_Param_3508_s wheel_power_param;
static PIDInstance follow_pid;

/* 每个控制周期更新的运动状态。 */
static float chassis_vx, chassis_vy; // 转换到当前底盘坐标系的平移速度
static float wheel_speed_ref[WHEEL_COUNT];
static float rudder_angle_ref[WHEEL_COUNT];
 int8_t wheel_direction[WHEEL_COUNT] = {1, 1, 1, 1};
static float omega_x[WHEEL_COUNT];
static float omega_y[WHEEL_COUNT];
static uint8_t follow_enabled;
/* 跟随正面选择：只在切入 FOLLOW 的那一拍判一次，两选一（0° 或 180°）。
 * 小陀螺行驶期间保持不变，避免车头来回翻面。 */
static float follow_face_deg;
static Chassis_Mode_e last_chassis_mode = CHASSIS_POWER_OFF;

uint16_t chassis_power_limit = CHASSIS_DEFAULT_NO_REFEREE_POWER; // 当前生效功率上限(W)
static uint16_t chassis_set_power_limit = CHASSIS_DEFAULT_NO_REFEREE_POWER; // 配置的兜底值
static uint8_t rudder_ref_seeded; // 舵角参考是否已用实测角播种

/* 调试/观测变量保留全局，避免被优化掉，便于 watch。 */
float FK_Vx;
float FK_Vy;
float FK_Wz;

/* 功率观测：本周期四轮估算功率与实际施加的公共电流缩放系数。 */
float wheel_power_est[WHEEL_COUNT];
static  float total_wheel_power_est;
float power_current_scale = 1.0f;

/* ============================== 基础工具 ============================== */

/** @brief 将角度归一化到 [-180, 180]，单位：度。 */
static float NormalizeAngle180(float angle) {
    angle = fmodf(angle, 360.0f);
    if (angle > 180.0f) {
        angle -= 360.0f;
    } else if (angle < -180.0f) {
        angle += 360.0f;
    }
    return angle;
}

/** @brief 计算某轮的自转速度分量 wz × r_i。 */
static WheelVector_s WheelRotation(uint8_t index, float wz) {
    const WheelVector_s rotation = {
        .x = kSteerCwSign * wz * kSteerPos[index].y,
        .y = -kSteerCwSign * wz * kSteerPos[index].x,
    };
    return rotation;
}

/** @brief 目标舵角取短弧：需转 90° 以上时反转轮向，回到 80° 内再恢复。
 *  @param direction 轮向状态，1 = 正转，-1 = 反转，函数内可能更新 */
static float AngleToOptimalAngle(float target_angle, float current_angle, int8_t *direction) {
    float diff = NormalizeAngle180(target_angle - current_angle);
    if (*direction > 0) {
        if (diff > STEERING_FLIP_ENTER_ANGLE) {
            *direction = -1;
            diff -= 180.0f;
        } else if (diff < -STEERING_FLIP_ENTER_ANGLE) {
            *direction = -1;
            diff += 180.0f;
        }
    } else if (fabsf(diff) < STEERING_FLIP_EXIT_ANGLE) {
        *direction = 1;
    } else {
        diff += (diff >= 0.0f) ? -180.0f : 180.0f;
    }
    return current_angle + diff;
}

/* ============================== 使能与播种 ============================== */

/** @brief 判断四个舵机零偏是否都已标定（须在 ChassisInit() 之后调用）。 */
static uint8_t IsRudderCalibrated(void) {
    for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
        if (chassis->rudder_offset[i] == 0U) {
            return 0U;
        }
    }
    return 1U;
}

/** @brief 分别控制四个轮电机和四个舵电机的使能。 */
static void EnableChassisMotors(uint8_t enable_wheels, uint8_t enable_rudders) {
    for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
        if (enable_wheels) {
            DJIMotorEnable(chassis->wheel_motor[i]);
        } else {
            DJIMotorStop(chassis->wheel_motor[i]);
        }
        if (enable_rudders) {
            DJIMotorEnable(chassis->rudder_motor[i]);
        } else {
            DJIMotorStop(chassis->rudder_motor[i]);
        }
    }
}

/** @brief 检查四舵标定与反馈，守护计数的启动宽限期也必须收到首帧。 */
static uint8_t RuddersReady(void) {
    if (!IsRudderCalibrated()) {
        return 0U;
    }
    for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
        const DJIMotorInstance *rudder = chassis->rudder_motor[i];
        if (!rudder->has_feedback || !DaemonIsOnline(rudder->daemon)) {
            return 0U;
        }
    }
    return 1U;
}

/** @brief 将原始编码器零偏转换到电机 total_angle 的反馈方向。 */
static float RudderZeroAngle(uint8_t index) {
    const float zero_angle = (float)chassis->rudder_offset[index] * ECD_ANGLE_COEF_DJI;
    return chassis->rudder_motor[index]->motor_settings.feedback_reverse_flag == FEEDBACK_DIRECTION_REVERSE
               ? -zero_angle
               : zero_angle;
}

/**
 * @brief 用舵机实测角为舵角参考播种，并复位短弧翻转方向。
 *
 * 参考初值为 0，直接使能会让四个 GM6020 一起朝 0° 冲；这里在第一次有效
 * 反馈时把参考设成实测角，即“原地保持不动”。
 */
static void SeedRudderReference(void) {
    if (rudder_ref_seeded) {
        return;
    }
    for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
        rudder_angle_ref[i] = chassis->rudder_motor[i]->measure.total_angle;
        wheel_direction[i] = 1;
    }
    rudder_ref_seeded = 1U;
}

/* ============================== 功率模型 ============================== */

/* 新赛季舵电机不纳入底盘功率管理，停用旧的 GM6020 功率观测。 */
#if 0
#define RUDDER_CURRENT_OUT_PER_AMP (16384.0f / 3.0f)

float initial_rudder_total_power;
float initial_rudder_give_power[WHEEL_COUNT];

/** @brief GM6020 舵电机拟合功率估计(W)，电流(A)、角速度(rad/s)。 */
static float EstimateRudderPower(float current_amp, float omega_rad_per_sec) {
    return 0.8130f * current_amp * omega_rad_per_sec -
           0.0005f * omega_rad_per_sec * omega_rad_per_sec +
           6.0021f * current_amp * current_amp + 1.3715f;
}

static void ObserveRudderPower(void) {
    initial_rudder_total_power = 0.0f;
    for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
        DJIMotorInstance *rudder = chassis->rudder_motor[i];
        const float current_amp = (float)rudder->measure.real_current / RUDDER_CURRENT_OUT_PER_AMP;
        const float omega = rudder->measure.speed_aps * DEGREE_2_RAD;

        initial_rudder_give_power[i] = EstimateRudderPower(current_amp, omega);
        if (initial_rudder_give_power[i] > 0.0f) {
            initial_rudder_total_power += initial_rudder_give_power[i];
        }
    }
}
#endif

/** @brief 3508 轮电机拟合功率估计(W)，电流为指令值、转速为度/秒。 */
static float EstimateWheelPower(float current_output, float speed_aps) {
    const float current_amp = current_output / WHEEL_CURRENT_OUT_PER_AMP;
    const float omega = speed_aps * DEGREE_2_RAD;
    return wheel_power_param.k0 + wheel_power_param.k1 * current_amp +
           wheel_power_param.k2 * omega + wheel_power_param.k3 * current_amp * omega +
           wheel_power_param.k4 * current_amp * current_amp +
           wheel_power_param.k5 * omega * omega;
}

/** @brief 反解公共电流缩放系数 s：总功率 A·s²+B·s+C = available_power，
 *  公共 s 保持四轮电流/扭矩比例，返回值限制在 [0,1]。 */
static float SolveCurrentScale(const float speed_aps[WHEEL_COUNT],
                               const float current_output[WHEEL_COUNT], float available_power) {
    float coefficient_a = 0.0f, coefficient_b = 0.0f, coefficient_c = 0.0f;
    for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
        const float current_amp = current_output[i] / WHEEL_CURRENT_OUT_PER_AMP;
        const float omega = speed_aps[i] * DEGREE_2_RAD;
        // 与总功率统计保持一致：负功率不参与方程，避免抵消正功率项。
        if (EstimateWheelPower(current_output[i], speed_aps[i]) <= 0.0f) {
            continue;
        }
        coefficient_a += wheel_power_param.k4 * current_amp * current_amp;
        coefficient_b += wheel_power_param.k1 * current_amp +
                         wheel_power_param.k3 * current_amp * omega;
        coefficient_c += wheel_power_param.k0 + wheel_power_param.k2 * omega +
                         wheel_power_param.k5 * omega * omega;
    }

    // 电流缩到 0 仍超预算时，削减电流已无济于事。
    if (coefficient_c >= available_power) {
        return 0.0f;
    }

    const float equation_c = coefficient_c - available_power;

    if (fabsf(coefficient_a) < 1.0e-6f) {
        if (coefficient_b <= 1.0e-6f) {
            return 1.0f;
        }
        return fmaxf(0.0f, fminf(1.0f, -equation_c / coefficient_b));
    }

    const float discriminant = coefficient_b * coefficient_b - 4.0f * coefficient_a * equation_c;
    if (discriminant <= 0.0f) {
        return 0.0f;
    }

    // 取较大根：不超功率时能给出的最大电流比例。
    const float current_scale =
        (-coefficient_b + sqrtf(discriminant)) / (2.0f * coefficient_a);
    return fmaxf(0.0f, fminf(1.0f, current_scale));
}

/** @brief 估算轮电机总功率，超限时用公共系数缩放四轮电流，保持四轮扭矩比例。 */
static void ApplyPowerLimit(void) {
    float wheel_power[WHEEL_COUNT], wheel_current[WHEEL_COUNT], wheel_speed[WHEEL_COUNT];
    float total_wheel_power = 0.0f;
    float applied_scale = 1.0f;

    for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
        DJIMotorInstance *wheel = chassis->wheel_motor[i];
        wheel_speed[i] = wheel->measure.speed_aps;
        wheel_current[i] = wheel->motor_controller.final_output;
        wheel_power[i] = EstimateWheelPower(wheel_current[i], wheel_speed[i]);

        if (wheel_power[i] > 0.0f) {
            total_wheel_power += wheel_power[i];
        }
    }
    const float available_power = (float)chassis_power_limit;
    if (total_wheel_power > available_power && total_wheel_power > 0.0f) {
        const float current_scale =
            SolveCurrentScale(wheel_speed, wheel_current, available_power);
        applied_scale = current_scale;
        for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
            wheel_current[i] *= current_scale;
        }
    }
    for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
        chassis->wheel_motor[i]->motor_controller.final_output = (int16_t)wheel_current[i];
        wheel_power_est[i] = wheel_power[i];
    }
    total_wheel_power_est = total_wheel_power;
    power_current_scale = applied_scale;
}

/* ============================== 运动学 ============================== */

/**
 * @brief 由舵角与轮速估计底盘速度（正运动学，仅用于观测）。
 *
 * 舵角使用与角度环一致的反馈方向，减去零偏后以 +y（正前方）为 0°；
 * 逆解算结果回代应还原原指令。FK_Wz 与 wz 同号：正 = 顺时针。
 */
static void CalculateForwardKinematics(void) {
    for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
        const float angle = NormalizeAngle180(chassis->rudder_motor[i]->measure.total_angle -
                                             RudderZeroAngle(i)) * DEGREE_2_RAD;

        // st = atan2(vx, vy) 的逆运算：vx = |v|·sin(st)，vy = |v|·cos(st)。
        const float speed = chassis->wheel_motor[i]->measure.speed_aps;
        omega_x[i] = speed * arm_sin_f32(angle);
        omega_y[i] = speed * arm_cos_f32(angle);
    }

    FK_Vx = (omega_x[LF] + omega_x[RF] + omega_x[LB] + omega_x[RB]) / 4.0f;
    FK_Vy = (omega_y[LF] + omega_y[RF] + omega_y[LB] + omega_y[RB]) / 4.0f;

    // 最小二乘反解：ω = Σ(v_i × r_i)_z / Σ|r_i|²；kSteerPos 模长为 √2，故分母为 8。
    float cross_sum = 0.0f;
    for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
        cross_sum += omega_x[i] * kSteerPos[i].y - omega_y[i] * kSteerPos[i].x;
    }
    FK_Wz = cross_sum / 8.0f;
}

/** @brief 任意轮速超过上限时，按比例整体缩放四个轮速参考。 */
static void LimitWheelSpeed(void) {
    float max_speed = 0.0f;

    for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
        const float speed_abs = fabsf(wheel_speed_ref[i]);
        if (max_speed < speed_abs) {
            max_speed = speed_abs;
        }
    }

    if (max_speed <= MAX_WHEEL_SPEED) {
        return;
    }

    const float scale = MAX_WHEEL_SPEED / max_speed;
    for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
        wheel_speed_ref[i] *= scale;
    }
}

/** @brief 小陀螺模式下按自转占用的轮速削减平移：约束
 *  |α·(vx,vy)+rot_i|² ≤ MAX_WHEEL_SPEED²，取四个轮子最小的可行 α。 */
static void LimitTranslationForSpin(void) {
    if (chassis_ctrl_cmd->chassis_mode != CHASSIS_ROTATE) {
        return;
    }

    const float translation_sq = chassis_vx * chassis_vx + chassis_vy * chassis_vy;
    if (translation_sq < 1.0e-6f) {
        return;
    }

    const float limit_sq = MAX_WHEEL_SPEED * MAX_WHEEL_SPEED;
    const float wz = chassis_ctrl_cmd->wz;
    float translation_scale = 1.0f;

    for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
        const WheelVector_s rotation = WheelRotation(i, wz);

        // |α·translation + rotation_i|² ≤ limit²，展开成关于 α 的一元二次方程。
        const float linear_term =
            2.0f * (chassis_vx * rotation.x + chassis_vy * rotation.y);
        const float constant_term =
            rotation.x * rotation.x + rotation.y * rotation.y - limit_sq;

        // 纯自转已经超过轮速能力，平移无法解决，直接清零。
        if (constant_term > 0.0f) {
            chassis_vx = 0.0f;
            chassis_vy = 0.0f;
            return;
        }

        const float discriminant =
            linear_term * linear_term - 4.0f * translation_sq * constant_term;
        const float positive_root =
            (-linear_term + sqrtf(fmaxf(discriminant, 0.0f))) / (2.0f * translation_sq);

        translation_scale = fminf(translation_scale, positive_root);
    }

    translation_scale = fmaxf(0.0f, translation_scale);
    chassis_vx *= translation_scale;
    chassis_vy *= translation_scale;
}

/** @brief 按舵角跟随误差统一门控四轮驱动：误差 8° 内不衰减，8°~90° 时
 *  公共系数从 1 平滑降到 0，保持四轮扭矩比例。 */
static void ApplyRudderPriority(void) {
    float common_scale = 1.0f;

    for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
        const float angle_error = fabsf(NormalizeAngle180(
            rudder_angle_ref[i] - chassis->rudder_motor[i]->measure.total_angle));

        float wheel_scale = 1.0f;
        if (angle_error > STEERING_NO_ATTENUATION_ANGLE) {
            if (angle_error >= 90.0f) {
                wheel_scale = 0.0f;
            } else {
                const float normalized_error =
                    (angle_error - STEERING_NO_ATTENUATION_ANGLE) /
                    (90.0f - STEERING_NO_ATTENUATION_ANGLE);
                wheel_scale = arm_cos_f32(normalized_error * PI / 2.0f);
            }
        }

        if (wheel_scale < common_scale) {
            common_scale = wheel_scale;
        }
    }

    for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
        wheel_speed_ref[i] *= common_scale;
    }
}

/** @brief 舵轮逆运动学：由 vx/vy/wz 得到每轮速度矢量，再转成舵角与轮速；
 *  需要时反转轮向约束短弧。舵角从 +y 量起，故用 atan2(vx, vy)。 */
static void CalculateSteering(void) {
    if (fabsf(chassis_ctrl_cmd->vx) <= STEERING_CMD_DEADBAND &&
        fabsf(chassis_ctrl_cmd->vy) <= STEERING_CMD_DEADBAND &&
        fabsf(chassis_ctrl_cmd->wz) <= STEERING_CMD_DEADBAND) {
        for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
            wheel_speed_ref[i] = 0.0f;
        }
        return;
    }

    LimitTranslationForSpin();

    const float wz = chassis_ctrl_cmd->wz;

    for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
        const WheelVector_s rotation = WheelRotation(i, wz);
        const float vx = chassis_vx + rotation.x;
        const float vy = chassis_vy + rotation.y;
        const float speed = sqrtf(vx * vx + vy * vy);
        if (speed <= STEERING_CMD_DEADBAND) {
            wheel_speed_ref[i] = 0.0f;
            continue;
        }
        // 舵角从 +y（正前方）量起，顺时针为正。
        const float target_angle = RAD_2_DEGREE * atan2f(vx, vy) + RudderZeroAngle(i);
        rudder_angle_ref[i] = AngleToOptimalAngle(
            target_angle, chassis->rudder_motor[i]->measure.total_angle, &wheel_direction[i]);
        wheel_speed_ref[i] = speed * (float)wheel_direction[i];
    }

    LimitWheelSpeed();
}

/* ============================== 功率预算与超电 ============================== */

/**
 * @brief 计算本周期底盘可用功率(W)。
 *
 * HKUST 超电回传有效时按 boost 请求和回传上限调整预算；旧协议按电容电压切换模式。
 * 裁判系统上报 0 时使用配置的兜底功率。
 */
static void UpdatePowerBudget(void) {
    const uint16_t referee_limit = referee_data->GameRobotState.chassis_power_limit;
    const uint16_t base_limit = (referee_limit > 0U) ? referee_limit : chassis_set_power_limit;

    if (chassis->super_cap == NULL) {
        chassis_power_limit = base_limit;
        return;
    }

#ifdef CHASSIS_STEERING_HKUST
    // HKUST 回传的是可用功率而非电容电压，不能运行旧协议的电压状态机。
    chassis_power_limit = base_limit;
    chassis->super_cap_mode = SAFETY_MODE;

    if (chassis->super_cap->has_feedback && DaemonIsOnline(chassis->super_cap->daemon) &&
        chassis->super_cap->cap_msg.errorCode == 0U &&
        chassis->super_cap->cap_msg.chassisPowerLimit > 0U) {
        const uint16_t cap_limit = chassis->super_cap->cap_msg.chassisPowerLimit;
        chassis->super_cap_mode = PASSIVE_MODE;
        if (chassis_ctrl_cmd->SuperCapBoost & 1U) {
            chassis->super_cap_mode = ACTIVE_MODE;
            chassis_power_limit = cap_limit;
        } else if (cap_limit < chassis_power_limit) {
            chassis_power_limit = cap_limit;
        }
    }
#else
    const float cap_voltage = chassis->super_cap->cap_msg.cap_v;

    switch (chassis->super_cap_mode) {
    case SAFETY_MODE:
        if (cap_voltage > SUPERCAP_FULL_VOLTAGE) {
            chassis->super_cap_mode = PASSIVE_MODE;
        }
        chassis_power_limit = SUPERCAP_SAFE_POWER;
        break;

    case FORCED_CHARGING_MODE:
        if (cap_voltage < SUPERCAP_SAFETY_VOLTAGE) {
            chassis->super_cap_mode = SAFETY_MODE;
        }
        if (cap_voltage > SUPERCAP_FULL_VOLTAGE) {
            chassis->super_cap_mode = PASSIVE_MODE;
        }
        chassis_power_limit =
            (base_limit > 30U) ? (uint16_t)(base_limit - 30U) : 0U;
        break;

    case CHARGING_MODE:
        if (cap_voltage < SUPERCAP_FORCE_CHARGE_VOLTAGE) {
            chassis->super_cap_mode = FORCED_CHARGING_MODE;
        }
        if (cap_voltage > SUPERCAP_FULL_VOLTAGE) {
            chassis->super_cap_mode = PASSIVE_MODE;
        }
        chassis_power_limit =
            (base_limit > 20U) ? (uint16_t)(base_limit - 20U) : 0U;
        break;

    case PASSIVE_MODE:
        if (chassis_ctrl_cmd->SuperCapBoost & 1U) {
            chassis->super_cap_mode = ACTIVE_MODE;
        }
        if (cap_voltage < SUPERCAP_CHARGE_VOLTAGE) {
            chassis->super_cap_mode = CHARGING_MODE;
        }
        chassis_power_limit = (uint16_t)(0.9f * (float)base_limit);
        break;

    case ACTIVE_MODE:
        if (cap_voltage < SUPERCAP_CHARGE_VOLTAGE) {
            chassis->super_cap_mode = CHARGING_MODE;
        }
        if (!(chassis_ctrl_cmd->SuperCapBoost & 1U)) {
            chassis->super_cap_mode = PASSIVE_MODE;
        }
        chassis_power_limit = SUPERCAP_ACTIVE_POWER;
        break;

    default:
        chassis->super_cap_mode = SAFETY_MODE;
        chassis_power_limit = SUPERCAP_SAFE_POWER;
        break;
    }
#endif
}

/** @brief 把功率状态和使能命令转发给超电；未配置时返回。HKUST 每 10ms 发送
 *  一次，使能状态变化时立即发送，避免急停被节流延迟。 */
static void SendSuperCapCommand(void) {
    if (chassis->super_cap == NULL) {
        return;
    }

    const uint16_t referee_limit = referee_data->GameRobotState.chassis_power_limit;

#ifdef CHASSIS_STEERING_HKUST
    static uint32_t last_send_ms;
    static uint8_t first_send = 1U;
    static uint8_t last_enable;

    const uint32_t now_ms = (uint32_t)DWT_GetTimeline_ms();
    uint8_t enable = chassis_ctrl_cmd->chassis_mode != CHASSIS_POWER_OFF;
    // bit7 只表示 DCDC 未使能，必须允许发送使能命令才能退出该状态。
    if (chassis->super_cap->has_feedback && DaemonIsOnline(chassis->super_cap->daemon) &&
        (chassis->super_cap->cap_msg.errorCode & (uint8_t)~kSuperCapDcdcDisabled) != 0U) {
        enable = 0U;
    }

    if (!first_send && enable == last_enable && (uint32_t)(now_ms - last_send_ms) < 10U) {
        return;
    }
    first_send = 0U;
    last_enable = enable;
    last_send_ms = now_ms;

    uint16_t reported_limit = (referee_limit > 0U) ? referee_limit : chassis_set_power_limit;
    if (reported_limit > INT16_MAX) {
        reported_limit = INT16_MAX;
    }
    const uint16_t buffer = (referee_limit > 0U) ? referee_data->PowerHeatData.buffer_energy
                                                 : CHASSIS_DEFAULT_NO_REFEREE_BUFFER;

    SuperCapSendMessage(enable, (int16_t)reported_limit, buffer);
#else
    const int16_t reported_limit =
        (int16_t)((referee_limit > UINT8_MAX) ? UINT8_MAX : referee_limit);
    SuperCapSendMessage(chassis->super_cap, reported_limit,
                        referee_data->PowerHeatData.buffer_energy,
                        referee_data->GameRobotState.power_management_chassis_output);
#endif
}

/* ============================== 底盘模式与坐标变换 ============================== */

/** @brief 带滞回的 yaw 跟随：误差超过 5° 启用，小于 2° 关闭。 */
static void ApplyFollowControl(float target_angle) {
    const float angle_error =
        NormalizeAngle180(chassis_ctrl_cmd->offset_angle - target_angle);

    if (fabsf(angle_error) > FOLLOW_START_DEADBAND) {
        follow_enabled = 1U;
    } else if (fabsf(angle_error) < FOLLOW_STOP_DEADBAND) {
        follow_enabled = 0U;
    }

    if (follow_enabled) {
        chassis_ctrl_cmd->wz += PIDCalculate(&follow_pid, angle_error, 0.0f);
    }
}

/** @brief 切入 FOLLOW 时选一次正面：取离当前偏角更近的一面（0° 或 180°）。
 *         两面对称，|offset| ≤ 90° 用现在标定的正面，否则用反面，车体最多转 90°。 */
static void SelectFollowFace(void) {
    if (chassis_ctrl_cmd->big_yaw_lock_enable) {
        follow_face_deg = 0.0f;
        return;
    }
    const float offset = NormalizeAngle180(chassis_ctrl_cmd->offset_angle);
    follow_face_deg = (fabsf(offset) <= 90.0f) ? 0.0f : 180.0f;
}

/** @brief 在运动学解算前处理底盘高层模式。 */
static void ApplyChassisMode(void) {
    switch (chassis_ctrl_cmd->chassis_mode) {
    case CHASSIS_FOLLOW:
        ApplyFollowControl(follow_face_deg);
        break;

    case CHASSIS_FOLLOW_DIAGONAL:
        ApplyFollowControl(follow_face_deg + 45.0f);
        break;

    case CHASSIS_ROTATE:
        // 小陀螺：平移正方向 = 枪口朝向。
        // CalcOffsetAngle() 每周期用"大 Yaw 关节角 + 小 Yaw 偏角"算出"头相对底盘"的
        // 朝向，它随底盘自转反向变化，正好等于世界系里固定的枪口方向，直接用它即可。
        //   - 不能再减 FK_Wz：会和云台算出的偏角重复，变成按 2ω 旋转；
        //   - 也不能只用小 Yaw 偏角：它不随底盘自转变化，推杆方向会跟着车体一起转。
        break;

    case CHASSIS_FREE:
        // 纯手动：平移与自转全部由上层摇杆给定。
        break;

    default:
        break;
    }
}

/** @brief 将云台系平移指令转换到底盘坐标系，offset_angle = 0 时透传。 */
static void TransformCommandToChassisFrame(void) {
    const float theta = chassis_ctrl_cmd->offset_angle * DEGREE_2_RAD;
    const float cos_theta = arm_cos_f32(theta);
    const float sin_theta = arm_sin_f32(theta);

    chassis_vx = chassis_ctrl_cmd->vx * cos_theta - chassis_ctrl_cmd->vy * sin_theta;
    chassis_vy = chassis_ctrl_cmd->vx * sin_theta + chassis_ctrl_cmd->vy * cos_theta;
}

/** @brief 写入轮电机/舵电机 PID 参考值，然后执行功率限制。 */
static void ApplyMotorOutput(uint8_t enable_rudders) {
    for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
        // 只验舵向时，轮电机执行零速闭环。
        const float wheel_ref = enable_rudders && chassis->rudder_only ? 0.0f : wheel_speed_ref[i];
        DJIMotorSetPIDRef(chassis->wheel_motor[i], wheel_ref);
        if (enable_rudders) {
            DJIMotorSetPIDRef(chassis->rudder_motor[i], rudder_angle_ref[i]);
        }
    }

    ApplyPowerLimit();
}

/* ============================== 状态记录与故障处理 ============================== */

#if !DISABLE_LOG_SYSTEM
/**
 * @brief 周期记录底盘状态与故障，周期 1s。
 *
 * 覆盖模式、指令、解算速度、功率上限、舵机标定、轮/舵在线状态、超电状态，
 * 以及四轮舵角目标/实测/跟随误差/角度环输出。日志均为整数格式。
 * wheel/rudder 为在线掩码（bit0..3 = LF/LB/RB/RF），非 0x0F 表示有电机离线；
 * ready=0 表示舵机零偏或反馈未就绪，常规模式下底盘保持停机。
 */
static void ChassisReport(void) {
    static uint32_t last_ms;
    const uint32_t now_ms = (uint32_t)DWT_GetTimeline_ms();
    if ((uint32_t)(now_ms - last_ms) < CHASSIS_LOG_PERIOD_MS) return;
    last_ms = now_ms;

    static const char *const kName[WHEEL_COUNT] = {"LF", "LB", "RB", "RF"};
    uint8_t wheel_online = 0U;
    uint8_t rudder_online = 0U;

    for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
        if (chassis->wheel_motor[i]->has_feedback && DaemonIsOnline(chassis->wheel_motor[i]->daemon)) {
            wheel_online |= (uint8_t)(1U << i);
        }
        if (chassis->rudder_motor[i]->has_feedback && DaemonIsOnline(chassis->rudder_motor[i]->daemon)) {
            rudder_online |= (uint8_t)(1U << i);
        }
    }

    const uint8_t rudder_ready = RuddersReady();
    // wheel/rudder 为在线掩码：bit0..3 = LF/LB/RB/RF，0x0F 表示四个都在线。
    LOGINFO("[chassis] mode=%d face=%d cmd=(%d,%d,%d) v=(%d,%d) off=%d pwr=%dW boost=%d ready=%d wheel=0x%02X rudder=0x%02X",
            (int)chassis_ctrl_cmd->chassis_mode, (int)follow_face_deg, (int)chassis_ctrl_cmd->vx,
            (int)chassis_ctrl_cmd->vy, (int)chassis_ctrl_cmd->wz, (int)chassis_vx, (int)chassis_vy,
            (int)chassis_ctrl_cmd->offset_angle, (int)chassis_power_limit,
            (int)(chassis_ctrl_cmd->SuperCapBoost & 1U), (int)rudder_ready, (unsigned)wheel_online,
            (unsigned)rudder_online);

#ifdef CHASSIS_STEERING_HKUST
    uint8_t cap_online = 0U;
    uint8_t cap_error = 0U;
    if (chassis->super_cap != NULL) {
        cap_online = chassis->super_cap->has_feedback && DaemonIsOnline(chassis->super_cap->daemon);
        cap_error = chassis->super_cap->cap_msg.errorCode;
        LOGINFO("[chassis] cap online=%d err=0x%02X energy=%d limit=%dW", (int)cap_online, (int)cap_error,
                (int)chassis->super_cap->cap_msg.capEnergy, (int)chassis->super_cap->cap_msg.chassisPowerLimit);
    }
#endif

    LOGINFO("[chassis] wheel ecd=(%d,%d,%d,%d) speed=(%d,%d,%d,%d) temp=(%d,%d,%d,%d) out=(%d,%d,%d,%d)",
            (int)chassis->wheel_motor[LF]->measure.ecd, (int)chassis->wheel_motor[LB]->measure.ecd,
            (int)chassis->wheel_motor[RB]->measure.ecd, (int)chassis->wheel_motor[RF]->measure.ecd,
            (int)chassis->wheel_motor[LF]->measure.speed_aps, (int)chassis->wheel_motor[LB]->measure.speed_aps,
            (int)chassis->wheel_motor[RB]->measure.speed_aps, (int)chassis->wheel_motor[RF]->measure.speed_aps,
            (int)chassis->wheel_motor[LF]->measure.temperature, (int)chassis->wheel_motor[LB]->measure.temperature,
            (int)chassis->wheel_motor[RB]->measure.temperature, (int)chassis->wheel_motor[RF]->measure.temperature,
            (int)chassis->wheel_motor[LF]->motor_controller.final_output,
            (int)chassis->wheel_motor[LB]->motor_controller.final_output,
            (int)chassis->wheel_motor[RB]->motor_controller.final_output,
            (int)chassis->wheel_motor[RF]->motor_controller.final_output);

    for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
        const float current_angle = chassis->rudder_motor[i]->measure.total_angle;
        const float zero_angle = RudderZeroAngle(i);
        const float target = NormalizeAngle180(rudder_angle_ref[i] - zero_angle);
        const float current = NormalizeAngle180(current_angle - zero_angle);
        const float error = NormalizeAngle180(rudder_angle_ref[i] - current_angle);
        const int output = (int)chassis->rudder_motor[i]->motor_controller.angle_PID.Output;
        // ecd 为原始计数(0~8191)，标定零偏时直接抄这个值。
        const int ecd = (int)chassis->rudder_motor[i]->measure.ecd;
        LOGINFO("[chassis] %s st=%d cur=%d ecd=%d e=%d o=%d", kName[i], (int)target,
                (int)current, ecd, (int)error, output);
    }
}
#endif

/* ============================== 初始化与周期任务 ============================== */

/**
 * @brief 初始化舵轮底盘实例：保存裁判系统与功率模型，初始化可选超电、
 * 四组轮电机和四组舵电机，并保存为本模块单例；分配失败返回 NULL。
 */
ChassisInstance *ChassisInit(Chassis_Init_Config_s *chassis_init_config) {
    ChassisInstance *instance = (ChassisInstance *)zmalloc(sizeof(ChassisInstance));
    if (instance == NULL) {
        return NULL;
    }

    wheel_power_param = chassis_init_config->chassis_param.power_param;
    referee_data = GetReferee();
    PIDInit(&follow_pid, &chassis_init_config->follow_pid);

    // 兜底功率由初始化配置给定；未配置时保留组件默认值，避免功率环把轮电流削到 0。
    chassis_set_power_limit = (chassis_init_config->power_limit > 0U)
                                  ? chassis_init_config->power_limit
                                  : CHASSIS_DEFAULT_NO_REFEREE_POWER;
    chassis_power_limit = chassis_set_power_limit;
    if (chassis_init_config->power_limit == 0U) {
        LOGWARNING("[chassis] power_limit not configured, using %uW", CHASSIS_DEFAULT_NO_REFEREE_POWER);
    }

    // 超级电容可选：没有 can_handle 就不注册，避免用空句柄初始化 CAN。
    // zmalloc 已清零，未配置时 super_cap 保持 NULL。
    if (chassis_init_config->super_cap_config.can_config.can_handle != NULL) {
        instance->super_cap = SuperCapInit(&chassis_init_config->super_cap_config);
    }
    instance->super_cap_mode = SAFETY_MODE;
    instance->rudder_only = chassis_init_config->rudder_only;

    for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
        Motor_Init_Config_s *config = &chassis_init_config->wheel_motor_config[i];
        config->controller_setting_init_config.angle_feedback_source = MOTOR_FEED;
        config->controller_setting_init_config.speed_feedback_source = MOTOR_FEED;
        config->controller_setting_init_config.outer_loop_type = SPEED_LOOP;
        config->controller_setting_init_config.close_loop_type = SPEED_LOOP;
        instance->wheel_motor[i] = DJIMotorInit(config);
        DJIMotorStop(instance->wheel_motor[i]);
    }

    for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
        Motor_Init_Config_s *config = &chassis_init_config->rudder_motor_config[i];
        config->controller_setting_init_config.angle_feedback_source = MOTOR_FEED;
        config->controller_setting_init_config.speed_feedback_source = MOTOR_FEED;
        config->controller_setting_init_config.outer_loop_type = ANGLE_LOOP;
        config->controller_setting_init_config.close_loop_type = SPEED_LOOP | ANGLE_LOOP;
        instance->rudder_motor[i] = DJIMotorInit(config);
        DJIMotorStop(instance->rudder_motor[i]);
        instance->rudder_offset[i] = chassis_init_config->chassis_param.rudder_motor_offset[i];
    }

    for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
        if (instance->rudder_offset[i] == 0U) {
            LOGERROR("[chassis] rudder offset[%d] is 0: chassis will stay disabled", (int)i);
        }
    }

    chassis = instance;
    chassis_ctrl_cmd = &instance->chassis_ctrl_cmd;
    chassis_ctrl_cmd->max_power = chassis_power_limit;
    rudder_ref_seeded = 0U;

    LOGINFO("[chassis] init: power_limit=%dW supercap=%d offsets=(%d,%d,%d,%d)", (int)chassis_power_limit,
            (int)(instance->super_cap != NULL), (int)instance->rudder_offset[LF],
            (int)instance->rudder_offset[LB], (int)instance->rudder_offset[RB],
            (int)instance->rudder_offset[RF]);
    return instance;
}

/** @brief 更新功率预算、运动学解算和电机输出，并发送超电命令。 */
void ChassisTask(void) {
    if (chassis == NULL) {
        return;
    }

    UpdatePowerBudget();
    chassis_ctrl_cmd->max_power = chassis_power_limit;

    const Chassis_Mode_e mode = chassis_ctrl_cmd->chassis_mode;
    // 只在切入 FOLLOW 的那一拍重新选正面；ROTATE/FREE 期间保持，避免车头来回翻。
    if (mode != last_chassis_mode) {
        if (mode == CHASSIS_FOLLOW || mode == CHASSIS_FOLLOW_DIAGONAL) {
            SelectFollowFace();
        }
        last_chassis_mode = mode;
    }
    const uint8_t calibrating = mode == CHASSIS_RUDDER_CALIB;
    const uint8_t enable_rudders = mode != CHASSIS_POWER_OFF && !calibrating && RuddersReady();
    if (enable_rudders) {
        SeedRudderReference();
        ApplyChassisMode();
        TransformCommandToChassisFrame();
        CalculateSteering();
        CalculateForwardKinematics();
        ApplyRudderPriority();
    } else {
        rudder_ref_seeded = 0U;
        follow_enabled = 0U;
        chassis_vx = 0.0f;
        chassis_vy = 0.0f;
        if (calibrating) {
            // 直接用正向轮速验零位，跳过舵角解算、短弧换向和舵角门控。
            chassis_vy = fminf(MAX_WHEEL_SPEED, fmaxf(0.0f, chassis_ctrl_cmd->vy));
            for (uint8_t i = 0; i < WHEEL_COUNT; ++i) {
                wheel_speed_ref[i] = chassis_vy;
            }
        }
    }

    const uint8_t enable_wheels = enable_rudders || calibrating;
    if (enable_wheels) {
        ApplyMotorOutput(enable_rudders);
    }
    EnableChassisMotors(enable_wheels, enable_rudders);

    SendSuperCapCommand();
#if !DISABLE_LOG_SYSTEM
    ChassisReport();
#endif
}
