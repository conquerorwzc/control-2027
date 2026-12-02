#include "wing.h"

#include <math.h>

#include "tim.h"

_Static_assert(SERVO_CH_NUM == 4, "Wing requires four servo channels");

static void WingSetAngle(WingInstance *wing, float *angle);
static uint32_t kServoChannel[SERVO_CH_NUM] = SERVO_CH_TABLE;
//角度转占空比
static float DartAngleToDuty(float angle)
{
    if (angle < 0.0f)
        angle = 0.0f;
    if (angle > 180.0f)
        angle = 180.0f;
    return SERVO_DUTY_MIN + (SERVO_DUTY_MAX - SERVO_DUTY_MIN) * (angle / 180.0f);
}
// 给角度
static int DartServoSetAngle(WingServoInstance *servo, float angle)
{
    if (angle > 90.0f)
    {
        angle = servo->zero + (servo->right - servo->zero) * (angle - 90.0f) / 90.0f;
    }
    else
    {
        angle = servo->zero - (servo->left - servo->zero) * (angle - 90.0f) / 90.0f;
    }
    PWMSetDutyRatio(servo->pwm, DartAngleToDuty(angle));
    servo->angle = angle;
    return 0;
}

// 舵机初始化
static int DartServoEnable(WingServoInstance *servo);
static int DartServoInit(WingServoInstance *servo, int channel_index, float calibration_angles[3])
{
    servo->left = calibration_angles[0];
    servo->zero = calibration_angles[1];
    servo->right = calibration_angles[2];
    servo->angle = servo->zero;

    PWM_Init_Config_s cfg = {
        .htim = SERVO_PWM_TIM,
        .channel = kServoChannel[channel_index],
        .period = SERVO_PERIOD,
        .dutyratio = DartAngleToDuty(servo->zero),
        .callback = NULL,
        .id = servo,
    };
    servo->pwm = PWMRegister(&cfg);
    DartServoEnable(servo);
    return DartServoSetAngle(servo, 90.0f);
}

// 使能and失能
static int DartServoEnable(WingServoInstance *servo)
{
    PWMStart(servo->pwm);
    return 0;
}
static int DartServoDisable(WingServoInstance *servo)//好吧这个失能好像没用到 先留着吧
{
    PWMStop(servo->pwm);
    return 0;
}

// 混控部分

/* 攻角 -> 舵面偏角。
 *目前用了两套映射 用 WING_DECODE_LINEAR 切换 默认1为线性 台架调试时抖动没那么明显
 *切0时换成参考代码的 atan 曲线: servo = atan(alpha) * (FIN_PER_ALPHA*ALPHA_MAX) / atan(ALPHA_MAX)
 *这条曲线在 0 附近斜率为 FIN_PER_ALPHA*ALPHA_MAX/atan(ALPHA_MAX) ≈ 15 (1°攻角 -> 15°舵面),
 *是线性映射的 3.4 倍。台架测试时表现为一挪就抖 后续再说
 */
#define WING_DECODE_LINEAR 1

static float WingF(float alpha)
{
    if (alpha > ALPHA_MAX)
        alpha = ALPHA_MAX;
    if (alpha < -ALPHA_MAX)
        alpha = -ALPHA_MAX;
#if WING_DECODE_LINEAR
    return alpha * FIN_PER_ALPHA;
#else
    /* atan 曲线：在 alpha = ALPHA_MAX 处仍然映射到 FIN_PER_ALPHA * ALPHA_MAX */
    return atanf(alpha) * (FIN_PER_ALPHA * ALPHA_MAX / atanf(ALPHA_MAX));
#endif
}

/* 上电错峰: 4 路舵机依次启动, 每路间隔 50ms。
 * 只在 WingInit() 里执行一次(合计约 150ms), 目的是避免四个舵机同时从任意位置
 * 冲回中位造成的电流叠加, 缓解上电瞬间把 5V/VSERVO 拉垮导致 MCU 欠压复位。
 * 注意: 这只影响"上电那一瞬间", 飞行中四路 PWM 一直是连续 50Hz, 不影响响应和时序。 */
#define SERVO_STAGGER_MS 50

void WingInit(WingInstance *wing, float servo_calibration[SERVO_CH_NUM][3], int servo_directions[SERVO_CH_NUM])
{
    for (int i = 0; i < SERVO_CH_NUM; i++)
        wing->dirs[i] = servo_directions[i];
    // 4 路舵机初始化(错峰启动)
    for (int i = 0; i < SERVO_CH_NUM; i++)
    {
        DartServoInit(&wing->servo[i], i, servo_calibration[i]);
        DartServoSetAngle(&wing->servo[i], 90.0f);
        if (i + 1 < SERVO_CH_NUM)
            HAL_Delay(SERVO_STAGGER_MS);
    }

    wing->alpha_yaw = 0.0f;
    wing->alpha_pitch = 0.0f;
    wing->alpha_roll = 0.0f;
    for (int i = 0; i < SERVO_CH_NUM; i++)
        wing->angle[i] = 0.0f;
}

void WingSetAlpha(WingInstance *wing, float alpha_yaw, float alpha_pitch, float alpha_roll)
{
    //这里做符号修正 哪个反了直接改个负号就行 后续好像可以直接删了？我直接给攻角就可以了
    float a_pitch = WING_SIGN_PITCH * alpha_pitch;
    float a_yaw = WING_SIGN_YAW * alpha_yaw;
    float a_roll = WING_SIGN_ROLL * alpha_roll;
    // 雷霆攻角大限幅
    if (a_yaw > ALPHA_MAX)
        a_yaw = ALPHA_MAX;
    else if (a_yaw < -ALPHA_MAX)
        a_yaw = -ALPHA_MAX;
    if (a_pitch > ALPHA_MAX)
        a_pitch = ALPHA_MAX;
    else if (a_pitch < -ALPHA_MAX)
        a_pitch = -ALPHA_MAX;
    if (a_roll > ALPHA_MAX)
        a_roll = ALPHA_MAX;
    else if (a_roll < -ALPHA_MAX)
        a_roll = -ALPHA_MAX;

    wing->alpha_yaw = a_yaw;
    wing->alpha_pitch = a_pitch;
    wing->alpha_roll = a_roll;

    float angle_yaw = WingF(a_yaw);
    float angle_pitch = WingF(a_pitch);
    float angle_roll = WingF(a_roll);

    /* 舵面是 X 型布置(四片各 45°), 舵机按圆周顺时针编号:
     *     servo1 = lu 左上    servo2 = ru 右上
     *     servo3 = rd 右下    servo4 = ld 左下
     * X 型的力投影(每片正偏转产生的力):
     *   lu 左上: 上 + 右      ru 右上: 下 + 右
     *   rd 右下: 下 + 左      ld 左下: 上 + 左
     * 因此(按 lu, ru, rd, ld 的行序):
     *   pitch = (+, -, -, +)  左右两组反向 -> 净上/下力, 滚转自抵消
     *   yaw   = (+, +, -, -)  上下两组反向 -> 净左/右力, 滚转自抵消
     *   roll  = (+, +, +, +)  四片同向     -> 纯滚转
     * 三列两两正交, 无串扰; 对角组合(+, -, +, -) 是零向量, 不会产生任何力矩。
     *
     * 符号集中在 WING_SIGN_PITCH/YAW/ROLL, 实测某轴反了只改那一个宏。不要改矩阵！矩阵很难修的 */
    float angles[SERVO_CH_NUM];
    angles[0] = +angle_pitch + angle_yaw + angle_roll; /* lu 左上 */
    angles[1] = -angle_pitch + angle_yaw + angle_roll; /* ru 右上 */
    angles[2] = -angle_pitch - angle_yaw + angle_roll; /* rd 右下 */
    angles[3] = +angle_pitch - angle_yaw + angle_roll; /* ld 左下 */

    WingSetAngle(wing, angles);
}

static void WingSetAngle(WingInstance *wing, float *angle)
{
    for (int i = 0; i < SERVO_CH_NUM; i++)
    {
        if (angle[i] > FIN_MAX_DEG)
            angle[i] = FIN_MAX_DEG;
        if (angle[i] < -FIN_MAX_DEG)
            angle[i] = -FIN_MAX_DEG;

        wing->angle[i] = angle[i];

        float servo_deg = (wing->dirs[i] == 1) ? (90.0f + angle[i]) : (90.0f - angle[i]);
        DartServoSetAngle(&wing->servo[i], servo_deg);
    }
}
