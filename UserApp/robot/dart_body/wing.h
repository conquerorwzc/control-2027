#ifndef CONTROL_2026_WING_H
#define CONTROL_2026_WING_H

#include "bsp_pwm.h"
#include "robot_config.h"

//一个舵机实例
typedef struct {
    PWMInstance* pwm;
    float angle;        //当前角度, 调试回读用
    float left;         //命令 0°   对应的实际舵机角
    float zero;         //命令 90°  对应的实际舵机角(中位)
    float right;        //命令 180° 对应的实际舵机角
} WingServoInstance;

// 舵面混控实例
typedef struct {
    WingServoInstance servo[SERVO_CH_NUM];
    float alpha_yaw;
    float alpha_pitch;
    float alpha_roll;
    float angle[SERVO_CH_NUM];
    int dirs[SERVO_CH_NUM];
} WingInstance;

/**
 * @brief 初始化混控: 注册 4 路舵机 PWM, 回中位, 并复位状态
 * @param servo_calibration 各路的左端、中位、右端标定角（deg）
 * @param servo_directions 各路方向（+1 或 -1）
 */
void WingInit(WingInstance *wing, float servo_calibration[SERVO_CH_NUM][3], int servo_directions[SERVO_CH_NUM]);

/**
 * @brief 由三个轴的攻角指令解算出 4 路舵面角度并输出
 * @param alpha_yaw   偏航攻角 (deg)
 * @param alpha_pitch 俯仰攻角 (deg)
 * @param alpha_roll  滚转攻角 (deg)
 */
void WingSetAlpha(WingInstance *wing, float alpha_yaw, float alpha_pitch, float alpha_roll);

#endif // CONTROL_2026_WING_H
