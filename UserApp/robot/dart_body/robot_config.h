#ifndef CONTROL_2026_ROBOT_CONFIG_H
#define CONTROL_2026_ROBOT_CONFIG_H

#include "ins_task.h"
#include "tim.h"

// 板型与外设资源
#define ONE_BOARD

// PWM 参数
#define SERVO_FREQ      50.0f      //TIM4(飞镖控制板 V1.2)配的是 50Hz
#define SERVO_PERIOD    (1.0f / SERVO_FREQ)  // s
#define SERVO_SPAN_MIN  500.0f     // 0°   对应的脉宽 (us)
#define SERVO_SPAN_MAX  2500.0f    //180° 对应的脉宽 (us)
#define SERVO_DUTY_MIN  (SERVO_SPAN_MIN / 1000000.0f * SERVO_FREQ)
#define SERVO_DUTY_MAX  (SERVO_SPAN_MAX / 1000000.0f * SERVO_FREQ)

#define SERVO_PWM_TIM   (&htim4)   // 飞镖控制板 V1.2: 四路舵机 = TIM4 CH1~4 (PB6~PB9)
#define SERVO_CH_NUM    4
#define SERVO_CH_TABLE  { TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4 }

// 每行依次为命令 0°、90°（中位）、180° 对应的实际角度。
#define SERVO_CALIBRATION_TABLE                        \
  {                                            \
    {0.0f, 90.0f, 180.0f},   /* 舵面 1 */      \
    {0.0f, 90.0f, 180.0f},   /* 舵面 2 */      \
    {0.0f, 90.0f, 180.0f},   /* 舵面 3 */      \
    {0.0f, 96.0f, 180.0f},   /* 舵面 4 */      \
  }
// 中位标定记录：11.14 首件，11.29 V1.2。
//有个问题啊 只有四号舵机中位是96 所以造成只有四号跟别的行程不一样
//todo：软件层修改或者让结构组重新装一下
#define SERVO_DIRECTIONS  {1, 1, 1, 1}   //舵面方向 1为正

// 舵面攻角上限  单位为deg（5deg 时舵面 22.5deg，正好在平板翼失速峰前）
#define ALPHA_MAX  5.0f

/* 攻角 -> 舵面斜率(deg/deg) 与单舵面硬限幅(deg)。
 * 这两个量必须与 ALPHA_MAX 解耦：ALPHA_MAX 只做限幅，不再参与映射。
 * 否则把 ALPHA_MAX 从 10 改到 5，斜率会从 4.5 变成 9，舵面照样打到 45deg。 */
#define FIN_PER_ALPHA  4.5f   // 即原来的 45.0f / 10.0f
#define FIN_MAX_DEG    25.0f  // 平板翼型失速峰前，留 5deg 机械余量

/* 舵面三轴总符号: 混控矩阵见 wing.c（x型 不要动矩阵不要动！！！！）
 * 台架实测某个轴方向反了, 只把对应的 +1 改成 -1。 */
#define WING_SIGN_PITCH  (+1.0f)
#define WING_SIGN_YAW    (+1.0f)
#define WING_SIGN_ROLL   (+1.0f)

// 发射判据
#define STATIC_TO_SHOOTING_TIME_DECIDE                 5000.0f //ms
#define SHOOTING_TO_STATIC_TIME_DECIDE                 1000.0f //ms
#define SHOOTING_ACCELERATION_THRESHOLD                20.0f   //m/s^2 发射判据
#define SHOOTING_TO_STATIC_ACCELERATION_THRESHOLD      30.0f   //m/s^2 落地判据

// 台架测试专用，后面可以直接删了，波特率见板级 usart.c。
#define BENCH_UART      (&huart1)
#define DART_BENCH
#ifdef DART_BENCH
#define DART_BENCH_RATE_HZ 150.0f // 遥测帧率上限（Hz）
#endif

// 角速度环参数 12.1全部减半测试 先不管响应
#define RATE_KP_YAW    0.10f
#define RATE_KP_PITCH  0.10f
#define RATE_KP_ROLL   0.05f
#define RATE_KI_YAW    0.0f
#define RATE_KI_PITCH  0.0f
#define RATE_KI_ROLL   0.0f
#define RATE_KD        0.0f
#define RATE_I_LIMIT  5.0f
#define RATE_MAX_DPS  20.0f// 角速度指令上限（deg/s）: 22.5deg 舵的稳态转弯率约 18deg/s
#define RATE_LPF_ALPHA    0.1f //角速度一阶低通系数(0~1): 越小越平滑, 但延迟越大
#define RATE_SPIKE_DPS    300.0f //尖峰抑制(deg/s): 单帧超过它视为无效采样, 丢弃

// 误差死区（deg/s）与输出滤波时间常数（s）。
#define RATE_DEADBAND_DPS   2.0f
#define RATE_OUTPUT_LPF_RC  0.01f

//制导: 简化比例导引 ω_cmd = N × 视线角速率
#define GUIDANCE_N  3.0f

// IMU 配置
static IMU_Init_Config_s imu_config = {
    .flag = 1,
    .offset_flag = 0,
    .scale = {1.0f, 1.0f, 1.0f},
    .Yaw = 0.0f,
    .Pitch = 0.0f,
    .Roll = 0.0f,
    .CenterOffset = {0.0f, 0.0f, 0.0f},
};

#endif // CONTROL_2026_ROBOT_CONFIG_H
