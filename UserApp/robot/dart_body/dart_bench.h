// 台架串口接口。遥测采用 JustFloat，编译开关见 robot_config.h。测试过lissio可以直接使用
#ifndef CONTROL_2026_DART_BENCH_H
#define CONTROL_2026_DART_BENCH_H

#include <stdint.h>

#include "robot_config.h"

// 遥测通道按下列顺序排列，枚举值为从 0 开始的通道编号。
enum
{
    kBenchGyroYaw = 0,   /* deg/s  角速度 yaw   (滤波后, 环内实际用的值) */
    kBenchGyroPitch,     /* deg/s  角速度 pitch */
    kBenchGyroRoll,      /* deg/s  角速度 roll  */
    kBenchCmdYaw,        /* deg/s  指令 yaw     */
    kBenchCmdPitch,      /* deg/s  指令 pitch   */
    kBenchCmdRoll,       /* deg/s  指令 roll    */
    kBenchAlphaYaw,      /* deg    混控输入攻角 yaw   */
    kBenchAlphaPitch,    /* deg    混控输入攻角 pitch */
    kBenchAlphaRoll,     /* deg    混控输入攻角 roll  */
    kBenchAccelNorm,     /* m/s^2  |a| = sqrt(ax^2+ay^2+az^2), 状态机判据用的量 */
    kBenchFsmState,      /* 0/1    STATIC / SHOOTING */
    kBenchRoll,          /* deg    INS 解算横滚角*/
    kBenchPitch,         /* deg    INS 解算俯仰角 */
    kBenchYaw,           /* deg    INS 解算偏航角 */
    kBenchChannelNum
};

#ifdef DART_BENCH

// 注册调试串口。由 RobotInit() 调用一次。
void DartBenchInit(void);

// 遥测数组按枚举顺序排列，由实现控制发送频率。
void DartBenchPublish(const float *ch, uint8_t count);

// 台架共享状态，定义与初始值见 robot.c。
extern volatile uint8_t test_mode;
extern volatile float test_alpha[3];
extern volatile float test_rate[3];
extern volatile float test_los[2];
extern volatile uint8_t test_force_shooting;

// 由 robot.c 实现，供本目录的台架代码调用。实现串口调pid
void RobotSetRateGains(float kp, float ki, float kd);
void RobotSetRollGain(float kp);

#else

static inline void DartBenchInit(void) {}
static inline void DartBenchPublish(const float *ch, uint8_t count)
{
    (void)ch;
    (void)count;
}

#endif /* DART_BENCH */

#endif /* CONTROL_2026_DART_BENCH_H */
