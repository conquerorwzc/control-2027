/**
 ******************************************************************************
 * @file    grab_twin_stream.h
 * @brief   机械臂数字孪生遥测: 关节角/力矩经 VOFA JustFloat 发往 PC, 单向只读
 * @note    PC 端工具在 arm_model/twin/ (README: 通道表+对齐流程)
 *          用途: 把"模型眼里的臂"画出来与真机对拍, 裁决 reduction 符号 / 零位偏移 / 丢圈
 *          ⚠ 改通道表须同步改 PC 端 twin_panel.js 的通道定义
 *          GRAB_TWIN_ENABLE=0 编译期关闭(两函数空实现, 零足迹)
 ******************************************************************************
 */
#pragma once

#include "grab.h"
#include "usart.h"
#include "vofa.h"

/* ===== 调参接口 ===== */
#define GRAB_TWIN_ENABLE 1        // 0 = 两函数空实现, 零足迹
#define GRAB_TWIN_UART huart1     // MC-02 P10 排针: PA9=TX PA10=RX (备选 huart7 = P13, 带 5V)
#define GRAB_TWIN_BAUD 921600U    // 104B/帧: 921600 占线 1.1ms; 改 115200(占线 9ms) 时周期须 >= 20ms
#define GRAB_TWIN_PERIOD_MS 10U   // 100Hz, 每帧同一控制周期快照
#define GRAB_TWIN_NJ 6u           // 上送关节数(J1~J6), 夹爪不上送

/* 通道表: 25 = VOFA_MAX_CHANNELS, PC 端按此解包 */
typedef enum
{
    TWIN_Q0 = 0,    /* 0~5   q       rad 关节域(q=0=行程中点, 与 arm_model viewer 同坐标) */
    TWIN_W0 = 6,    /* 6~11  omega   rad/s 关节域 = 电机速度 / reduction */
    TWIN_FF0 = 12,  /* 12~17 grav_ff N·m 电机域, 本周期实发前馈 */
    TWIN_TAU0 = 18, /* 18~23 tau_out N·m 电机域, final_output(含前馈); ESTOP 时为闩存旧值 */
    TWIN_MODE = 24, /* 24    grab_mode 0=ESTOP 1=RUN 2=TEACH */
    GRAB_TWIN_CH_NUM = 25
} GrabTwin_Ch_e;

/**
 * @brief 改波特率 + 注册 VOFA 实例. RobotInit 里 GrabInit 之后调一次(重复注册同一串口会死循环)
 */
void GrabTwinStreamInit(GrabInstance *grab);

/**
 * @brief 限频发送一帧. RobotTask 里 GrabTask 之后每周期调用
 */
void GrabTwinStreamTick(void);
