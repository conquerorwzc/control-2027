/**
 ******************************************************************************
 * @file    custom_controller_twin_stream.h
 * @brief   主臂数字孪生遥测: 关节角/力矩经 VOFA JustFloat 发往 PC, 单向只读
 ******************************************************************************
 * @note    与 custom_controller_link 共用 USART1, 编译期二选一(#error 强制): 调 K/Kd 开孪生, 联调开链路.
 *          通道布局兼容 arm_model/twin 面板(25ch); 改通道须同步改 PC 端面板定义.
 */
#pragma once

#include "custom_controller.h"
#include "usart.h"
#include "vofa.h"

#ifndef CC_LINK_ENABLE
#define CC_LINK_ENABLE 1
#endif

#define CC_TWIN_ENABLE 0     // 默认关: 链路占用 USART1
#if CC_TWIN_ENABLE && CC_LINK_ENABLE
#error "custom_controller_twin 与 custom_controller_link 共用 USART1: 二选一 (调参开孪生 CC_TWIN_ENABLE, 联调开链路 CC_LINK_ENABLE)"
#endif

#define CC_TWIN_UART huart1  // C板 USART1 PA9=TX PA10=RX (同 MC-02 P10 引脚)
#define CC_TWIN_BAUD 921600U
#define CC_TWIN_PERIOD_MS 10U  // 100Hz, 每帧同一控制周期快照

/* 通道表: 25 = VOFA_MAX_CHANNELS, PC 端按此解包 */
typedef enum
{
    TWIN_Q0 = 0,    /* 0~5   q       rad 关节域 */
    TWIN_W0 = 6,    /* 6~11  omega   rad/s 关节域 */
    TWIN_FF0 = 12,  /* 12~17 grav_ff N·m 电机域, 本周期实发前馈 */
    TWIN_TAU0 = 18, /* 18~23 tau    N·m 电机域(实发; FOLLOW/ESTOP 为 0) */
    TWIN_MODE = 24, /* 24    mode 0=ESTOP 1=TEACH 2=RUN 3=FOLLOW */
    CC_TWIN_CH_NUM = 25
} CustomControllerTwin_Ch_e;

/**
 * @brief 提频 + 注册 VOFA 实例. RobotInit 里 CustomControllerInit 之后调一次(重复注册同一串口会死循环)
 */
void CustomControllerTwinStreamInit(CustomControllerInstance *cc);

/**
 * @brief 限频发送一帧. RobotTask 里 CustomControllerTask 之后每周期调用
 */
void CustomControllerTwinStreamTick(void);
