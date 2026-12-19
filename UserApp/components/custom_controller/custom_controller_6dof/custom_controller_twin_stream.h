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

/* 默认关: 链路占用 USART1. 开启走 robot.cmake add_compile_definitions(CC_TWIN_ENABLE=1 CC_LINK_ENABLE=0),
 * 勿在此处改 —— 此前无 #ifndef 守卫时本行会覆盖命令行 -D, 宏形同虚设(12-14 踩坑). */
#ifndef CC_TWIN_ENABLE
#define CC_TWIN_ENABLE 0
#endif
#if CC_TWIN_ENABLE && CC_LINK_ENABLE
#error "custom_controller_twin 与 custom_controller_link 共用 USART1: 二选一 (调参开孪生 CC_TWIN_ENABLE, 联调开链路 CC_LINK_ENABLE)"
#endif

#define CC_TWIN_UART huart6  // 12-14 PA9 无数据换 USART6: C板 TX=PG14 / RX=PG9(ioc 实配, TX DMA=DMA2_S6 齐; 115200 默认, init 提 921600)
#define CC_TWIN_BAUD 921600U
#define CC_TWIN_PERIOD_MS 10U  // 100Hz, 每帧同一控制周期快照

/* 通道表: 25 = VOFA_MAX_CHANNELS, PC 端按此解包 */
typedef enum
{
    TWIN_Q0 = 0,    /* 0~5   q       rad 关节域 */
    TWIN_W0 = 6,    /* 6~11  omega   rad/s 关节域 */
    TWIN_FF0 = 12,  /* 12~17 grav_ff N·m 电机域, 本周期实发前馈 */
    TWIN_TAU0 = 18, /* 18~23 实测保持力矩 N·m 编码器域: DM=反馈力矩, DJI=real_current×KT
                     *  (位置态下=C620/DM 实际出力, 网页逐关节 grav_ff_scale 拟合的数据源) */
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
