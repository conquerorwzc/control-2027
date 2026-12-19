/**
 ******************************************************************************
 * @file    custom_controller_link.h
 * @brief   主从链路层: 0xA5 帧壳 + 0x0302/0x0309 + UART 921600 DMA-Idle 流式解析
 ******************************************************************************
 * @note    帧壳照抄往年 custom_controller/protocol.c:
 *          0xA5 | len(2,LE) | seq | CRC8 | cmd_id(2,LE) | data[30] | CRC16(2,LE) = 39B
 *          校验换本仓库 crc_8/crc_16(init 0x00/0xFFFF), 两端同源自洽, 与旧帧不兼容.
 *          载荷: data[0]=标识, [1..24]=6×float32 小端(rad), [25]=aux, [26..29]保留.
 *          从臂侧接入为后续任务; 回环自检在 Init 内完成(无硬件依赖).
 *          CC_LINK_ENABLE=0 空实现(孪生调参独占 USART1 时).
 */
#pragma once

#include "bsp_usart.h"
#include "main.h"

#ifndef CC_LINK_ENABLE
#define CC_LINK_ENABLE 1          // 0 = 全部函数空实现; robot.cmake 加 CC_LINK_ENABLE=0 关闭
#endif
#define CC_LINK_UART huart1       // C板 USART1 PA9=TX PA10=RX (MC-02 时代为 P10 排针, 同引脚)
#define CC_LINK_BAUD 921600u      // CubeMX 默认 115200, 此处提频(照 grab_twin 先例)
#define CC_LINK_TX_PERIOD_MS 33u  // 30Hz 上行
#define CC_LINK_NJ 6u
#define CC_LINK_STALE_MS 300u     // 新鲜度阈值(往年同款), 供 RUN 撤力退化

#define CC_LINK_CMD_MASTER 0x0302  // 主→从: q_master + aux(bit0 夹爪)
#define CC_LINK_CMD_SLAVE 0x0309   // 从→主: q_slave + aux(下游模式 0键鼠/1力反馈/2半自动)

#define CC_LINK_DATA_LEN 30u   // 见载荷布局
#define CC_LINK_FRAME_LEN 39u  // 7 + 30 + 2

typedef struct
{
    float q[CC_LINK_NJ];  // rad【关节域】
    uint8_t aux;
} CustomControllerLink_Frame_s;

/**
 * @brief 提频 + 注册串口实例 + 回环自检(收帧/CRC/载荷对拍, LOGINFO 报结果).
 *        RobotInit 中调用一次. @return 0=自检失败
 */
uint8_t CustomControllerLinkInit(UART_HandleTypeDef *huart);

/**
 * @brief 限频打包发送一帧主臂状态(q + aux). RobotTask 每周期调用, UART 忙则丢帧.
 */
void CustomControllerLinkTick(const CustomControllerLink_Frame_s *tx);

/**
 * @brief 取最近一帧从臂数据(不判新鲜度), 从未收到过帧返回 0
 */
uint8_t CustomControllerLinkSlaveData(CustomControllerLink_Frame_s *rx);

/**
 * @brief 1 = 收到过从臂帧且在 STALE_MS 内
 */
uint8_t CustomControllerLinkSlaveFresh(void);

/**
 * @brief 回环自检(Init 内已自动调用, 供调试重复触发)
 */
uint8_t CustomControllerLinkSelfTest(void);

/* 调试统计, 非 static: Ozone watch 惯例 */
extern volatile uint32_t cc_link_rx_cnt;
extern volatile uint32_t cc_link_crc_err;
