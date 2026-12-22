/**
 * @file dart_vision.h
 * @brief 视觉链路: 从 USB 虚拟串口收「yaw 角速度」帧, 解析成 deg/s 供 robot.c 仲裁
 *
 * 上位机(PC)每帧发 5 字节: AA | flags | rate(int16, 0.1 deg/s) | CRC8
 *   flags bit0=1 表示本帧有目标; rate 右转为正
 * USB 由 Bsp/usb 的 CDC 承担, 本模块只负责: 注册接收回调 -> 拼包 -> 校验 -> 存下最新指令。
 *
 * @note 解析全部在 USB 接收中断里完成(每次最多 5 字节, 只有查表和 memmove),
 *       任务侧只读快照, 因此不需要额外加锁。
 *
 * 收到一个合法帧后回 1 字节 ACK(0xAC), 上位机用它判断链路是否真的通:
 * 只发不回的链路在 PC 端看不出「串口打开成功」和「下位机在收」的区别。
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/** @brief 注册 USB 接收回调并记下接收缓冲, RobotInit() 里调一次 */
void DartVisionInit(void);

/** @brief 1kHz 任务里调用: 把待发的 ACK 字节发出去(上一次没发完就跳过) */
void DartVisionTask(void);

/**
 * @brief 距上一帧有效帧是否在 timeout_ms 以内
 * @note 用来判断"视觉还在线"。超过时间就应当退回遥控, 不能继续用旧指令。
 */
bool DartVisionLinked(uint32_t timeout_ms);

/** @brief 最近一帧的 yaw 角速度指令 (deg/s, 右转为正); 没收到过就是 0 */
float DartVisionYawRate(void);

/** @brief 最近一帧的 flags bit0: 上位机是否报告"看到目标" */
bool DartVisionHasTarget(void);

/** @brief 累计收到的有效帧数, 调试/日志用 */
uint32_t DartVisionFrames(void);
