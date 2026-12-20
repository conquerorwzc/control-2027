#pragma once

#include "master_process.h"

/* 台架独占 USB VCP。返回值仅供观察，控制任务用 BenchVisionReadFrame 读取同帧数据。 */
Vision_Receive_s *BenchVisionInit(float bullet_speed, uint8_t robot_id);
void BenchVisionReset(void);
uint8_t BenchVisionReadFrame(Vision_Receive_s *frame, uint8_t *interrupted);
void BenchVisionSend(const INS_t *attitude, uint8_t mode);
