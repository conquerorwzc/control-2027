#pragma once

#include "shoot.h"

// C620 的 CAN 电流指令范围，速度环和最终输出共用。
#define BENCH_C620_CURRENT_LIMIT 16384.0f

// 仅供三摩擦轮台架使用。上电、重连和故障恢复后，必须先确认全停档。
void BenchFrictionInit(ShootInstance *instance, const Shoot_Param_s *param);
uint8_t BenchFrictionReady(uint8_t rc_online, uint8_t left_switch);
uint8_t BenchFrictionFinish(void);
