#pragma once

#include "launcher_control.h"
#include "launcher_layout.h"
#include "shoot.h"

// C620 的 CAN 电流指令范围，速度环和最终输出共用。
static const float kC620CurrentLimit = 16384.0f;

// 上电、重连和故障恢复后，必须先在仅云台档回中并等三轮停稳。
void BenchFrictionInit(ShootInstance *instance, const Shoot_Param_s *param);
uint8_t BenchFrictionReady(const LauncherControl *control);
uint8_t BenchFrictionFinish(void);
