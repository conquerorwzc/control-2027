#pragma once
#include "chassis.h"

void RlVofaInit(void);
void RlVofaPolicy(const ChassisInstance *c);
void RlVofaOff(void);
void RlVofaImu(const INS_t *imu, uint32_t sample_us);
