#pragma once
#include "chassis.h"

void RlVofaInit(void);
void RlVofaPolicy(const ChassisInstance *c, uint32_t read_us);
void RlVofaOff(void);
void RlVofaImu(const INS_t *imu, uint32_t sample_us);

bool RlVofaGuard(const ChassisInstance *c);
