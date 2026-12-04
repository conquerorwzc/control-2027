#pragma once
#include "chassis.h"

void RlVofaInit(unsigned baud);
void RlVofaTick(const ChassisInstance *chassis, uint32_t start_us, uint32_t done_us);
