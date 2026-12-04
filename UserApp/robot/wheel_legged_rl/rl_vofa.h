#pragma once

#include "chassis.h"

// Optional single-producer UART7 telemetry, 921600 8N1. No calls in RobotInit/RobotTask.
bool RlVofaInit(void);
void RlVofaSend(const ChassisInstance *chassis, uint32_t control_us);
