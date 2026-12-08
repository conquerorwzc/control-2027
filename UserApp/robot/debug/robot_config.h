#pragma once

// 逐台测试。型号可选 J4310、J4310M、J4340、J6216P、J6248P、J8009P、H6215。
#define DEBUG_DM_MOTOR_TYPE J4310
#define DEBUG_DM_CAN_ID 0x01U     // 电机的 CAN ID，MIT 模式
#define DEBUG_DM_MASTER_ID 0x00U  // 电机的 Master ID（反馈帧 ID）

// 台架速度环初值，运行中可修改 motor->motor_controller.speed_PID。
#define DEBUG_DM_SPEED_KP 0.2f
#define DEBUG_DM_SPEED_KI 0.1f
#define DEBUG_DM_SPEED_KD 0.0f
#define DEBUG_DM_SPEED_INTEGRAL_LIMIT_NM 0.25f
#define DEBUG_DM_SPEED_OUTPUT_LIMIT_NM 0.5f
