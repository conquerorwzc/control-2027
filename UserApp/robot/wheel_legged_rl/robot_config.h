#pragma once

#include "chassis.h"
#define CHASSIS_IMU_INIT_CONFIG                                      \
{                                                               \
.flag = 1,                                                  \
.offset_flag = 0, /* 启动时静止，在线标定陀螺仪零偏。 */       \
.scale = {1.0f, 1.0f, 1.0f},                                 \
/* TODO：核对安装角，使修正后的坐标为 x前、y左、z上。 */      \
.Yaw = 0.0f,                                                \
.Pitch = 0.0f,                                              \
.Roll = 0.0f,                                               \
/* 暂不做杆臂补偿；TODO：测量后填写，单位 m。 */              \
.CenterOffset = {0.0f, 0.0f, 0.0f},                          \
}