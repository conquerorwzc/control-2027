#pragma once
typedef struct
{
    float command[4];       // vx、vy、wz、站高，单位 m/s、m/s、rad/s、m
    float gyro_rad_s[3];    // 车体系 x、y、z 角速度
    float gravity_b[3];     // 车体系单位重力，直立时 [0, 0, -1]
    float hip_delta_rad[4];// 四髋实际角减默认角，左前、左后、右前、右后
    float velocity_rad_s[6];// 左前、左后、左轮、右前、右后、右轮
} PolicyState;
void ChassisInit(void);
void ChassisTask(void);
