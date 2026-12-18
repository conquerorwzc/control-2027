#ifndef MASTER_PROCESS_H
#define MASTER_PROCESS_H

#include "bsp_usart.h"
#include "ins_task.h"
#include "seasky_protocol.h"

#define VISION_RECV_SIZE 38u // ID 1~4 齐全时的长度，只有 ID 1、2 时为 18 字节
#define VISION_SEND_SIZE 36u

#pragma pack(1)
// typedef enum
// {
//   NO_FIRE = 0,
//   AUTO_FIRE = 1,
//   AUTO_AIM = 2
// } Fire_Mode_e;
//
// typedef enum
// {
//   NO_TARGET = 0,
//   TARGET_CONVERGING = 1,
//   READY_TO_FIRE = 2
// } Target_State_e;
//
// typedef enum
// {
//   NO_TARGET_NUM = 0,
//   HERO1 = 1,
//   ENGINEER2 = 2,
//   INFANTRY3 = 3,
//   INFANTRY4 = 4,
//   INFANTRY5 = 5,
//   OUTPOST = 6,
//   SENTRY = 7,
//   BASE = 8
// } Target_Type_e;

typedef struct
{
  float yaw;
  float pitch;
} Gimbal_Receive_s;

typedef struct
{
  int fire_flag;
} Shoot_Receive_s;

/* 目标角速度：视觉给出的目标运动速度，用于云台速度前馈（单位 度/秒）。 */
typedef struct
{
  float yaw_vel;
  float pitch_vel;
} Gimbal_Vel_s;

/* 目标角加速度：用于云台力矩前馈（单位 度/秒²）。 */
typedef struct
{
  float yaw_acc;
  float pitch_acc;
} Gimbal_Acc_s;

typedef struct
{
  Gimbal_Receive_s gimbal_receive;
  Shoot_Receive_s shoot_receive;
  Gimbal_Vel_s gimbal_vel;
  Gimbal_Acc_s gimbal_acc;
} Vision_Receive_s;

typedef struct {
  float yaw;
  float pitch;
  float roll;
  int mode;
  int color;
}Gimbal_Send_s;

typedef struct {
  float bullet_speed;
}Shoot_Send_s;

typedef struct
{
  Gimbal_Send_s gimbal_send;
  Shoot_Send_s shoot_send;
} Vision_Send_s;

// typedef enum
// {
//   COLOR_NONE = 0,
//   COLOR_BLUE = 1,
//   COLOR_RED = 2,
// } Enemy_Color_e;
//
// typedef enum
// {
//   VISION_MODE_AIM = 0,
//   VISION_MODE_SMALL_BUFF = 1,
//   VISION_MODE_BIG_BUFF = 2
// } Work_Mode_e;
//
// typedef enum
// {
//   BULLET_SPEED_NONE = 0,
//   BIG_AMU_10 = 10,
//   SMALL_AMU_15 = 15,
//   BIG_AMU_16 = 16,
//   SMALL_AMU_18 = 18,
//   SMALL_AMU_30 = 30,
// } Bullet_Speed_e;
//
// typedef struct
// {
//   Enemy_Color_e enemy_color;
//   Work_Mode_e work_mode;
//   Bullet_Speed_e bullet_speed;
//
//   float yaw;
//   float pitch;
//   float roll;
// } Vision_Send_s;


#pragma pack()

/**
 * @brief 初始化视觉通信及姿态数据源
 *
 * @param imu_init_config IMU初始化配置
 * @note 裁判系统数据通过VisionSetRefereeData()独立更新。
 */
Vision_Receive_s *VisionInit(IMU_Init_Config_s *imu_init_config);

/* 获取同一帧的视觉数据。没有角度或已超时返回 0，未携带 ID 2 时 fire_flag 为 0。 */
uint8_t VisionReadFrame(Vision_Receive_s *frame);

// /**
//  * @brief 发送视觉数据
//  *
//  */
// void VisionSend();
//
// /**
//  * @brief 设置视觉发送标志位
//  *
//  * @param enemy_color
//  * @param work_mode
//  * @param bullet_speed
//  */
// void VisionSetFlag(Enemy_Color_e enemy_color, Work_Mode_e work_mode, Bullet_Speed_e bullet_speed);
//
// /**
//  * @brief 设置发送数据的姿态部分
//  *
//  * @param yaw
//  * @param pitch
//  */
// void VisionSetAltitude(float yaw, float pitch, float roll);

void InitParam(void);

void VisionSend();

// void navigator_send();

void VisionSetRefereeData(float bullet_speed, uint8_t robot_id);
void VisionSetMode(uint8_t mode);
#endif // !MASTER_PROCESS_H
