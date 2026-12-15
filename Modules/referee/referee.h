#pragma once

#include "FreeRTOS.h"
#include "bsp_usart.h"
#include "referee_protocol.h"
#include "usart.h"

#pragma pack(1)
typedef struct {
  uint8_t Robot_Color;         // 机器人颜色
  uint16_t Robot_ID;           // 本机器人ID
  uint16_t Cilent_ID;          // 本机器人对应的客户端ID
  uint16_t Receiver_Robot_ID;  // 机器人车间通信时接收者的ID，必须和本机器人同颜色
} referee_id_t;

// 此结构体包含裁判系统接收数据以及UI绘制与机器人车间通信的相关信息
typedef struct {
  referee_id_t referee_id;

  xFrameHeader FrameHeader;  // 接收到的帧头信息
  uint16_t CmdID;
  ext_game_state_t GameState;             // 0x0001
  ext_game_result_t GameResult;           // 0x0002
  ext_game_robot_HP_t GameRobotHP;        // 0x0003
  ext_event_data_t EventData;             // 0x0101
  ext_referee_warning_t RefereeWarning;   // 0x0104
  ext_game_robot_state_t GameRobotState;  // 0x0201
  ext_power_heat_data_t PowerHeatData;    // 0x0202
  ext_game_robot_pos_t GameRobotPos;      // 0x0203
  ext_buff_musk_t BuffMusk;               // 0x0204
  ext_robot_hurt_t RobotHurt;                      // 0x0206
  ext_shoot_data_t ShootData;                      // 0x0207
  ext_projectile_allowance_t ProjectileAllowance;  // 0x0208
  ext_rfid_status_t RFIDStatus;                    // 0x0209
  ext_ground_robot_position_t GroundRobotPosition; // 0x020B
  ext_radar_mark_data_t RadarMarkData;             // 0x020C
  ext_sentry_info_t SentryInfo;                    // 0x020D
  ext_radar_info_t RadarInfo;                      // 0x020E
  Communicate_ReceiveData_t ReceiveData;           // 0x0301 / 0x0200

  uint8_t init_flag;
} referee_info_t;

#pragma pack()

/**
 * @brief 裁判系统通信初始化,该函数会初始化裁判系统串口,开启中断
 *
 * @param referee_usart_handle 串口handle,C板一般用串口6
 * @return referee_info_t* 返回裁判系统反馈的数据,包括热量/血量/状态等
 */
referee_info_t* RefereeInit(UART_HandleTypeDef* referee_usart_handle);

/**
 * @brief 获取裁判系统数据
 * @return referee_info_t*
 */
referee_info_t* GetReferee(void);

// 发送接口在 RobotTask 中调用。返回 1 表示内容已复制，0 表示未接收，均不等待串口。
// 0x0301 / 0x0200：receiver 传己方机器人 ID，发送者取自最近的 0x0201。
uint8_t RefereeSendTeam(uint16_t receiver, const robot_interactive_data_t *data);

// UI 层只提交子命令和绘图内容，外层帧头、序号和 CRC 由 referee 统一生成。
uint8_t RefereeSendUI(const referee_id_t *id, uint16_t sub_id, const void *data, uint16_t len);

// 上一批 0x0301 已全部交给 DMA 时返回 1，供 UI 决定是否开始下一批绘图。
uint8_t RefereeInteractionIdle(void);

// 由现有机器人任务在 RobotTask() 之后调用，每轮最多启动一帧 DMA。
void RefereeTxTask(void);

