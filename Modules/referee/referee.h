#pragma once

#include "FreeRTOS.h"
#include "bsp_usart.h"
#include "referee_protocol.h"
#include "usart.h"

#pragma pack(1)
typedef struct
{
    uint8_t Robot_Color; // 机器人颜色
    uint16_t Robot_ID;   // 本机器人ID
    uint16_t Client_ID;  // 本机器人对应的客户端ID
} referee_id_t;
#pragma pack()

// 各协议数据段分别按字节打包，汇总结构只在本地使用，保持计数器自然对齐。
typedef struct
{
    referee_id_t referee_id;

    xFrameHeader FrameHeader; // 接收到的帧头信息
    uint16_t CmdID;
    ext_game_state_t GameState;                      // 0x0001
    ext_game_result_t GameResult;                    // 0x0002
    ext_game_robot_HP_t GameRobotHP;                 // 0x0003
    ext_event_data_t EventData;                      // 0x0101
    ext_referee_warning_t RefereeWarning;            // 0x0104
    ext_game_robot_state_t GameRobotState;           // 0x0201
    ext_power_heat_data_t PowerHeatData;             // 0x0202
    ext_game_robot_pos_t GameRobotPos;               // 0x0203
    ext_buff_t Buff;                                 // 0x0204
    ext_robot_hurt_t RobotHurt;                      // 0x0206
    ext_shoot_data_t ShootData;                      // 0x0207
    ext_projectile_allowance_t ProjectileAllowance;  // 0x0208
    ext_rfid_status_t RFIDStatus;                    // 0x0209
    ext_ground_robot_position_t GroundRobotPosition; // 0x020B
    ext_radar_mark_data_t RadarMarkData;             // 0x020C
    ext_sentry_info_t SentryInfo;                    // 0x020D
    ext_radar_info_t RadarInfo;                      // 0x020E
    Communicate_ReceiveData_t ReceiveData;           // 0x0301 / 0x0200
    ext_map_command_t MapCommand;                    // 0x0303

    volatile uint32_t map_revision; // 首包或内容变化才加一，重复下发不触发新事件
} referee_info_t;

// 应用层按字段填写，线上 4 字节指令由 RefereeSendSentry 打包。
typedef struct
{
    Sentry_Mode_e sentry_mode;       // 设置哨兵目标姿态
    uint8_t confirm_respawn;         // 免费复活请求
    uint8_t confirm_instant_respawn; // 买活请求
    uint16_t projectile_amount;      // 本局补血点累计兑换的允许发弹量，每次提交累计值
    uint8_t projectile_req_cnt;      // 本局远程兑换允许发弹量的请求次数，每次新请求加 1
    uint8_t hp_req_cnt;              // 本局累计远程兑换血量请求次数，每次新请求加 1
    uint8_t activate_power_rune;     // 发送开启能量机关请求
} Sentry_Cmd_t;

// RobotInit 中注册一次裁判串口。重复调用返回同一个实例，不会改绑串口。
referee_info_t *RefereeInit(UART_HandleTypeDef *referee_usart_handle);

// 只取本地数据地址，不启动串口。未收到本机 0x0201 时，referee_id.Robot_ID 为 0。
referee_info_t *GetReferee(void);

// 0x020D：将基础姿态和强化标志合成 1～6，未获得有效姿态时返回 SENTRY_POSE_UNKNOWN。
Sentry_Mode_e RefereeSentryMode(const ext_sentry_info_t *info);
uint8_t RefereeSentrySeconds(const ext_sentry_info_t *info, Sentry_Mode_e mode);

// 发送接口在 RobotTask 中调用。返回 1 表示内容已复制，0 表示未接收，均不等待串口。
// 0x0301 / 0x0200：receiver 传己方机器人 ID，发送者取自最近的 0x0201。
uint8_t RefereeSendTeam(uint16_t receiver, const robot_interactive_data_t *data);

// 发送给比赛服务器。应用按本局的请求次数填写，重新提交相同请求不要增加计数。
uint8_t RefereeSendSentry(const Sentry_Cmd_t *cmd);
uint8_t RefereeSendRadar(const Radar_Cmd_t *cmd);

// 0x0305，最高 5 Hz。雷达向己方所有选手端发送机器人位置，坐标单位 cm。
uint8_t RefereeSendMap(const ext_map_robot_data_t *map);

// 0x0307，最高 1 Hz。哨兵或半自动机器人向对应操作手显示规划路线，起点和增量单位均为 dm。
uint8_t RefereeSendPath(const ext_map_path_t *path);

// 0x0308，最高 3 Hz。向己方任意选手端发文字通知，client_id 填选手端 ID。
// units 为 UTF-16 码元数，最多 15 个。上条通知仍待发送时返回 0。
uint8_t RefereeSendText(uint16_t client_id, const uint16_t *text, uint16_t units);

// 供 referee_UI.c 发送绘图内容，业务层使用 UIDelete、UIGraphRefresh、UICharRefresh。
uint8_t RefereeSendUI(const referee_id_t *id, uint16_t sub_id, const void *data, uint16_t len);

// 上一批 0x0301 已全部交给 DMA 时返回 1，供 UI 决定是否开始下一批绘图。
uint8_t RefereeInteractionIdle(void);

// 由现有机器人任务在 RobotTask() 之后调用，每轮最多启动一帧 DMA。
void RefereeTxTask(void);

// 独立图传链路仅编解码。调用方管理串口、序号和频率，不能走常规链路的 127 字节缓冲区。
// 0x0310 传入完整的 300 字节内容，返回整帧长度 309，输出空间不足返回 0。
uint16_t RefereePackTerminal(uint8_t *frame, uint16_t capacity, uint8_t seq, const uint8_t data[LEN_terminal_tx]);
// 0x0311 传入收齐的一帧，校验成功后复制 60 字节内容并返回 1，失败时不改 data。
uint8_t RefereeUnpackTerminal(uint8_t *frame, uint16_t len, uint8_t data[LEN_terminal_rx]);
