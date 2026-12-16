/**
 * @file referee_protocol.h
 * @author Zicheng Wang
 * @version 1.0
 * @date 2026-12-16
 *
 * @copyright Copyright (c) HNU YueLu EC 2026 all rights reserved
 *
 */

#ifndef referee_protocol_H
#define referee_protocol_H

#include "stdint.h"

/****************************宏定义部分****************************/

#define REFEREE_SOF 0xA5 // 起始字节,协议固定为0xA5
#define Robot_Red 0
#define Robot_Blue 1
#define Communicate_Data_LEN 5 // 本队 0x0200 的约定，收发两端须一致，最多 112 字节

#pragma pack(1)

/****************************通信协议格式****************************/

/* 通信协议格式偏移，枚举类型,代替#define声明 */
typedef enum
{
    FRAME_HEADER_Offset = 0,
    CMD_ID_Offset = 5,
    DATA_Offset = 7,
} JudgeFrameOffset_e;

/* 通信协议长度 */
typedef enum
{
    LEN_HEADER = 5, // 帧头长
    LEN_CMDID = 2,  // 命令码长度
    LEN_TAIL = 2,   // 帧尾CRC16

    LEN_CRC8 = 4, // 帧头CRC8校验长度=帧头+数据长+包序号
    Interactive_Data_LEN_Head = 6,
    Interactive_Data_LEN_Max = 112, // 不含交互头
} JudgeFrameLength_e;

/****************************帧头****************************/

/* 帧头偏移 */
typedef enum
{
    SOF = 0,         // 起始位
    DATA_LENGTH = 1, // 帧内数据长度,根据这个来获取数据长度
    SEQ = 3,         // 包序号
    CRC8 = 4         // CRC8
} FrameHeaderOffset_e;

/* 帧头定义 */
typedef struct
{
    uint8_t SOF;
    uint16_t DataLength;
    uint8_t Seq;
    uint8_t CRC8;
} xFrameHeader;

/****************************cmd_id命令码说明****************************/

/* 外层命令码。0x0301 的子命令在 Interactive_Data_ID_e 中定义。 */
typedef enum
{
    ID_game_state = 0x0001,                // 比赛状态数据
    ID_game_result = 0x0002,               // 比赛结果数据
    ID_game_robot_survivors = 0x0003,      // 比赛机器人血量数据
    ID_event_data = 0x0101,                // 场地事件数据
    ID_supply_projectile_action = 0x0102,  // 场地补给站动作标识数据
    ID_supply_projectile_booking = 0x0103, // 场地补给站预约子弹数据
    ID_referee_warning = 0x0104,           // 裁判系统警告

    ID_game_robot_state = 0x0201,      // 机器人状态数据
    ID_power_heat_data = 0x0202,       // 实时功率热量数据
    ID_game_robot_pos = 0x0203,        // 机器人位置数据
    ID_buff_musk = 0x0204,             // 机器人增益数据
    ID_robot_hurt = 0x0206,            // 伤害状态数据
    ID_shoot_data = 0x0207,            // 实时射击数据
    ID_projectile_allowance = 0x0208,  // 允许发弹量
    ID_RFID_info = 0x0209,             // RFID 信息
    ID_ground_robot_position = 0x020B, // 己方地面机器人位置
    ID_radar_mark_data = 0x020C,       // 雷达标记状态
    ID_sentry_info = 0x020D,           // 哨兵自主决策信息
    ID_radar_info = 0x020E,            // 雷达自主决策信息

    ID_student_interactive = 0x0301, // UI、队内消息和自主决策
    ID_map_command = 0x0303,         // 选手端小地图消息
    ID_map_robot_data = 0x0305,      // 雷达小地图显示
    ID_map_path = 0x0307,            // 路径显示
    ID_custom_info = 0x0308,         // 选手端自定义文本
    ID_terminal_tx = 0x0310,         // 独立图传链路，机器人发给自定义终端
    ID_terminal_rx = 0x0311,         // 自定义终端发给机器人
} CmdID_e;

/* 数据段长度，单位字节，不含帧头、命令码和 CRC16。 */
typedef enum
{
    LEN_game_state = 11,              // 0x0001
    LEN_game_result = 1,              // 0x0002
    LEN_game_robot_HP = 24,           // 0x0003
    LEN_event_data = 8,               // 0x0101
    LEN_supply_projectile_action = 4, // 0x0102
    LEN_referee_warning = 3,          // 0x0104

    LEN_game_robot_state = 17,      // 0x0201
    LEN_power_heat_data = 14,       // 0x0202
    LEN_game_robot_pos = 12,        // 0x0203
    LEN_buff_musk = 7,              // 0x0204
    LEN_robot_hurt = 7,             // 0x0206
    LEN_shoot_data = 7,             // 0x0207
    LEN_projectile_allowance = 8,   // 0x0208
    LEN_RFID_info = 6,              // 0x0209
    LEN_ground_robot_position = 40, // 0x020B
    LEN_radar_mark_data = 2,        // 0x020C
    LEN_sentry_info = 14,           // 0x020D
    LEN_radar_info = 8,             // 0x020E

    LEN_receive_data = Interactive_Data_LEN_Head + Communicate_Data_LEN, // 本队 0x0301 / 0x0200

    LEN_map_command = 12,    // 0x0303
    LEN_map_robot_data = 48, // 0x0305
    LEN_map_path = 105,      // 0x0307
    LEN_custom_info = 34,    // 0x0308
    LEN_terminal_tx = 300,   // 0x0310
    LEN_terminal_rx = 60,    // 0x0311
} JudgeDataLength_e;

/****************************接收数据的详细说明****************************/

/* ID: 0x0001  Byte:  11    比赛状态数据 */
typedef struct
{
    uint8_t game_type : 4;
    uint8_t game_progress : 4;
    uint16_t stage_remain_time;
    uint64_t SyncTimeStamp;
} ext_game_state_t;

/* ID: 0x0002  Byte:  1    比赛结果数据 */
typedef struct
{
    uint8_t winner;
} ext_game_result_t;

/* ID: 0x0003  Byte:  24    比赛机器人血量数据 */
typedef struct
{
    uint16_t ally_1_robot_HP;
    uint16_t reserved;
    uint16_t ally_3_robot_HP;
    uint16_t ally_4_robot_HP;
    int16_t damage_difference; // 己方总伤害减去对方总伤害
    uint16_t ally_7_robot_HP;
    uint16_t outpost_R_HP; // R/B 按开局时的红蓝方位置区分
    uint16_t ally_base_HP;
    uint16_t outpost_B_HP;
    uint16_t enemy_base_HP;
    uint16_t ally_control_degree;
    uint16_t enemy_control_degree;
} ext_game_robot_HP_t;

/* ID: 0x0101  Byte: 8    场地事件数据（表 1-9，成对区域按 R、B 排列） */
typedef struct
{
    // bit 0 补给区，1~4 能量机关，5~10 堡垒，11~16 基地，17 制高点，
    // 18~21 中央高地，22~27 前哨增益点，28~31 前哨阵地控制状态。
    uint32_t event_type;
    // bit 0~3 基地阵地控制状态，4~15 最近命中事件，16~27 RMUL 控制区。
    uint32_t event_type_2;
} ext_event_data_t;

/* ID: 0x0102  Byte:  3    场地补给站动作标识数据 */
typedef struct
{
    uint8_t supply_projectile_id;
    uint8_t supply_robot_id;
    uint8_t supply_projectile_step;
    uint8_t supply_projectile_num;
} ext_supply_projectile_action_t;

/* ID: 0x0104  Byte:  3    裁判警告数据 */
typedef struct
{
    uint8_t level;
    uint8_t offending_robot_id;
    uint8_t count;
} ext_referee_warning_t;

/* ID: 0X0201  Byte: 17    机器人状态数据 */
typedef struct
{
    uint8_t robot_id;                            // 本机器人ID
    uint8_t robot_level;                         // 机器人等级
    uint16_t current_HP;                         // 机器人当前血量
    uint16_t maximum_HP;                         // 机器人血量上限
    uint16_t shooter_barrel_cooling_value;       // 机器人射击热量每秒冷却值
    uint16_t shooter_barrel_heat_limit;          // 机器人射击热量上限
    uint16_t chassis_power_limit;                // 机器人底盘功率上限
    float bullet_speed_limit;                    // 弹速初速限速
    uint8_t power_management_gimbal_output : 1;  // bit 0：gimbal口输出，0为无输出，1为 24V输出
    uint8_t power_management_chassis_output : 1; // bit 1：chassis口输出，0为无输出，1为24V输出
    uint8_t power_management_shooter_output : 1; // bit 2：shooter口输出，0为无输出，1为24V输出
} ext_game_robot_state_t;

/* ID: 0X0202  Byte: 14    实时功率热量数据 */
typedef struct
{
    uint16_t reserved_1;               // 保留位
    uint16_t reserved_2;               // 保留位
    float reserved_3;                  // 保留位
    uint16_t buffer_energy;            // 缓冲能量
    uint16_t shooter_17mm_barrel_heat; // 17 mm 热量
    uint16_t shooter_42mm_barrel_heat; // 42 mm 热量
} ext_power_heat_data_t;

/* ID: 0x0203  Byte: 12    机器人位置数据 */
typedef struct
{
    float x;
    float y;
    float angle; // 角度单位为度,正北为零。
} ext_game_robot_pos_t;

/* ID: 0x0204  Byte:  7    机器人增益数据 */
typedef struct
{
    uint8_t recovery_buff;      // 机器人回血增益（百分比，值为10表示每秒恢复血量上限的10%）
    uint16_t cooling_buff;      // 机器人射击热量冷却增益具体值（直接值，值为x表示热量冷却增加x/s）
    uint8_t defence_buff;       // 机器人防御增益（百分比，值为50表示50%防御增益）
    uint8_t vulnerability_buff; // 机器人负防御增益（百分比，值为30表示-30%防御增益）
    uint16_t attack_buff;       // 机器人攻击增益（百分比，值为50表示50%攻击增益）
} ext_buff_musk_t;

/* ID: 0x0206  Byte: 7    伤害状态数据 */
typedef struct
{
    uint8_t armor_id : 4;
    uint8_t hurt_type : 4; // 0 命中，1 装甲模块离线，2 超级电容管理模块离线，5 撞击
    uint16_t hit_sequence;
    int16_t hit_position_x; // mm
    int16_t hit_position_y; // mm
} ext_robot_hurt_t;

/* ID: 0x0207  Byte:  7    实时射击数据 */
typedef struct
{
    uint8_t bullet_type;         // 类型值 1 对应 17 mm，2 对应 42 mm
    uint8_t shooter_id;          // 发射机构ID：1： 17mm发射机构 2：保留位 3：42mm发射机构
    uint8_t launching_frequency; // 弹丸射速（单位：Hz）
    float initial_speed;         // 弹丸初速度（单位：m/s）
} ext_shoot_data_t;

/* ID: 0x0208  Byte:  8    允许发弹量 */
typedef struct
{
    uint16_t projectile_allowance_17mm;     // 机器人自身拥有的17mm弹丸允许发弹量
    uint16_t projectile_allowance_42mm;     // 42mm弹丸允许发弹量
    uint16_t remaining_gold_coin;           // 剩余金币数量
    uint16_t projectile_allowance_fortress; // 堡垒增益点提供的储备17mm弹丸允许发弹量；该值与机器人是否实际占领堡垒无关
} ext_projectile_allowance_t;

/* ID: 0x0209  Byte: 6    RFID 模块状态（表 1-19，赛外为零） */
typedef struct
{
    // bit 0~10 场地增益点，11~13 RMUL 控制区，14~21 地形跨越，22~30 己方隧道。
    uint32_t rfid_status;
    uint16_t rfid_status_2; // bit 0~8 对方隧道
} ext_rfid_status_t;

/* 0x020B，表 1-21。坐标单位 m，2、5 号占位也要计入 40 字节。 */
typedef struct
{
    float ally_1_x;
    float ally_1_y;
    float reserved_2[2];
    float ally_3_x;
    float ally_3_y;
    float ally_4_x;
    float ally_4_y;
    float reserved_5[2];
} ext_ground_robot_position_t;

/* 0x020C，表 1-22。低 6 位和高 6 位分别为两队的标记位图。 */
typedef struct
{
    uint16_t mark_progress; // bit 0~5 对方，6~11 己方，12~15 保留
} ext_radar_mark_data_t;

/* ID: 0x020D  Byte: 14   哨兵自主决策信息同步 */
typedef struct
{
    uint32_t sentry_info;
    uint16_t sentry_info_2; // bit 12~13 基础姿态，14 可激活，15 强化姿态
    uint64_t sentry_info_3; // 字节 0~2、4~6 为普通、强化姿态剩余秒数，3、7 保留
} ext_sentry_info_t;

/* ID: 0x020E  Byte: 8    雷达自主决策信息同步 */
typedef struct
{
    uint8_t radar_info;        // bit 0~1 双倍易伤机会，2 生效，3~4 加密等级，5 可修改密钥
    uint8_t radar_info_2;      // bit 0 加固生效，1~3 剩余加固机会
    uint16_t fortify_center_x; // mm
    uint16_t fortify_center_y; // mm
    uint16_t fortify_radius;   // mm
} ext_radar_info_t;

/****************************机器人交互数据****************************/
/* 0x0301 共用 6 字节交互头，所有子 ID 合计上行不超过 30 Hz。 */
typedef struct
{
    uint16_t data_cmd_id;
    uint16_t sender_ID;
    uint16_t receiver_ID;
} ext_student_interactive_header_data_t;

/* 机器人id */
typedef enum
{
    // 红方机器人ID
    RobotID_RHero = 1,
    // 2 号保留
    RobotID_RStandard1 = 3,
    RobotID_RStandard2 = 4,
    RobotID_RStandard3 = 5,
    RobotID_RAerial = 6,
    RobotID_RSentry = 7,
    RobotID_RRadar = 9,
    // 蓝方机器人ID
    RobotID_BHero = 101,
    // 102 号保留
    RobotID_BStandard1 = 103,
    RobotID_BStandard2 = 104,
    RobotID_BStandard3 = 105,
    RobotID_BAerial = 106,
    RobotID_BSentry = 107,
    RobotID_BRadar = 109,

    Referee_Server_ID = 0x8080, // 附录二，哨兵和雷达的自主决策发往裁判服务器
} Robot_ID_e;

/* 交互数据ID */
typedef enum
{
    UI_Data_ID_Del = 0x0100,
    UI_Data_ID_Draw1 = 0x0101,
    UI_Data_ID_Draw2 = 0x0102,
    UI_Data_ID_Draw5 = 0x0103,
    UI_Data_ID_Draw7 = 0x0104,
    UI_Data_ID_DrawChar = 0x0110,
    Sentry_Data_ID = 0x0120,
    Radar_Data_ID = 0x0121,

    Communicate_Data_ID = 0x0200, // 本队自定义消息
} Interactive_Data_ID_e;

/* 交互内容长度，不含 6 字节交互头 */
typedef enum
{
    UI_Operate_LEN_Del = 2,
    UI_Operate_LEN_PerDraw = 15,
    UI_Operate_LEN_DrawChar = 15 + 30,
    Sentry_Data_LEN = 4,
    Radar_Data_LEN = 13,
} Interactive_Data_Length_e;

/* 表 1-33。上行姿态值为 1～6，反馈的 0x020D 将基础姿态和强化标志分开。 */
typedef enum
{
    SENTRY_POSE_UNKNOWN = 0,
    OFFENSE_POSE = 1,
    DEFENSE_POSE = 2,
    MOBILITY_POSE = 3,
    ENHANCED_OFFENSE_POSE = 4,
    ENHANCED_DEFENSE_POSE = 5,
    ENHANCED_MOBILITY_POSE = 6,
} Sentry_Mode_e;

/* 表 1-34，两个计数是相互独立的局内累计值。 */
typedef struct
{
    uint8_t radar_cmd;         // +0
    uint8_t password_cmd;      // +1，无操作为 0，更新己方密钥为 1
    uint8_t password[6];       // +2，6 个 ASCII 字母或数字，无结束符
    uint8_t armor_fortify_cmd; // +8
    uint16_t fortify_center_x; // +9，mm
    uint16_t fortify_center_y; // +11，mm
} Radar_Cmd_t;

/****************************自定义交互数据****************************/
/*
    学生机器人间通信 cmd_id 0x0301，内容 ID:0x0200~0x02FF
    自定义交互数据 机器人间通信：0x0301。
    本队 0x0200 使用固定长度，其余子 ID 单独约定。
*/
// 自定义交互数据协议，可更改，更改后需要修改最上方宏定义数据长度的值
typedef struct
{
    uint8_t data[Communicate_Data_LEN];
} robot_interactive_data_t;

// 机器人交互信息_接收
typedef struct
{
    ext_student_interactive_header_data_t datahead;
    robot_interactive_data_t Data; // 数据段
} Communicate_ReceiveData_t;

/****************************小地图交互数据****************************/

/* 0x0303，表 1-35。同一条消息会被服务器多次下发。 */
typedef struct
{
    float target_position_x; // m
    float target_position_y; // m
    uint8_t cmd_keyboard;
    uint8_t target_robot_id;
    uint16_t cmd_source;
} ext_map_command_t;

/* 0x0305，表 1-36。每队依次放 1、3、4、7 号，2、5 号的位置留空。 */
typedef struct
{
    uint16_t x_cm;
    uint16_t y_cm;
} MapPoint_t;

typedef struct
{
    MapPoint_t robot_1;
    MapPoint_t reserved_2;
    MapPoint_t robot_3;
    MapPoint_t robot_4;
    MapPoint_t reserved_5;
    MapPoint_t robot_7;
} MapTeam_t;

typedef struct
{
    MapTeam_t opponent;
    MapTeam_t ally;
} ext_map_robot_data_t;

/* 0x0307，表 1-37。起点加 49 组增量，先放全部 X 再放全部 Y，单位 dm。 */
typedef struct
{
    uint8_t intention;
    uint16_t start_position_x;
    uint16_t start_position_y;
    int8_t delta_x[49];
    int8_t delta_y[49];
    uint16_t sender_id; // 由 referee 层填写
} ext_map_path_t;

/* 0x0308，表 1-38。STM32 小端，30 字节最多容纳 15 个 UTF-16 码元。 */
typedef struct
{
    uint16_t sender_id;
    uint16_t receiver_id;
    uint16_t text[15];
} ext_custom_info_t;

/****************************UI交互数据****************************/

/* 图形数据 */
typedef struct
{
    uint8_t graphic_name[3];
    uint32_t operate_tpye : 3;
    uint32_t graphic_tpye : 3;
    uint32_t layer : 4;
    uint32_t color : 4;
    uint32_t start_angle : 9;
    uint32_t end_angle : 9;
    uint32_t width : 10;
    uint32_t start_x : 11;
    uint32_t start_y : 11;
    uint32_t radius : 10;
    uint32_t end_x : 11;
    uint32_t end_y : 11;
} Graph_Data_t;

typedef struct
{
    Graph_Data_t Graph_Control;
    uint8_t show_Data[30];
} String_Data_t; // 打印字符串数据

/* 删除操作 */
typedef enum
{
    UI_Data_Del_NoOperate = 0,
    UI_Data_Del_Layer = 1,
    UI_Data_Del_ALL = 2, // 删除全部图层，后面的参数已经不重要了。
} UI_Delete_Operate_e;

/* 图形配置参数__图形操作 */
typedef enum
{
    UI_Graph_ADD = 1,
    UI_Graph_Change = 2,
    UI_Graph_Del = 3,
} UI_Graph_Operate_e;

/* 图形配置参数__图形类型 */
typedef enum
{
    UI_Graph_Line = 0,      // 直线
    UI_Graph_Rectangle = 1, // 矩形
    UI_Graph_Circle = 2,    // 整圆
    UI_Graph_Ellipse = 3,   // 椭圆
    UI_Graph_Arc = 4,       // 圆弧
    UI_Graph_Float = 5,     // 浮点型
    UI_Graph_Int = 6,       // 整形
    UI_Graph_Char = 7,      // 字符型

} UI_Graph_Type_e;

/* 图形配置参数__图形颜色 */
typedef enum
{
    UI_Color_Main = 0, // 红蓝主色
    UI_Color_Yellow = 1,
    UI_Color_Green = 2,
    UI_Color_Orange = 3,
    UI_Color_Purplish_red = 4, // 紫红色
    UI_Color_Pink = 5,
    UI_Color_Cyan = 6, // 青色
    UI_Color_Black = 7,
    UI_Color_White = 8,

} UI_Graph_Color_e;

#pragma pack()

#endif
