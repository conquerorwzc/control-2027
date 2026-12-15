/**
 * @file rm_referee.C
 * @author kidneygood (you@domain.com)
 * @brief
 * @version 0.1
 * @date 2022-11-18
 *
 * @copyright Copyright (c) 2022
 *
 */

#include "referee.h"

#include "bsp_log.h"
#include "bsp_usart.h"
#include "cmsis_os.h"
#include "crc_func.h"
#include "daemon.h"
#include "string.h"
#include "task.h"

#define RE_RX_BUFFER_SIZE 255u  // 裁判系统接收缓冲区大小

static USARTInstance *referee_usart_instance;  // 裁判系统串口实例
static DaemonInstance *referee_daemon;         // 裁判系统守护进程
static referee_info_t referee_info;            // 裁判系统数据
static uint8_t IsRefereeInit = 0;

// 半包拼接,BSP 回调结束后会清空接收区，保留不足一帧的数据供下一次回调拼接。
enum
{
    kMaxDataLength = Interactive_Data_LEN_Head + Interactive_Data_LEN_Max,
    kMaxFrameLength = DATA_Offset + kMaxDataLength + LEN_TAIL,
};
static uint8_t rx_buffer[RE_RX_BUFFER_SIZE + kMaxFrameLength - 1];
static uint16_t pending_len; //残留数据长度

static uint8_t IsTeamRobot(uint16_t id, uint16_t team_base)
{
    // 红蓝机器人编号相差 100，两方的 2 号均为保留位。
    return id == team_base + 1 || (id >= team_base + 3 && id <= team_base + 9);
}

static uint8_t IsTeamMessage(const uint8_t *data)
{
    ext_student_interactive_header_data_t header;
    memcpy(&header, data, sizeof(header));
    uint16_t self = referee_info.GameRobotState.robot_id;
    uint16_t team_base = self >= 100 ? 100 : 0;
    return header.data_cmd_id == Communicate_Data_ID && header.receiver_ID == self &&
           IsTeamRobot(self, team_base) && IsTeamRobot(header.sender_ID, team_base);
}

static void DecodeRefereeFrame(const uint8_t *frame, uint16_t data_len)
{
    uint16_t cmd_id = frame[CMD_ID_Offset] | (frame[CMD_ID_Offset + 1] << 8);
    const uint8_t *data = frame + DATA_Offset;
    void *target;
    uint16_t expected_len;

    switch (cmd_id)
    {
    case ID_game_state:
        target = &referee_info.GameState;
        expected_len = LEN_game_state;
        break;
    case ID_game_result:
        target = &referee_info.GameResult;
        expected_len = LEN_game_result;
        break;
    case ID_game_robot_survivors:
        target = &referee_info.GameRobotHP;
        expected_len = LEN_game_robot_HP;
        break;
    case ID_event_data:
        target = &referee_info.EventData;
        expected_len = LEN_event_data;
        break;
    case ID_referee_warning:
        target = &referee_info.RefereeWarning;
        expected_len = LEN_referee_warning;
        break;
    case ID_game_robot_state:
        target = &referee_info.GameRobotState;
        expected_len = LEN_game_robot_state;
        break;
    case ID_power_heat_data:
        target = &referee_info.PowerHeatData;
        expected_len = LEN_power_heat_data;
        break;
    case ID_game_robot_pos:
        target = &referee_info.GameRobotPos;
        expected_len = LEN_game_robot_pos;
        break;
    case ID_buff_musk:
        target = &referee_info.BuffMusk;
        expected_len = LEN_buff_musk;
        break;
    case ID_robot_hurt:
        target = &referee_info.RobotHurt;
        expected_len = LEN_robot_hurt;
        break;
    case ID_shoot_data:
        target = &referee_info.ShootData;
        expected_len = LEN_shoot_data;
        break;
    case ID_projectile_allowance:
        target = &referee_info.ProjectileAllowance;
        expected_len = LEN_projectile_allowance;
        break;
    case ID_RFID_info:
        target = &referee_info.RFIDStatus;
        expected_len = LEN_RFID_info;
        break;
    case ID_sentry_info:
        target = &referee_info.SentryInfo;
        expected_len = LEN_sentry_info;
        break;
    case ID_radar_info:
        target = &referee_info.RadarInfo;
        expected_len = LEN_radar_info;
        break;
    case ID_student_interactive:
        target = &referee_info.ReceiveData;
        expected_len = LEN_receive_data;
        break;
    default:
        return;
    }

    if (data_len != expected_len)
        return;

    // 0x0301 共用外层命令码，长度匹配后还要确认子 ID 和收发双方。
    if (cmd_id == ID_student_interactive && !IsTeamMessage(data))
        return;

    memcpy(target, data, expected_len);
    memcpy(&referee_info.FrameHeader, frame, LEN_HEADER);
    referee_info.CmdID = cmd_id;
}

/**
 * @brief 从裁判系统串口数据中逐帧解析，末尾的半包留到下次回调。
 * @param buff 本次串口回调收到的数据
 * @param size 本次实际收到的字节数
 */
static void JudgeReadData(const uint8_t *buff, uint16_t size)
{
    if (size > RE_RX_BUFFER_SIZE)
        return;

    // 拼包：前 pending_len 字节是上次留下的，新数据接在后面。
    memcpy(rx_buffer + pending_len, buff, size);//拼包操作
    uint16_t total = pending_len + size;
    uint16_t offset = 0;  // 下一个待检查的字节在 rx_buffer 中

    // 处理粘包：一次回调可能收到多帧，每解析完一帧就继续找下一帧。
    while (offset < total)
    {
        uint8_t *frame = rx_buffer + offset;
        uint16_t remaining = total - offset;

        // 逐字节找帧头 0xA5。找到后若不足 5 字节，保留这段数据等下次接收。
        if (frame[SOF] != REFEREE_SOF)
        {
            ++offset;
            continue;
        }
        if (remaining < LEN_HEADER)
            break;

        // 帧头中的长度按小端存放，只包含数据段。长度异常或 CRC8 错误时向后挪一字节重找帧头。
        uint16_t data_len = frame[DATA_LENGTH] | (frame[DATA_LENGTH + 1] << 8);
        if (data_len > kMaxDataLength || !verify_CRC8_check_sum(frame, LEN_HEADER))
        {
            ++offset;
            continue;
        }

        // 整帧 = 帧头 5 B + 命令码 2 B + 数据段 + CRC16 2 B。整帧收齐后才能校验。
        uint16_t frame_len = DATA_Offset + data_len + LEN_TAIL;
        if (remaining < frame_len)
            break;

        if (!verify_CRC16_check_sum(frame, frame_len))
        {
            // 帧边界可能有误，只跳过当前字节，避免漏掉后面的有效帧头。
            ++offset;
            continue;
        }

        DaemonReload(referee_daemon);
        DecodeRefereeFrame(frame, data_len);
        offset += frame_len;  // 当前帧完整有效，直接移到下一帧的起点
    }

    // 遇到半包会从上面的 break 退出。把未收齐的部分移到缓冲区开头，供下次拼接。
    pending_len = total - offset;
    if (pending_len && offset)
        memmove(rx_buffer, rx_buffer + offset, pending_len);
}

static void RefereeRxCallback(void)
{
    if (referee_usart_instance != NULL)
        JudgeReadData(referee_usart_instance->recv_buff, referee_usart_instance->recv_len);
}

// 裁判系统丢失回调函数,重新初始化裁判系统串口
static void RefereeLostCallback(void *arg) {
  pending_len = 0;
  USARTServiceInit(referee_usart_instance);
  LOGWARNING("[rm_ref] lost referee data");
}

/* 裁判系统通信初始化 */
referee_info_t *RefereeInit(UART_HandleTypeDef *referee_usart_handle) {
  if (IsRefereeInit==1)
    return &referee_info;
  USART_Init_Config_s conf;
  conf.module_callback = RefereeRxCallback;
  conf.usart_handle = referee_usart_handle;
  conf.recv_buff_size = RE_RX_BUFFER_SIZE;  // mx 255(u8)
  referee_usart_instance = USARTRegister(&conf);

  Daemon_Init_Config_s daemon_conf = {
      .callback = RefereeLostCallback,
      .owner_id = referee_usart_instance,
      .reload_count = 30,  // 0.3s没有收到数据,则认为丢失,重启串口接收
  };
  IsRefereeInit = 1;
  referee_daemon = DaemonRegister(&daemon_conf);

  return &referee_info;
}
//当c板未初始化裁判系统但又需要裁判系统结构体时使用，例如双板通信传输裁判系统数据时
referee_info_t *GetReferee() {
  return &referee_info;
}

/**
 * @brief 裁判系统数据发送函数
 * @param
 */
void RefereeSend(uint8_t *send, uint16_t tx_len) {
  USARTSend(referee_usart_instance, send, tx_len, USART_TRANSFER_DMA);
  osDelay(40);
}

/**
 * @brief 裁判系统数据发送函数
 * @param
 */
void SentrySend(uint8_t *send, uint16_t tx_len) {
  USARTSend(referee_usart_instance, send, tx_len, USART_TRANSFER_DMA);
}
