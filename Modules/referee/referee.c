/**
 * @file referee.c
 * @author Zicheng Wang
 * @brief 裁判系统常规链路。串口回调拆帧，机器人任务提交和发送数据。
 * @version 1.0
 * @date 2026-12-16
 *
 * @copyright Copyright (c) 2026
 *
 */

#include "referee.h"

#include "bsp_log.h"
#include "bsp_usart.h"
#include "crc_func.h"
#include "daemon.h"
#include "message_buffer.h"
#include "string.h"

#define RE_RX_BUFFER_SIZE 255u // 裁判系统接收缓冲区大小

static USARTInstance *referee_usart_instance; // 裁判系统串口实例
static DaemonInstance *referee_daemon;        // 裁判系统守护进程
static referee_info_t referee_info;           // 裁判系统数据

// 一次回调最多带来 255 字节，之前还可能剩下差一个字节才收齐的半包。
enum
{
    kMaxDataLength = Interactive_Data_LEN_Head + Interactive_Data_LEN_Max,
    kMaxFrameLength = DATA_Offset + kMaxDataLength + LEN_TAIL,
};
static uint8_t rx_buffer[RE_RX_BUFFER_SIZE + kMaxFrameLength - 1];
static uint16_t pending_len;
static volatile uint8_t reset_tx; // 换车或掉线时通知机器人任务丢弃旧身份的待发数据

static uint8_t IsTeamRobot(uint16_t id, uint16_t team_base)
{
    // 红蓝机器人编号相差 100，两方的 2 号均为保留位。
    return id == team_base + 1 || (id >= team_base + 3 && id <= team_base + 9);
}

static uint8_t SameTeam(uint16_t self, uint16_t other)
{
    uint16_t team_base = self >= 100 ? 100 : 0;
    return IsTeamRobot(self, team_base) && IsTeamRobot(other, team_base);
}

// 附录二：只有 1、3～6 号有对应选手端。哨兵和雷达没有自己的选手端。
static uint16_t ClientID(uint16_t robot_id)
{
    uint16_t number = robot_id >= 100 ? robot_id - 100 : robot_id;
    return (number == 1 || (number >= 3 && number <= 6)) ? 0x0100 + robot_id : 0;
}

static void UpdateRobotID(uint16_t self)
{
    referee_id_t *id = &referee_info.referee_id;
    if (id->Robot_ID == self)
        return;

    id->Robot_ID = self;
    id->Robot_Color = self >= 100 ? Robot_Blue : Robot_Red;
    id->Client_ID = ClientID(self);
    reset_tx = 1;
}

static uint8_t IsTeamMessage(const uint8_t *data)
{
    ext_student_interactive_header_data_t header;
    memcpy(&header, data, sizeof(header));
    uint16_t self = referee_info.referee_id.Robot_ID;
    return header.data_cmd_id == Communicate_Data_ID && header.receiver_ID == self && SameTeam(self, header.sender_ID);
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
    case ID_game_robot_HP:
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
    case ID_buff:
        target = &referee_info.Buff;
        expected_len = LEN_buff;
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
    case ID_ground_robot_position:
        target = &referee_info.GroundRobotPosition;
        expected_len = LEN_ground_robot_position;
        break;
    case ID_radar_mark_data:
        target = &referee_info.RadarMarkData;
        expected_len = LEN_radar_mark_data;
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
    case ID_map_command:
        target = &referee_info.MapCommand;
        expected_len = LEN_map_command;
        break;
    default:
        return;
    }

    if (data_len != expected_len)
        return;

    // 0x0301 共用外层命令码，长度匹配后还要确认子 ID 和收发双方。
    if (cmd_id == ID_student_interactive && !IsTeamMessage(data))
        return;

    // 0x0303 没有点击序号。比较完整内容（含来源），不能用每次都会变的帧序号去重。
    uint8_t map_changed =
        cmd_id == ID_map_command && (!referee_info.map_revision || memcmp(target, data, expected_len) != 0);
    memcpy(target, data, expected_len);
    if (map_changed)
        ++referee_info.map_revision;
    if (cmd_id == ID_game_robot_state)
        UpdateRobotID(referee_info.GameRobotState.robot_id);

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
    memcpy(rx_buffer + pending_len, buff, size);
    uint16_t total = pending_len + size;
    uint16_t offset = 0; // 下一个待检查的字节在 rx_buffer 中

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
        offset += frame_len; // 当前帧完整有效，直接移到下一帧的起点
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
static void RefereeLostCallback(void *arg)
{
    pending_len = 0;
    UpdateRobotID(0);
    USARTServiceInit(referee_usart_instance);
    LOGWARNING("[rm_ref] lost referee data");
}

referee_info_t *RefereeInit(UART_HandleTypeDef *referee_usart_handle)
{
    if (referee_usart_instance != NULL)
        return &referee_info;

    USART_Init_Config_s conf = {
        .module_callback = RefereeRxCallback,
        .usart_handle = referee_usart_handle,
        .recv_buff_size = RE_RX_BUFFER_SIZE,
    };
    referee_usart_instance = USARTRegister(&conf);

    Daemon_Init_Config_s daemon_conf = {
        .callback = RefereeLostCallback,
        .owner_id = referee_usart_instance,
        .reload_count = 30, // 守护任务每 10 ms 执行一次
    };
    referee_daemon = DaemonRegister(&daemon_conf);
    return &referee_info;
}

referee_info_t *GetReferee(void)
{
    return &referee_info;
}

// 0x020D 表 1-23。裁判系统分开发送基础姿态和强化标志，应用层统一用 1～6 表示。
Sentry_Mode_e RefereeSentryMode(const ext_sentry_info_t *info)
{
    uint16_t state = info->sentry_info_2;
    // 右移 12 位后只取最低两位，得到原来的 bit 12～13。0 表示还没有有效姿态。
    uint8_t base = (state >> 12) & 0x03;
    if (!base)
        return SENTRY_POSE_UNKNOWN;

    // bit 15 为 1 时，同一姿态的强化编号比普通编号大 3。例如普通移动为 3，强化移动为 6。
    return (state & (1u << 15)) ? base + 3 : base;
}

// 查询指定姿态的剩余秒数。无效编号也返回 0，不能仅凭秒数判断当前姿态。
uint8_t RefereeSentrySeconds(const ext_sentry_info_t *info, Sentry_Mode_e mode)
{
    if (mode < OFFENSE_POSE || mode > ENHANCED_MOBILITY_POSE)
        return 0;

    // sentry_info_3 从低字节开始排列，字节 3 和 7 保留，所以只有普通姿态要减 1。
    // 姿态编号    1  2  3  -  4  5  6  -
    // 字节下标    0  1  2  3  4  5  6  7
    uint8_t index = mode <= MOBILITY_POSE ? mode - 1 : mode;
    // 每个计时值占 8 位。右移后，强转为 uint8_t 只保留最低 8 位。
    return (uint8_t)(info->sentry_info_3 >> (8 * index));
}

// 表 1-5 按外层命令码限频，各自记录上一次成功启动 DMA 的时间。len 为 0 表示没有待发数据。
typedef struct
{
    uint32_t last_ms;
    uint8_t sent_once; // 开机时和第一次恰好发在 tick 0 时，last_ms 都为 0
    uint8_t len;       // 常规链路数据段最长 118 字节
    uint8_t data[kMaxDataLength];
} PendingFrame;

static MessageBufferHandle_t interaction_queue; // 0x0301 按提交顺序排队，保证先画图形再修改
static PendingFrame interaction_tx;             // 0x0301 从队列取出的当前一帧，包含 UI、队内消息或自主决策
static PendingFrame map_tx;                     // 0x0305 小地图上的机器人位置，待发时只保留最新坐标
static PendingFrame path_tx;                    // 0x0307 小地图上的规划路线，待发时只保留最新路线
static PendingFrame text_tx;                    // 0x0308 发给选手端的文字通知，上条未发出时拒绝覆盖

// 队列只在机器人任务里读写。串口中断和守护任务只置位 reset_tx。
static void ResetTxIfNeeded(void)
{
    if (!reset_tx)
        return;

    reset_tx = 0;
    interaction_tx.len = 0;
    map_tx.len = 0;
    path_tx.len = 0;
    text_tx.len = 0;
    if (interaction_queue != NULL)
        xMessageBufferReset(interaction_queue);
}

static uint8_t QueueInteraction(uint16_t sub_id, uint16_t sender, uint16_t receiver, const void *data, uint16_t len)
{
    ResetTxIfNeeded();
    if (!referee_usart_instance || sender != referee_info.referee_id.Robot_ID || len > Interactive_Data_LEN_Max)
        return 0;

    // 两套 UI 全量重绘均约 40 帧。按变长消息保存，避免每个图形都占满 127 字节。
    static StaticMessageBuffer_t queue;
    static uint8_t storage[2560];
    if (interaction_queue == NULL)
        interaction_queue = xMessageBufferCreateStatic(sizeof(storage), storage, &queue);

    ext_student_interactive_header_data_t header = {
        .data_cmd_id = sub_id,
        .sender_ID = sender,
        .receiver_ID = receiver,
    };
    uint8_t body[kMaxDataLength];
    memcpy(body, &header, Interactive_Data_LEN_Head);
    memcpy(body + Interactive_Data_LEN_Head, data, len);
    return xMessageBufferSend(interaction_queue, body, Interactive_Data_LEN_Head + len, 0) != 0;
}

uint8_t RefereeSendTeam(uint16_t receiver, const robot_interactive_data_t *data)
{
    uint16_t self = referee_info.referee_id.Robot_ID;
    if (!SameTeam(self, receiver))
        return 0;

    return QueueInteraction(Communicate_Data_ID, self, receiver, data, Communicate_Data_LEN);
}

// 0x0301 / 0x0120，表 1-33。将应用层各字段拼成 4 字节的比赛服务器请求。
// 返回 1 仅表示已入队，实际发送由 RefereeTxTask 调度。
uint8_t RefereeSendSentry(const Sentry_Cmd_t *cmd)
{
    uint16_t self = referee_info.referee_id.Robot_ID;
    if (self != RobotID_RSentry && self != RobotID_BSentry)
        return 0;
    // 兑换量占 11 位，两个远程兑换计数各占 4 位，超出字段范围会覆盖相邻字段。
    if (cmd->sentry_mode < OFFENSE_POSE || cmd->sentry_mode > ENHANCED_MOBILITY_POSE || cmd->projectile_amount > 2047 ||
        cmd->projectile_req_cnt > 15 || cmd->hp_req_cnt > 15)
        return 0;

    // 单比特标志先用 != 0 归一为 0 或 1。各字段左移到起始位后，用 |= 合并到同一个字中。
    // bit 25～31 为保留位，保持为 0。
    uint32_t word = (cmd->confirm_respawn != 0);                // bit 0     确认复活
    word |= (uint32_t)(cmd->confirm_instant_respawn != 0) << 1; // bit 1     确认立即复活
    word |= (uint32_t)cmd->projectile_amount << 2;              // bit 2～12  补血点累计兑换量
    word |= (uint32_t)cmd->projectile_req_cnt << 13;            // bit 13～16 远程弹量兑换请求次数
    word |= (uint32_t)cmd->hp_req_cnt << 17;                    // bit 17～20 本局累计血量请求次数
    word |= (uint32_t)cmd->sentry_mode << 21;                   // bit 21～23 姿态编号 1～6
    word |= (uint32_t)(cmd->activate_power_rune != 0) << 24;    // bit 24    确认激活能量机关
    return QueueInteraction(Sentry_Data_ID, self, Referee_Server_ID, &word, Sentry_Data_LEN);
}

// 0x0301 / 0x0121，表 1-34。Radar_Cmd_t 已按协议顺序紧凑排列，13 字节可直接入队。
// 两个局内计数由应用分别维护，重复提交同一请求时沿用原值。
uint8_t RefereeSendRadar(const Radar_Cmd_t *cmd)
{
    uint16_t self = referee_info.referee_id.Robot_ID;
    if (self != RobotID_RRadar && self != RobotID_BRadar)
        return 0;

    // 这里只支持 0（无操作）和 1（更新己方密钥）。
    if (cmd->password_cmd > 1)
        return 0;

    // 只清理发送副本，避免无操作时带出旧密钥，也保留调用方原来的内容。
    Radar_Cmd_t content = *cmd;
    if (!content.password_cmd)
        memset(content.password, 0, sizeof(content.password));
    // 返回 1 表示队列已复制 content 的内容，后续发送不依赖这个局部变量。
    return QueueInteraction(Radar_Data_ID, self, Referee_Server_ID, &content, Radar_Data_LEN);
}

uint8_t RefereeSendUI(const referee_id_t *id, uint16_t sub_id, const void *data, uint16_t len)
{
    uint16_t self = referee_info.referee_id.Robot_ID;
    if (id->Robot_ID != self || !id->Client_ID)
        return 0;

    // 只有雷达能画到其他己方选手端。字符绘制限本机选手端（表 1-32）。
    if (self == RobotID_RRadar || self == RobotID_BRadar)
    {
        uint16_t robot = id->Client_ID - 0x0100;
        if (sub_id == UI_Data_ID_DrawChar || !SameTeam(self, robot) || ClientID(robot) != id->Client_ID)
            return 0;
    }
    else if (id->Client_ID != ClientID(self))
        return 0;

    return QueueInteraction(sub_id, self, id->Client_ID, data, len);
}

uint8_t RefereeSendMap(const ext_map_robot_data_t *map)
{
    ResetTxIfNeeded();
    uint16_t self = referee_info.referee_id.Robot_ID;
    if (self != RobotID_RRadar && self != RobotID_BRadar)
        return 0;

    ext_map_robot_data_t content = *map;
    content.opponent.reserved_2 = content.opponent.reserved_5 = (MapPoint_t){0};
    content.ally.reserved_2 = content.ally.reserved_5 = (MapPoint_t){0};
    memcpy(map_tx.data, &content, LEN_map_robot_data);
    map_tx.len = LEN_map_robot_data;
    return 1;
}

uint8_t RefereeSendPath(const ext_map_path_t *path)
{
    ResetTxIfNeeded();
    uint16_t self = referee_info.referee_id.Robot_ID;
    if (self != RobotID_RSentry && self != RobotID_BSentry && !ClientID(self))
        return 0;

    ext_map_path_t content = *path;
    content.sender_id = self;
    memcpy(path_tx.data, &content, LEN_map_path);
    path_tx.len = LEN_map_path;
    return 1;
}

uint8_t RefereeSendText(uint16_t client_id, const uint16_t *text, uint16_t units)
{
    ResetTxIfNeeded();
    uint16_t self = referee_info.referee_id.Robot_ID;
    uint16_t receiver = client_id - 0x0100;
    if (text_tx.len || units > 15 || !SameTeam(self, receiver) || ClientID(receiver) != client_id)
        return 0;

    ext_custom_info_t content = {.sender_id = self, .receiver_id = client_id};
    if (units)
        memcpy(content.text, text, units * sizeof(uint16_t));
    memcpy(text_tx.data, &content, LEN_custom_info);
    text_tx.len = LEN_custom_info;
    return 1;
}

// 常规和图传链路共用外层帧格式，各自维护缓冲区和序号。
static uint16_t PackFrame(uint8_t *frame, uint8_t seq, uint16_t cmd_id, const uint8_t *data, uint16_t len)
{
    uint16_t frame_len = DATA_Offset + len + LEN_TAIL;
    frame[SOF] = REFEREE_SOF;
    frame[DATA_LENGTH] = len;
    frame[DATA_LENGTH + 1] = len >> 8;
    frame[SEQ] = seq;
    append_CRC8_check_sum(frame, LEN_HEADER);
    frame[CMD_ID_Offset] = cmd_id;
    frame[CMD_ID_Offset + 1] = cmd_id >> 8;
    memcpy(frame + DATA_Offset, data, len);
    append_CRC16_check_sum(frame, frame_len);
    return frame_len;
}

uint16_t RefereePackTerminal(uint8_t *frame, uint16_t capacity, uint8_t seq, const uint8_t data[LEN_terminal_tx])
{
    if (capacity < DATA_Offset + LEN_terminal_tx + LEN_TAIL)
        return 0;
    return PackFrame(frame, seq, ID_terminal_tx, data, LEN_terminal_tx);
}

uint8_t RefereeUnpackTerminal(uint8_t *frame, uint16_t len, uint8_t data[LEN_terminal_rx])
{
    if (len != DATA_Offset + LEN_terminal_rx + LEN_TAIL || frame[SOF] != REFEREE_SOF)
        return 0;

    uint16_t data_len = frame[DATA_LENGTH] | (frame[DATA_LENGTH + 1] << 8);
    uint16_t cmd_id = frame[CMD_ID_Offset] | (frame[CMD_ID_Offset + 1] << 8);
    if (data_len != LEN_terminal_rx || cmd_id != ID_terminal_rx || !verify_CRC8_check_sum(frame, LEN_HEADER) ||
        !verify_CRC16_check_sum(frame, len))
        return 0;

    memcpy(data, frame + DATA_Offset, LEN_terminal_rx);
    return 1;
}

// 无待发数据或未到发送间隔时返回 0，让调度器继续检查下一类消息。
// 尝试启动 DMA 后返回 1，结束本轮调度。只有 HAL_OK 才推进帧序号并重新计时。
static uint8_t TrySend(PendingFrame *tx, uint16_t cmd_id, uint32_t period_ms, uint32_t now)
{
    if (!tx->len || (tx->sent_once && now - tx->last_ms < period_ms))
        return 0;

    // DMA 独占此缓冲区，任务已确认串口空闲才会组下一帧。
    static uint8_t seq;
    static uint8_t frame[kMaxFrameLength] __attribute__((aligned(32)));
    uint16_t frame_len = PackFrame(frame, seq, cmd_id, tx->data, tx->len);

#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    if (SCB->CCR & SCB_CCR_DC_Msk)
        SCB_CleanDCache_by_Addr((uint32_t *)frame, frame_len);
#endif
    HAL_StatusTypeDef status = USARTSend(referee_usart_instance, frame, frame_len, USART_TRANSFER_DMA);

    if (status == HAL_BUSY)
        return 1;

    // BUSY时保留原帧。ERROR时清空丢弃当前帧，避免同一帧反复失败堵住后续消息。
    tx->len = 0;

    if (status == HAL_OK)
    {
        ++seq;
        tx->sent_once = 1;
        tx->last_ms = HAL_GetTick();
    }

    return 1;
}

uint8_t RefereeInteractionIdle(void)
{
    return interaction_tx.len == 0 && (interaction_queue == NULL || xMessageBufferIsEmpty(interaction_queue));
}

void RefereeTxTask(void)
{
    if (!referee_usart_instance)
        return;

    ResetTxIfNeeded();
    if (!USARTIsReady(referee_usart_instance))
        return;

    // 0x0301 按提交顺序发送。上次返回 HAL_BUSY 时仍有待发帧，不能取下一条覆盖它。
    if (!interaction_tx.len && interaction_queue && !xMessageBufferIsEmpty(interaction_queue))
        interaction_tx.len = xMessageBufferReceive(interaction_queue, interaction_tx.data, kMaxDataLength, 0);

    // 表 1-5 按外层命令码分别限频。最短间隔取 1000 / 频率上限并向上取整，单位 ms。
    // UI 文字走 0x0301 / 0x0110，与图形、队内消息和自主决策共享 30 Hz。
    // 0x0308 的文字通知单独限 3 Hz。四类消息共用一个串口，每轮最多尝试发送一帧。
    uint32_t now = HAL_GetTick();
    if (TrySend(&interaction_tx, ID_student_interactive, 34, now)) // 交互消息合计 30 Hz
        return;
    if (TrySend(&map_tx, ID_map_robot_data, 200, now)) // 小地图位置 5 Hz
        return;
    if (TrySend(&path_tx, ID_map_path, 1000, now)) // 小地图路线 1 Hz
        return;
    TrySend(&text_tx, ID_custom_info, 334, now); // 选手端文字通知 3 Hz
}
