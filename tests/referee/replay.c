// 主机回放只接管时间和 HAL 边界，收发都走项目本身的代码。
#include "daemon.h"
#include "referee_UI.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static UART_HandleTypeDef uart = {.gState = HAL_UART_STATE_READY};
static referee_info_t *info;
static uint32_t now_ms;
static uint8_t *rx;
static uint8_t *dma;
static uint8_t sent[127];
static uint16_t sent_len;
static uint8_t seq;
static HAL_StatusTypeDef dma_result = HAL_OK;

uint32_t HAL_GetTick(void)
{
    return now_ms;
}

void HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *port, uint8_t *buf, uint16_t size)
{
    assert(port == &uart && size == 255);
    rx = buf;
}

HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *port, uint8_t *buf, uint16_t size)
{
    assert(port == &uart && !dma && size <= sizeof(sent));
    if (dma_result != HAL_OK)
        return dma_result;

    port->gState = HAL_UART_STATE_BUSY_TX;
    dma = buf;
    sent_len = size;
    memcpy(sent, buf, size);
    return HAL_OK;
}

// 独立按位计算，避免用被测查表函数同时产生期望值。
static uint16_t Crc(const uint8_t *data, int n, uint16_t crc, uint16_t polynomial)
{
    for (int i = 0; i < n; ++i)
    {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit)
            crc = (crc >> 1) ^ ((crc & 1) ? polynomial : 0);
    }
    return crc;
}

static uint16_t Read16(const uint8_t *p)
{
    return p[0] | (p[1] << 8);
}

static int MakeFrame(uint8_t *frame, uint16_t id, const void *data, int n)
{
    static uint8_t rx_seq;
    uint8_t header[] = {0xa5, n, n >> 8, rx_seq++, 0, id, id >> 8};
    memcpy(frame, header, 7);
    frame[4] = Crc(frame, 4, 0xff, 0x8c);
    memcpy(frame + 7, data, n);
    uint16_t crc = Crc(frame, n + 7, 0xffff, 0x8408);
    frame[n + 7] = crc;
    frame[n + 8] = crc >> 8;
    return n + 9;
}

static void Receive(const uint8_t *bytes, uint16_t n)
{
    assert(n <= 255);
    memcpy(rx, bytes, n);
    HAL_UARTEx_RxEventCallback(&uart, n);
}

static void SetRobot(uint8_t id)
{
    uint8_t frame[26], state[17] = {id};
    Receive(frame, MakeFrame(frame, 0x0201, state, 17));
    assert(info->referee_id.Robot_ID == id);
}

static void ExpectTx(uint32_t elapsed, uint16_t cmd_id, uint16_t size)
{
    now_ms += elapsed;
    RefereeTxTask();
    assert(dma && sent_len == size && sent[0] == 0xa5);
    assert(Read16(sent + 1) == size - 9 && sent[3] == seq && Read16(sent + 5) == cmd_id);
    assert(Crc(sent, 4, 0xff, 0x8c) == sent[4]);
    assert(Crc(sent, size - 2, 0xffff, 0x8408) == Read16(sent + size - 2));
    ++seq;
}

static void FinishTx(void)
{
    assert(dma && memcmp(dma, sent, sent_len) == 0);
    dma = NULL;
    uart.gState = HAL_UART_STATE_READY;
}

static void TestFirstFrame(void)
{
    SetRobot(7);
    ext_map_path_t path = {.intention = 3, .delta_x = {-2}, .delta_y = {5}};
    assert(RefereeSendPath(&path));
    ExpectTx(0, 0x0307, 114); // 第一次发送恰好在 tick 0
    assert(sent[12] == 0xfe && sent[61] == 5 && Read16(sent + 110) == 7);
    FinishTx();
    assert(RefereeSendPath(&path));
    now_ms = 999;
    RefereeTxTask();
    assert(!dma);
    ExpectTx(1, 0x0307, 114);
    FinishTx();
}

static void TestReceive(void)
{
    uint8_t frames[381], body[118] = {0};
    float position[10] = {1, 2, 0, 0, 3, 4, 5, 6, 0, 0};
    int n = MakeFrame(frames, 0x020b, position, 40);
    n += MakeFrame(frames + n, 0x020c, (uint8_t[]){0x15, 0x08}, 2);
    for (int split = 1; split < n; ++split)
    {
        ++now_ms;
        Receive(frames, split);
        Receive(frames + split, n - split);
        assert(info->updated_ms.ground_robot_position == now_ms && info->updated_ms.radar_mark_data == now_ms);
        assert(info->GroundRobotPosition.ally_3_x == 3 && info->RadarMarkData.mark_progress == 0x0815);
    }

    // 错长度、坏帧头和坏帧尾都不应刷新数据，也不能丢掉随后正确的结果帧。
    ++now_ms;
    n = MakeFrame(frames, 0x020c, body, 1);
    n += MakeFrame(frames + n, 0x020c, body, 2);
    frames[n - 7] ^= 1;
    n += MakeFrame(frames + n, 0x020c, body, 2);
    frames[n - 1] ^= 1;
    n += MakeFrame(frames + n, 2, (uint8_t[]){2}, 1);
    Receive(frames, n);
    assert(info->updated_ms.radar_mark_data == now_ms - 1 && info->GameResult.winner == 2);

    // 最大残包 126 字节，再接满 255 字节。
    for (int i = 0; i < 3; ++i)
        MakeFrame(frames + 127 * i, 0x0301, body, 118);
    Receive(frames, 126);
    Receive(frames + 126, 255);
    assert(!info->updated_ms.team_message);
}

static void TestUI(void)
{
    SetRobot(3);
    referee_id_t *id = &info->referee_id;
    assert(!UIGraphRefresh(id, 3));
    assert(UIDelete(id, UI_Data_Del_ALL, 0));
    dma_result = HAL_BUSY;
    RefereeTxTask();
    assert(!dma && !RefereeInteractionIdle());

    dma_result = HAL_OK;
    ExpectTx(0, 0x0301, 17);
    assert(Read16(sent + 7) == 0x0100 && Read16(sent + 11) == 0x0103 && sent[13] == 2);
    String_Data_t text = {0};
    UICharDraw(&text, "txt", UI_Graph_ADD, 1, UI_Color_Green, 12, 2, 100, 100, "%040d", 1);
    assert(text.Graph_Control.end_angle == 30);
    for (int i = 0; i < 41; ++i)
        assert(UICharRefresh(id, text));
    memset(&text, 0, sizeof(text));
    now_ms += 34;
    RefereeTxTask(); // 间隔已到但 DMA 未结束，不能动上一帧
    FinishTx();
    for (int i = 0; i < 41; ++i)
    {
        ExpectTx(i ? 34 : 0, 0x0301, 60);
        assert(Read16(sent + 7) == 0x0110 && sent[57] == '0');
        FinishTx();
    }
    assert(RefereeInteractionIdle());
    Graph_Data_t line = {0};
    assert(UIGraphRefresh(id, 7, line, line, line, line, line, line, line));
    ExpectTx(34, 0x0301, 120);
    assert(Read16(sent + 7) == 0x0104);
    FinishTx();
}

static void TestTeamAndServer(void)
{
    robot_interactive_data_t msg = {.data = {1, 2, 3, 4, 5}};
    assert(!RefereeSendTeam(2, &msg) && !RefereeSendTeam(104, &msg));
    assert(RefereeSendTeam(4, &msg));
    now_ms += 33;
    RefereeTxTask();
    assert(!dma);
    ExpectTx(1, 0x0301, 20);
    assert(Read16(sent + 7) == 0x0200 && Read16(sent + 9) == 3 && Read16(sent + 11) == 4);
    FinishTx();
    SetRobot(4);
    Receive(sent, sent_len);
    assert(!memcmp(info->ReceiveData.Data.data, msg.data, 5));

    Sentry_Cmd_t command = {.sentry_mode = ENHANCED_MOBILITY_POSE, .activate_power_rune = 1};
    assert(!RefereeSendSentry(&command));
    SetRobot(107);
    assert(RefereeSendSentry(&command));
    ExpectTx(34, 0x0301, 19);
    assert(Read16(sent + 7) == 0x0120 && Read16(sent + 11) == 0x8080);
    assert(!memcmp(sent + 13, (uint8_t[]){0, 0, 0xc0, 1}, 4));
    FinishTx();

    SetRobot(9);
    Radar_Cmd_t radar = {.armor_fortify_cmd = 1, .fortify_center_x = 600, .fortify_center_y = 800};
    assert(RefereeSendRadar(&radar));
    ExpectTx(34, 0x0301, 28);
    assert(Read16(sent + 7) == 0x0121 && Read16(sent + 11) == 0x8080);
    assert(sent[21] == 1 && Read16(sent + 22) == 600 && Read16(sent + 24) == 800);
    FinishTx();
}

static void TestMap(void)
{
    uint8_t frame[21], body[12] = {0};
    Receive(frame, MakeFrame(frame, 0x0303, body, 12));
    ++now_ms;
    Receive(frame, MakeFrame(frame, 0x0303, body, 12));
    assert(info->map_revision == 1 && info->updated_ms.map_command == now_ms);
    body[10] = 6;
    Receive(frame, MakeFrame(frame, 0x0303, body, 12));
    assert(info->map_revision == 2);

    ext_map_robot_data_t map = {.ally.robot_7 = {10, 20}};
    assert(RefereeSendMap(&map));
    ExpectTx(0, 0x0305, 57);
    map.ally.robot_7.x_cm = 30;
    assert(RefereeSendMap(&map));
    FinishTx();
    assert(RefereeSendText(0x0103, (uint16_t[]){0x4e2d, 0x6587}, 2));
    ExpectTx(10, 0x0308, 43);
    assert(!memcmp(sent + 11, (uint8_t[]){0x2d, 0x4e, 0x87, 0x65, 0, 0}, 6));
    FinishTx();
    ExpectTx(190, 0x0305, 57);
    assert(Read16(sent + 51) == 30);
    FinishTx();

    // 换车或断线前排队的内容不能在重新上线后发出。
    assert(RefereeSendMap(&map));
    SetRobot(4);
    now_ms += 200;
    RefereeTxTask();
    assert(!dma && UIDelete(&info->referee_id, UI_Data_Del_ALL, 0));
    for (int i = 0; i < 31; ++i)
        DaemonTask();
    assert(!info->referee_id.Robot_ID);
    SetRobot(4);
    RefereeTxTask();
    assert(!dma && RefereeInteractionIdle());
}

static void TestTerminal(void)
{
    uint8_t buf[309], payload[300] = {1}, output[60] = {0};
    assert(!RefereePackTerminal(buf, 308, 7, payload));
    assert(RefereePackTerminal(buf, 309, 7, payload) == 309);
    assert(Read16(buf + 1) == 300 && buf[3] == 7 && Read16(buf + 5) == 0x0310);
    assert(Crc(buf, 307, 0xffff, 0x8408) == Read16(buf + 307));
    MakeFrame(buf, 0x0311, payload, 60);
    for (int i = 0; i < 69; ++i)
    {
        assert(!RefereeUnpackTerminal(buf, i, output));
        buf[i] ^= 1;
        assert(!RefereeUnpackTerminal(buf, 69, output) && !output[0]);
        buf[i] ^= 1;
    }
    assert(RefereeUnpackTerminal(buf, 69, output) && !memcmp(output, payload, 60));
}

int main(void)
{
    RefereeTxTask();
    info = RefereeInit(&uart);
    TestFirstFrame();
    TestReceive();
    TestUI();
    TestTeamAndServer();
    TestMap();
    TestTerminal();
    puts("PASS referee: RX, UI, DMA, team, server, map, terminal");
    return 0;
}
