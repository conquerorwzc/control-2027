/**
 ******************************************************************************
 * @file    custom_controller_link.c
 * @brief   主从链路层实现 (说明见 custom_controller_link.h)
 ******************************************************************************
 */
#include "custom_controller_link.h"

volatile uint32_t cc_link_rx_cnt = 0;
volatile uint32_t cc_link_crc_err = 0;

#if CC_LINK_ENABLE

#include "bsp_log.h"
#include "crc16.h"
#include "crc8.h"
#include "memory.h"

#define FRAME_START 0xA5u
#define PAYLOAD_TAG_MASTER 0x20u
#define PAYLOAD_TAG_SLAVE 0x30u

static USARTInstance *link_usart;
static uint8_t seq = 0x00;

/* 接收流式缓存: ISR 逐段投喂, 缓存内重同步/校验/提取 */
#define CACHE_SIZE 128u
static uint8_t cache[CACHE_SIZE];
static uint16_t cache_len = 0;

/* 从臂最近一帧: ISR 栈上组包后整块搬运, 主循环不会读到半帧 */
static CustomControllerLink_Frame_s slave_rx;
static uint8_t slave_rx_valid = 0;
static uint32_t slave_rx_tick = 0;

/**
 * @brief 帧壳打包: 0xA5|len|seq|CRC8(header前4B)|cmd(LE)|data[30]|CRC16(前37B,LE)
 */
static uint16_t LinkPack(uint16_t cmd_id, const uint8_t data[CC_LINK_DATA_LEN], uint8_t out[CC_LINK_FRAME_LEN])
{
    out[0] = FRAME_START;
    out[1] = CC_LINK_DATA_LEN & 0xFF;
    out[2] = 0x00;
    out[3] = seq++;
    out[4] = crc_8(out, 4);
    out[5] = (uint8_t)(cmd_id & 0xFF);
    out[6] = (uint8_t)(cmd_id >> 8);
    memcpy(&out[7], data, CC_LINK_DATA_LEN);
    uint16_t crc = crc_16(out, 7 + CC_LINK_DATA_LEN);
    out[37] = (uint8_t)(crc & 0xFF);
    out[38] = (uint8_t)(crc >> 8);
    return CC_LINK_FRAME_LEN;
}

/**
 * @brief 载荷填充: [0]=标识, [1..24]=6×float32 LE, [25]=aux, [26..29]=0
 * @note  Cortex-M 小端, float 原生布局直接 memcpy
 */
static void PayloadFill(uint8_t data[CC_LINK_DATA_LEN], uint8_t tag, const float q[CC_LINK_NJ], uint8_t aux)
{
    memset(data, 0, CC_LINK_DATA_LEN);
    data[0] = tag;
    for (uint8_t i = 0; i < CC_LINK_NJ; i++)
        memcpy(&data[1 + i * 4], &q[i], 4);
    data[25] = aux;
}

/**
 * @brief 39B 候选帧校验(帧头/长度/CRC8/CRC16), 通过返回 1
 */
static uint8_t LinkTryParse(const uint8_t *frame)
{
    if (frame[0] != FRAME_START) return 0;
    if (frame[1] != (CC_LINK_DATA_LEN & 0xFF) || frame[2] != 0x00) return 0;
    if (crc_8(frame, 4) != frame[4]) return 0;
    uint16_t crc = (uint16_t)(frame[37] | (frame[38] << 8));
    return crc_16(frame, 7 + CC_LINK_DATA_LEN) == crc;
}

/**
 * @brief 逐字节入缓存; 凑满一帧即校验: 失败滑 1 字节重同步(0xA5 开头才计 CRC 错),
 *        成功提取载荷并整帧弹出
 */
static void CacheFeed(const uint8_t *bytes, uint16_t len)
{
    while (len--)
    {
        if (cache_len >= CACHE_SIZE)  // 滑窗兜底: 总线异常时丢最老字节
        {
            memmove(cache, cache + 1, CACHE_SIZE - 1);
            cache_len = CACHE_SIZE - 1;
        }
        cache[cache_len++] = *bytes++;

        if (cache_len < CC_LINK_FRAME_LEN) continue;
        if (!LinkTryParse(cache))
        {
            if (cache[0] == FRAME_START) cc_link_crc_err++;
            memmove(cache, cache + 1, cache_len - 1);
            cache_len--;
            continue;
        }

        uint16_t cmd = (uint16_t)(cache[5] | (cache[6] << 8));
        if (cmd == CC_LINK_CMD_SLAVE)
        {
            CustomControllerLink_Frame_s rx;
            for (uint8_t i = 0; i < CC_LINK_NJ; i++)
                memcpy(&rx.q[i], &cache[8 + i * 4], 4);  // data[1..24] → 帧偏移 8..31
            rx.aux = cache[7 + 25];
            slave_rx = rx;
            slave_rx_valid = 1;
            slave_rx_tick = HAL_GetTick();
            cc_link_rx_cnt++;
        }
        else if (cmd == CC_LINK_CMD_MASTER)
        {
            cc_link_rx_cnt++;  // 仅回环自检路径会收到
        }

        memmove(cache, cache + CC_LINK_FRAME_LEN, cache_len - CC_LINK_FRAME_LEN);
        cache_len -= CC_LINK_FRAME_LEN;
    }
}

/**
 * @brief bsp_usart DMA/Idle 事件回调(无参): buff 每轮清零重启, 新字节恒从 recv_buff[0] 起
 */
static void LinkRxCallback(void)
{
    USARTInstance *inst = link_usart;
    uint16_t remain = (uint16_t)__HAL_DMA_GET_COUNTER(inst->usart_handle->hdmarx);
    if (remain > inst->recv_buff_size) return;
    uint16_t rx_len = inst->recv_buff_size - remain;
    if (rx_len == 0) return;
    CacheFeed(inst->recv_buff, rx_len);
}

uint8_t CustomControllerLinkInit(UART_HandleTypeDef *huart)
{
    huart->Init.BaudRate = CC_LINK_BAUD;
    HAL_UART_Init(huart);
    USART_Init_Config_s config = {
        .usart_handle = huart,
        .recv_buff_size = 64,  // > 一帧 39B, 留粘包余量
        .module_callback = LinkRxCallback,
    };
    link_usart = USARTRegister(&config);
    return CustomControllerLinkSelfTest();
}

uint8_t CustomControllerLinkSelfTest(void)
{
    cc_link_rx_cnt = 0;
    cc_link_crc_err = 0;
    cache_len = 0;

    // 好帧: 必须收下且载荷对拍
    static const float q_expect[CC_LINK_NJ] = {0.1f, -0.2f, 0.3f, -0.4f, 0.5f, -0.6f};
    uint8_t data[CC_LINK_DATA_LEN], frame[CC_LINK_FRAME_LEN];
    PayloadFill(data, PAYLOAD_TAG_SLAVE, q_expect, 0x01);
    LinkPack(CC_LINK_CMD_SLAVE, data, frame);
    CacheFeed(frame, CC_LINK_FRAME_LEN);

    uint8_t ok = (cc_link_rx_cnt == 1) && (cc_link_crc_err == 0);
    CustomControllerLink_Frame_s rx;
    ok = ok && CustomControllerLinkSlaveData(&rx) && (rx.aux == 0x01);
    for (uint8_t i = 0; i < CC_LINK_NJ && ok; i++)
        if (rx.q[i] != q_expect[i]) ok = 0;

    // 坏帧: 翻转载载荷一字节, 必须只产生 CRC 错误计数
    frame[8] ^= 0xFF;
    CacheFeed(frame, CC_LINK_FRAME_LEN);
    ok = ok && (cc_link_crc_err >= 1) && (cc_link_rx_cnt == 1);

    cc_link_rx_cnt = 0;
    cc_link_crc_err = 0;
    cache_len = 0;
    LOGINFO("[custom_controller_link] selftest %s", ok ? "PASS" : "FAIL");
    return ok;
}

void CustomControllerLinkTick(const CustomControllerLink_Frame_s *tx)
{
    static uint32_t last_tick;
    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - last_tick) < CC_LINK_TX_PERIOD_MS) return;
    last_tick = now;  // 不补发积压
    if (link_usart == NULL) return;
    if (link_usart->usart_handle->gState != HAL_UART_STATE_READY) return;  // DMA 在途, 丢帧不积压

    uint8_t data[CC_LINK_DATA_LEN], frame[CC_LINK_FRAME_LEN];
    PayloadFill(data, PAYLOAD_TAG_MASTER, tx->q, tx->aux);
    LinkPack(CC_LINK_CMD_MASTER, data, frame);
    USARTSend(link_usart, frame, CC_LINK_FRAME_LEN, USART_TRANSFER_DMA);
}

uint8_t CustomControllerLinkSlaveData(CustomControllerLink_Frame_s *rx)
{
    if (!slave_rx_valid || rx == NULL) return 0;
    *rx = slave_rx;
    return 1;
}

uint8_t CustomControllerLinkSlaveFresh(void)
{
    return slave_rx_valid && ((uint32_t)(HAL_GetTick() - slave_rx_tick) <= CC_LINK_STALE_MS);
}

#else  // CC_LINK_ENABLE == 0

uint8_t CustomControllerLinkInit(UART_HandleTypeDef *huart) { (void)huart; return 1; }
void CustomControllerLinkTick(const CustomControllerLink_Frame_s *tx) { (void)tx; }
uint8_t CustomControllerLinkSlaveData(CustomControllerLink_Frame_s *rx) { (void)rx; return 0; }
uint8_t CustomControllerLinkSlaveFresh(void) { return 0; }
uint8_t CustomControllerLinkSelfTest(void) { return 1; }

#endif  // CC_LINK_ENABLE
