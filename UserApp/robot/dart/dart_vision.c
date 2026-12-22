/**
 * @file dart_vision.c
 * @brief 视觉链路实现: USB CDC 回调 + 5 字节帧解析
 *
 * 帧格式(上位机 my_dart 发, 小端):
 *   [0] 0xAA                    帧头
 *   [1] flags                   bit0 = 1 表示本帧有目标
 *   [2..3] rate int16           单位 10 deg/s, 右转为正
 *   [4] CRC8                    覆盖前 4 字节, 表/初值同 Modules/algorithm/crc_navigator
 *
 * 两个容易踩的点(见 Bsp/usb/bsp_usb.c 与 Hardware/.../usbd_cdc_if.c):
 *   1. USBCallback 的签名是 void(uint16_t), 回调只给长度, 数据在 USBInit() 返回的缓冲里;
 *   2. CDC_Receive_FS() 在回调之前就重新 arm 了同一块缓冲, 所以回调里必须立刻 memcpy 走。
 */
#include "dart_vision.h"

#include <string.h>

#include "bsp_usb.h"
#include "crc_func.h"
#include "main.h"

#define VISION_SOF        0xAA
#define VISION_FLAG_VALID 0x01
#define VISION_FRAME_SIZE 5
#define VISION_RING_SIZE  256   // 正常 60Hz*5B=300B/s, 256 足够吸收一次积压
#define VISION_ACK        0xAC  // 收到一个合法帧后回 1 字节, 上位机据此判断链路是否通

static uint8_t* usb_rx_buf = NULL;          // USBInit() 返回的 2048 字节接收缓冲
static uint8_t  ring[VISION_RING_SIZE];     // 拼包缓冲: USB 一包可能只有半帧
static uint16_t ring_len = 0;               // 只在中断上下文读写, 不需要临界区

static volatile int16_t  last_rate_raw = 0; // 10 deg/s 单位的原始值(中断里不做浮点)
static volatile bool     last_has_target = false;
static volatile uint32_t last_frame_tick = 0;
static volatile uint32_t frame_cnt = 0;
static volatile uint32_t ack_pending = 0;   // 中断里置位, 任务里发 ACK
static uint8_t           ack_byte = VISION_ACK;

/** 从拼包缓冲里尽量多地取出完整帧; 只在 USB 中断里调用 */
static void VisionParse(void) {
  while (ring_len >= VISION_FRAME_SIZE) {
    // crc_func.c 里的 CRC8_INIT 是定义而非头文件里的声明, 这里直接用同一个初值 0xFF
    if (ring[0] != VISION_SOF || get_CRC8_check_sum(ring, 4, 0xFF) != ring[4]) {
      // 错帧只丢 1 字节重新找帧头, 否则会连带丢掉紧跟其后的好帧
      ring_len--;
      memmove(ring, ring + 1, ring_len);
      continue;
    }

    last_has_target = (ring[1] & VISION_FLAG_VALID) != 0;
    // 显式拼 uint16 再转 int16, 避免依赖编译器对有符号右移的处理
    last_rate_raw = (int16_t)((uint16_t)ring[2] | ((uint16_t)ring[3] << 8));
    last_frame_tick = HAL_GetTick();
    frame_cnt++;
    ack_pending = 1;

    ring_len -= VISION_FRAME_SIZE;
    memmove(ring, ring + VISION_FRAME_SIZE, ring_len);
  }
}

/** USB 接收回调(中断上下文): 只做拷贝 + 解析, 不打印、不阻塞 */
static void VisionRxCallback(uint16_t len) {
  if (usb_rx_buf == NULL || len == 0) return;
  if (len > VISION_RING_SIZE) len = VISION_RING_SIZE;

  if ((uint16_t)(ring_len + len) > VISION_RING_SIZE) {
    ring_len = 0;   // 溢出说明一直拼不上帧, 直接重同步
  }
  memcpy(ring + ring_len, usb_rx_buf, len);
  ring_len += len;

  VisionParse();
}

void DartVisionInit(void) {
  USB_Init_Config_s cfg = {
      .tx_cbk = NULL,        // 不需要发送完成回调
      .rx_cbk = VisionRxCallback,
  };
  usb_rx_buf = USBInit(cfg);   // 2048 字节, 大小见 usbd_cdc_if.h 的 APP_RX_DATA_SIZE
}

bool DartVisionLinked(uint32_t timeout_ms) {
  if (last_frame_tick == 0) return false;
  return (HAL_GetTick() - last_frame_tick) < timeout_ms;
}

/**
 * @brief 1kHz 任务上下文里调用: 把中断置的 ACK 标志变成 1 个字节回给上位机
 *
 * 为什么不在中断里直接发: CDC_Transmit_FS 操作 IN 端点, 上一次没发完会返回 BUSY,
 * 放在任务里 1ms 重试一次就够了; 60Hz 的帧率下丢一两次也不影响"链路是否通"的判断。
 */
void DartVisionTask(void) {
  if (ack_pending == 0) return;
  ack_pending = 0;
  USBTransmit(&ack_byte, 1);
}

float DartVisionYawRate(void) {
  return (float)last_rate_raw * 10.0f;
}

bool DartVisionHasTarget(void) {
  return last_has_target;
}

uint32_t DartVisionFrames(void) {
  return frame_cnt;
}
