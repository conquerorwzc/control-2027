/**
 * @file master_process.c
 * @author neozng
 * @brief  module for recv&send vision data
 * @version beta
 * @date 2022-11-03
 * @todo 增加对串口调试助手协议的支持,包括vofa和serial debug
 * @copyright Copyright (c) 2022
 *
 */

#include "master_process.h"

#include <string.h>

#include "bsp_log.h"
#include "daemon.h"
#include "ins_task.h"
#include "navigator.h"
#include "referee.h"
#include "seasky_protocol.h"
#include "srm_protocol.h"
#define VISION_USE_VCP

#ifdef VISION_USE_VCP
static DaemonInstance *vision_daemon_instance;
static const uint32_t kVisionTimeoutMs = 50u;
static uint32_t last_frame_ms;
static uint8_t frame_valid;

static Vision_Receive_s recv_data;  // 接收数据
static Vision_Send_s send_data;     // 发送数据
static INS_t *current_attitude;
static referee_info_t *referee_info;

// 打包，注册
static Message receive;
static Message send;

static float vision_bullet_speed = 22.0f;  // 默认初速度，防止0值异常
static uint8_t vision_robot_id = 0;
static uint8_t vision_mode = 0;

uint8_t custom_data[] = {0x40, 0x50, 0x60, 0x70};
uint16_t packed_length;
void InitParam(void) {
#define RIGISTER_ID(data, id, packet) \
  data.ptr_list[id] = &(packet);      \
  data.size_list[id] = sizeof(packet);

  RIGISTER_ID(receive, 1, recv_data.gimbal_receive);
  RIGISTER_ID(receive, 2, recv_data.shoot_receive);
  RIGISTER_ID(receive, 3, recv_data.gimbal_vel);
  RIGISTER_ID(receive, 4, recv_data.gimbal_acc);

  RIGISTER_ID(send, 1, send_data.gimbal_send);
  RIGISTER_ID(send, 2, send_data.shoot_send);
}

/**
 * @brief 由双板通信将底盘回传的裁判系统数据注入视觉发送模块
 * @note  云台板上裁判系统未直连，需通过此接口从底盘板获取数据
 * @param bullet_speed 弹丸初速度
 * @param robot_id     本机器人ID
 */
void VisionSetRefereeData(float bullet_speed, uint8_t robot_id) {
  vision_bullet_speed = bullet_speed;
  vision_robot_id = robot_id;
}

void VisionSetMode(uint8_t mode) { vision_mode = mode; }

void UpdateGimbalAttitude(Vision_Send_s *vision_send) {
  vision_send->gimbal_send.yaw = current_attitude->Yaw;
  vision_send->gimbal_send.pitch = current_attitude->Pitch;
  vision_send->gimbal_send.roll = current_attitude->Roll;
  vision_send->gimbal_send.mode = vision_mode;
  vision_send->shoot_send.bullet_speed = vision_bullet_speed;
  vision_send->gimbal_send.color = vision_robot_id;
}

/* 守护任务清空过期数据。再次核对接收时间，避免覆盖刚到达的 USB 包。 */
static void VisionOfflineCallback(void *id) {
  (void)id;
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  const uint8_t expired = frame_valid && (uint32_t)(HAL_GetTick() - last_frame_ms) >= kVisionTimeoutMs;
  if (expired) {
    frame_valid = 0;
    memset(&recv_data, 0, sizeof(recv_data));
  }
  __set_PRIMASK(primask);
  if (expired) LOGWARNING("[vision] vision offline.");
}

#endif

#ifdef VISION_USE_UART

#include "bsp_usart.h"

static USARTInstance *vision_usart_instance;
static DaemonInstance *vision_daemon_instance;
/**
 * @brief 接收解包回调函数,将在bsp_usart.c中被usart rx callback调用
 * @todo  1.提高可读性,将get_protocol_info的第四个参数增加一个float类型buffer
 *        2.添加标志位解码
 */
static void DecodeVision() {
  uint16_t flag_register;
  DaemonReload(vision_daemon_instance);  // 喂狗
                                         // TODO: code to resolve flag_register;
}

Vision_Recv_s *VisionInit(UART_HandleTypeDef *_handle) {
  USART_Init_Config_s conf;
  conf.module_callback = DecodeVision;
  conf.recv_buff_size = VISION_RECV_SIZE;
  conf.usart_handle = _handle;
  vision_usart_instance = USARTRegister(&conf);

  // 为master process注册daemon,用于判断视觉通信是否离线
  Daemon_Init_Config_s daemon_conf = {
      .callback = VisionOfflineCallback,  // 离线时调用的回调函数,会重启串口接收
      .owner_id = vision_usart_instance,
      .reload_count = 10,
  };
  vision_daemon_instance = DaemonRegister(&daemon_conf);

  return &recv_data;
}

/**
 * @brief 发送函数
 *
 * @param send 待发送数据
 *
 */
void VisionSend() {
  // buff和txlen必须为static,才能保证在函数退出后不被释放,使得DMA正确完成发送
  // 析构后的陷阱需要特别注意!
  static uint16_t flag_register;
  static uint8_t send_buff[VISION_SEND_SIZE];
  static uint16_t tx_len;
  // TODO: code to set flag_register
  flag_register = 30 << 8 | 0b00000001;
  // 将数据转化为seasky协议的数据包
  get_protocol_send_data(0x02, flag_register, &send_data.yaw, 3, send_buff, &tx_len);
  USARTSend(vision_usart_instance, send_buff, tx_len, USART_TRANSFER_DMA);  // 和视觉通信使用IT,防止和接收使用的DMA冲突
  // 此处为HAL设计的缺陷,DMASTOP会停止发送和接收,导致再也无法进入接收中断.
  // 也可在发送完成中断中重新启动DMA接收,但较为复杂.因此,此处使用IT发送.
  // 若使用了daemon,则也可以使用DMA发送.
}

#endif  // VISION_USE_UART

#ifdef VISION_USE_VCP

#include "bsp_usb.h"

static uint8_t *vis_recv_buff;

static void DecodeVision(uint16_t recv_len) {
  // 每个 USB 包独立解码，短帧不能继承长帧里的许可、角速度或角加速度。
  memset(&recv_data, 0, sizeof(recv_data));
  const uint32_t fields = SrmDecodeFrame(vis_recv_buff, recv_len, &receive);
  frame_valid = (fields & (1u << 1)) != 0;
  if (!frame_valid) {
    memset(&recv_data, 0, sizeof(recv_data));
    return;
  }
  last_frame_ms = HAL_GetTick();
  DaemonReload(vision_daemon_instance);
}

uint8_t VisionReadFrame(Vision_Receive_s *frame) {
  if (frame == NULL) return 0;
  // USB 中断写入 recv_data，复制期间保护角度、许可和接收时间的一致性。
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  const uint8_t fresh = frame_valid && (uint32_t)(HAL_GetTick() - last_frame_ms) < kVisionTimeoutMs;
  if (fresh) *frame = recv_data;
  __set_PRIMASK(primask);
  if (!fresh) memset(frame, 0, sizeof(*frame));
  return fresh;
}

/* 视觉通信初始化 */
Vision_Receive_s *VisionInit(IMU_Init_Config_s *imu_init_config) {
  current_attitude = INS_Init(imu_init_config);
  referee_info = GetReferee();
  frame_valid = 0;
  memset(&recv_data, 0, sizeof(recv_data));
  InitParam();
  // 为master process注册daemon,用于判断视觉通信是否离线
  Daemon_Init_Config_s daemon_conf = {
      .callback = VisionOfflineCallback,
      .owner_id = NULL,
      .reload_count = kVisionTimeoutMs / 10u,
  };
  vision_daemon_instance = DaemonRegister(&daemon_conf);
  USB_Init_Config_s conf = {.rx_cbk = DecodeVision};
  vis_recv_buff = USBInit(conf);

  return &recv_data;
}

void VisionSend() {
  static uint8_t send_buff[256];
  static uint16_t tx_len;
  UpdateGimbalAttitude(&send_data);
  // 使用新添加的打包函数打包发送数据
  srm_protocol_pack_send_data(&send, send_buff, &tx_len);

  // 发送数据
  if (tx_len > 0) {
    USBTransmit(send_buff, tx_len);
  }
}

#endif  // VISION_USE_VCP
