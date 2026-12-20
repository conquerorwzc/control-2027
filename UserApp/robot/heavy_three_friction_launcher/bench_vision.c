#include "bench_vision.h"

#include <string.h>

#include "bsp_usb.h"
#include "daemon.h"
#include "srm_protocol.h"

static const uint32_t kVisionTimeoutMs = 50u;
static uint8_t *rx_buffer;
static Vision_Receive_s recv_data;
static uint32_t last_frame_ms;
static uint8_t frame_valid;
static uint8_t stream_interrupted;
static DaemonInstance *vision_daemon;

static Vision_Send_s send_data;
static Message send_fields = {
    .ptr_list = {[1] = &send_data.gimbal_send, [2] = &send_data.shoot_send},
    .size_list = {[1] = sizeof(send_data.gimbal_send), [2] = sizeof(send_data.shoot_send)},
};

/* 台架要求一次 USB 回调包含一帧。按实际长度检查各 ID，不沿用上一帧的许可或前馈。 */
static uint8_t DecodeFrame(const uint8_t *data, uint16_t len, Vision_Receive_s *frame) {
    uint16_t payload_len;
    if (!data || len < sizeof(payload_len)) return 0;
    memcpy(&payload_len, data, sizeof(payload_len));
    if (payload_len != len - sizeof(payload_len)) return 0;

    const struct {
        void *dest;
        size_t size;
    } fields[] = {
        [1] = {&frame->gimbal_receive, sizeof(frame->gimbal_receive)},
        [2] = {&frame->shoot_receive, sizeof(frame->shoot_receive)},
        [3] = {&frame->gimbal_vel, sizeof(frame->gimbal_vel)},
        [4] = {&frame->gimbal_acc, sizeof(frame->gimbal_acc)},
    };
    uint32_t seen = 0;
    size_t pos = sizeof(payload_len);
    while (pos < len) {
        uint16_t id;
        if (len - pos < sizeof(id)) return 0;
        memcpy(&id, data + pos, sizeof(id));
        pos += sizeof(id);
        if (id == UINT16_MAX && pos == len) break;  // SRM 可选结束标记
        if (id == 0 || id >= sizeof(fields) / sizeof(fields[0]) || (seen & (1u << id))) return 0;
        if (fields[id].size > len - pos) return 0;
        memcpy(fields[id].dest, data + pos, fields[id].size);
        pos += fields[id].size;
        seen |= 1u << id;
    }
    return (seen & (1u << 1)) != 0;  // 缺少角度时整帧无效
}

static void ReceiveVision(uint16_t len) {
    Vision_Receive_s frame = {0};
    const uint32_t now = HAL_GetTick();
    // 若恢复帧先于控制任务到达，仍要撤销超时之前的人工授权。
    if (!frame_valid || now - last_frame_ms >= kVisionTimeoutMs) stream_interrupted = 1;
    frame_valid = DecodeFrame(rx_buffer, len, &frame);
    if (!frame_valid) {
        stream_interrupted = 1;
        memset(&recv_data, 0, sizeof(recv_data));
        return;
    }
    recv_data = frame;
    last_frame_ms = now;
    DaemonReload(vision_daemon);
}

void BenchVisionReset(void) {
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    frame_valid = 0;
    stream_interrupted = 1;
    memset(&recv_data, 0, sizeof(recv_data));
    __set_PRIMASK(primask);
}

/* 在同一临界区检查时间并复制快照，避免 USB 中断将角度和许可更新到不同帧。 */
uint8_t BenchVisionReadFrame(Vision_Receive_s *frame, uint8_t *interrupted) {
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (frame_valid && (uint32_t)(HAL_GetTick() - last_frame_ms) >= kVisionTimeoutMs) {
        frame_valid = 0;
        stream_interrupted = 1;
        memset(&recv_data, 0, sizeof(recv_data));
    }
    const uint8_t fresh = frame_valid;
    if (frame) *frame = recv_data;
    if (interrupted) {
        *interrupted = stream_interrupted;
        stream_interrupted = 0;
    }
    __set_PRIMASK(primask);
    return fresh;
}

static void VisionOfflineCallback(void *id) {
    (void)id;
    // 未开自瞄时也清理过期数据，检查时间以免清掉刚收到的帧。
    BenchVisionReadFrame(NULL, NULL);
}

Vision_Receive_s *BenchVisionInit(float bullet_speed, uint8_t robot_id) {
    send_data.gimbal_send.color = robot_id;
    send_data.shoot_send.bullet_speed = bullet_speed;
    Daemon_Init_Config_s config = {
        .callback = VisionOfflineCallback,
        .reload_count = kVisionTimeoutMs / 10u,
    };
    vision_daemon = DaemonRegister(&config);
    rx_buffer = USBInit((USB_Init_Config_s){.rx_cbk = ReceiveVision});
    return &recv_data;
}

void BenchVisionSend(const INS_t *attitude, uint8_t mode) {
    static uint8_t tx_buffer[VISION_SEND_SIZE];
    uint16_t len = 0;
    send_data.gimbal_send.yaw = attitude->Yaw;
    send_data.gimbal_send.pitch = attitude->Pitch;
    send_data.gimbal_send.roll = attitude->Roll;
    send_data.gimbal_send.mode = mode;
    srm_protocol_pack_send_data(&send_fields, tx_buffer, &len);
    if (len) USBTransmit(tx_buffer, len);
}
