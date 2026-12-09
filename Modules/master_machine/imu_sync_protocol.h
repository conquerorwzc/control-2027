#pragma once

#include <stdint.h>

// 同步消息的数据段约定，多字节字段按小端编码。命令号和外层帧由接入链路定义。
enum {
    kImuSyncProtocolVersion = 1,
};

typedef enum {
    kImuSyncSourceGyroDrdy = 1,
    kImuSyncSourceExternalEdge = 2,
    kImuSyncSourcePolledSample = 3,
} ImuSyncSource;

enum {
    kImuSyncSampleMatched = 1U << 0,
    kImuSyncSampleFresh = 1U << 1,
};

#pragma pack(push, 1)
typedef struct {
    uint32_t session_id;  // 会话改变时，上位机重建时钟映射。
    uint32_t clock_hz;
    uint16_t protocol_version;
} ImuSyncClockInfo;

typedef struct {
    uint32_t session_id;
    uint32_t request_seq;
} ImuSyncTimeRequest;

typedef struct {
    uint32_t session_id;
    uint32_t request_seq;
    uint64_t board_rx_ticks;
    uint64_t board_tx_ticks;
} ImuSyncTimeReply;

typedef struct {
    uint32_t session_id;
    uint32_t event_seq;
    uint32_t sample_seq;
    uint64_t event_ticks;
    int32_t sample_delta_ticks;  // 样本时刻减事件时刻。未匹配时忽略本字段和 sample_seq。
    uint16_t source;            // ImuSyncSource
    uint16_t flags;
} ImuSyncEvent;
#pragma pack(pop)
