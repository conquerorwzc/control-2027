#include "srm_protocol.h"

#include <string.h>

uint32_t SrmDecodeFrame(const uint8_t *data, uint16_t len, const Message *receive) {
    uint16_t payload_len;
    if (data == NULL || receive == NULL || len < sizeof(payload_len)) return 0;
    memcpy(&payload_len, data, sizeof(payload_len));
    if (payload_len != len - sizeof(payload_len)) return 0;

    // 先校验整帧再写入，避免短包只更新角度或开火标志中的一项。
    uint16_t offsets[32] = {0};
    uint32_t fields = 0;
    size_t pos = sizeof(payload_len);
    while (pos < len) {
        uint16_t id;
        if (len - pos < sizeof(id)) return 0;
        memcpy(&id, data + pos, sizeof(id));
        pos += sizeof(id);
        if (id == UINT16_MAX && pos == len) break;  // 可选的 -1 结束标记
        if (id >= 32 || offsets[id] || !receive->ptr_list[id]) return 0;
        const int size = receive->size_list[id];
        if (size <= 0 || (size_t)size > len - pos) return 0;
        offsets[id] = (uint16_t)pos;
        fields |= 1u << id;
        pos += size;
    }
    for (unsigned id = 0; id < 32; ++id) {
        if (offsets[id]) memcpy(receive->ptr_list[id], data + offsets[id], receive->size_list[id]);
    }
    return fields;
}

uint16_t srm_protocol_pack_send_data(Message *send, uint8_t *tx_buffer, uint16_t *tx_len)
{
  short send_size = 0;
  short id = 0;
  char *ptr = (char*)tx_buffer;

  // 计算总发送数据大小
  for(int i = 0; i < 32; i++) {
    if(send->ptr_list[i] != NULL) {
      send_size += send->size_list[i] + sizeof(short);
    }
  }

  // 打包数据
  memcpy(ptr, &send_size, sizeof(short));
  ptr += sizeof(short);

  for(int i = 0; i < 32; i++) {
    if(send->ptr_list[i] != NULL) {
      id = i;
      memcpy(ptr, &id, sizeof(short));
      ptr += sizeof(short);
      memcpy(ptr, send->ptr_list[i], send->size_list[i]);
      ptr += send->size_list[i];
    }
  }

  *tx_len = sizeof(short) + send_size;
  return 0;
}
