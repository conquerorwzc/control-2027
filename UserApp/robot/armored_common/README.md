# 重装三板通信开发说明

[armored_board_protocol.h](armored_board_protocol.h) 统一定义 CAN ID、发送周期和报文结构。[CANComm](../../../Modules/can_comm/can_comm.h) 负责分包、校验和组包。各车型在 `robot` 层完成数据收发和业务映射。

## 引用与配置

```c
#include "robot/armored_common/armored_board_protocol.h"
#include "can_comm.h"
```

每条双向链路在两端各注册一个 `CANComm` 实例。在 `robot_config.h` 中填写 `CANComm_Init_Config_s`。

| 配置项 | 填写方式 |
| --- | --- |
| `can_config.can_handle` | 实际接线对应的 CAN 句柄 |
| `can_config.tx_id`、`can_config.rx_id` | 使用协议头中的方向宏，一端的发送 ID 对应另一端的接收 ID |
| `send_data_len`、`recv_data_len` | 分别取发送、接收结构体的 `sizeof`，无需加上封装开销 |
| `daemon_count` | 按接收周期设置超时计数，单位为守护任务周期，当前约 10 ms 一次 |

## 调用流程

1. 在 `RobotInit()` 中调用 `comm = CANCommInit(&config)`，保存返回的实例指针，只初始化一次。
2. 在 `RobotTask()` 中用 `CANCommHasReceived(comm) && CANCommIsOnline(comm)` 判断数据是否可用。未收到首帧或超时就跳过读取，控制指令失效时执行全停。
3. 数据可用时，在短临界区内用 `memcpy(&rx, CANCommGet(comm), sizeof(rx))` 复制整条报文。处理控制指令时优先判断 `all_stop`，再由 `robot.c` 做输入映射和模式切换。
4. 填好发送结构体 `tx`，按对应的 `ARMORED_*_PERIOD_MS` 周期调用 `CANCommSend(comm, (uint8_t *)&tx)`。同一块板的发送集中在一个任务中。

## 修改协议

统一修改公共头文件，注明字段含义、单位和取值范围。调整字段顺序、类型或长度时，同步核对收发两端和 `_Static_assert`，再用同一版协议编译联调。
