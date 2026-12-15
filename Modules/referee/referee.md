# 裁判系统通信

对应 RoboMaster 2027 通信协议 V1.0.0。协议字段和长度在 [referee_protocol.h](referee_protocol.h)，对外接口在 [referee.h](referee.h)，图形操作在 [referee_UI.h](referee_UI.h)。

## 接入顺序

1. 在 `RobotInit()` 中把本板实际分配的 UART 传给 `RefereeInit()`，保存返回的 `referee_info_t *`。同一串口只注册一次。`GetReferee()` 只返回这份数据的地址，不启动串口。
2. 收到有效的 `0x0201` 后，模块更新 `referee_id.Robot_ID` 和 `referee_id.Cilent_ID`。沿用工程原来的 `Cilent_ID` 拼写。没有对应选手端时该值为 0。
3. 在 `RobotTask()` 里按事件提交消息。[机器人任务](../../UserApp/os_task.c) 在每次 `RobotTask()` 返回后调用一次 `RefereeTxTask()`，每轮最多启动一帧 DMA。无需新建任务，勿从中断或多个任务同时提交。

目前 `sentry_omni_chassis` 只调用 `GetReferee()`，未占用物理串口。雷达也没有单独的应用目标。库里有接口不代表某个车型会主动发包。

## 谁负责哪一段

| 函数 | 职责 |
| --- | --- |
| `JudgeReadData` | 把回调给出的 `recv_len` 字节接在半包后面。坏帧向后找一个字节，完整帧前进整帧长度，未收齐就留到下次 |
| `DecodeRefereeFrame` | 用 `switch` 选目标字段和 `LEN_*`。长度、子命令和收件人符合约定后，复制内容并更新该命令的时间戳 |
| `QueueInteraction` | 将 6 字节交互头和内容复制到变长队列，调用者可立即复用原变量 |
| `TrySend` | 检查对应命令的发送间隔，在独立 DMA 缓冲区写入帧头、命令码、内容和 CRC。只有 HAL 接受才消耗帧序号和待发内容 |

`updated_ms` 使用 `HAL_GetTick()` 的毫秒计数。比如判断雷达反馈距今多久，用无符号减法 `HAL_GetTick() - info->updated_ms.radar_info`。时间戳初值为 0，接收前不代表有效反馈。当前 F407 和 H723 构建中，`referee_info_t` 占 308 字节。消息中心单条长度由 `uint8_t` 表示，跨组件传递时只取需要的字段。

掉线时清除发送身份和残包，旧反馈仍可供查看。换车或掉线后，机器人任务会丢弃尚未交给 DMA 的旧消息。

`0x0303` 的每次有效重发都会更新 `updated_ms.map_command`。首包或 12 字节内容变化时，`map_revision` 加一。来源也在比较范围内。协议没有独立点击序号，同一来源连续点击完全相同的内容时无法区分新点击和重发。

## 发送约定

命名为 `RefereeSend*` 的提交接口及三个 UI 刷新接口，返回 1 表示模块已复制内容，返回 0 表示未接收。返回 1 后仍要等待 DMA 和裁判系统处理。持续状态只在变化时提交，避免在每毫秒的循环里堆积旧消息。

| 外层命令 | 内容 | 最短间隔 | 已有待发数据时 |
| --- | --- | --- | --- |
| `0x0301` | UI、队内消息、比赛服务器请求 | 34 ms，共享 30 Hz | 按提交顺序发送。2560 字节静态消息缓冲区满时返回 0 |
| `0x0305` | `RefereeSendMap`，雷达小地图，cm | 200 ms | 仅保留最新位置，保留位由模块清零 |
| `0x0307` | `RefereeSendPath`，路径显示，dm | 1000 ms | 仅保留最新路径。应用负责确认本车具备哨兵或半自动身份 |
| `0x0308` | `RefereeSendText`，己方选手端消息 | 334 ms | 不覆盖。参数传选手端 ID 和 UTF-16 码元个数，最多 15 个 |

四类共用一个串口和帧序号。某一类在等间隔时，其他类可以发送。DMA 未结束时不会改写正在发送的帧。`RefereeInteractionIdle()` 表示之前提交的交互消息都已交给 DMA，可开始下一批绘图。

### 队内消息

`0x0301 / 0x0200` 的收发双方共同约定 `Communicate_Data_LEN`，当前为 5 字节。下面的例子在红方机器人上向己方 4 号发送一次状态，发送者 ID 由裁判系统提供。

```c
robot_interactive_data_t message = {.data = {1, 2, 3, 4, 5}};
if (status_changed && RefereeSendTeam(4, &message))
    status_changed = 0;
```

接收端查看 `info->ReceiveData.datahead.sender_ID` 和 `info->ReceiveData.Data.data`。其他子命令、错误长度、跨队或收件人不符的消息不会覆盖这份数据。

### UI 绘制示例

先在选手端建立图形，再用同一个三字节名称修改。以显示功率为例，`UIFloatDraw` 使用放大 1000 倍的整数。调用方在函数返回 1 后再清除更新请求。

```c
static uint8_t DrawPower(referee_info_t *info, uint8_t operation, int32_t power_mw)
{
    Graph_Data_t value = {0};
    UIFloatDraw(&value, "pwr", operation, 8, UI_Color_Green, 18, 2, 2, 750, 230, power_mw);
    return UIGraphRefresh(&info->referee_id, 1, value);
}
```

第一次传 `UI_Graph_ADD`，之后传 `UI_Graph_Change`。`UIGraphRefresh` 按值接收 1、2、5 或 7 个图形。文字用 `UICharDraw` 填充，再用 `UICharRefresh` 提交，单条文字最多 30 字节。全量重绘前等 `RefereeInteractionIdle()`，不在任务里循环等待。

### 比赛服务器请求

- 哨兵反馈的基础姿态和强化标志分开存放。`RefereeSentryMode(&info->SentryInfo)` 返回合成后的姿态编号。`RefereeSentrySeconds` 返回指定姿态的剩余秒数。
- `RefereeSendSentry` 仅接受 7 / 107 号。当前支持姿态、复活、血量请求计数和激活标志，不提交弹量兑换。
- `RefereeSendRadar` 仅接受 9 / 109 号。两个局内计数由应用分别维护，坐标单位为 mm。密钥操作只支持无操作和更新己方密钥，后者传 6 个 ASCII 字母或数字。
- 两类请求的收件人均为服务器 `0x8080`。应用按本局事件维护累计值，开局从零开始。相同请求重试沿用原计数，发送层不会自动加一或自动发起请求。

## 图传终端

`0x0310` 和 `0x0311` 走独立链路。调用方提供 300 字节内容和至少 309 字节输出空间给 `RefereePackTerminal`。调用方维护独立序号、发送缓冲区及 50 Hz 上限。`RefereeUnpackTerminal` 接受已收齐的 69 字节帧，校验通过才写入 60 字节内容。两个接口都不注册串口。

## 回放与上板检查

在仓库根目录执行 `python tests/referee/run.py`，需要 Python 3 和本机 GCC。测试复用实际串口回调、CRC、守护任务和 FreeRTOS 消息缓冲区。测试使用模拟 HAL，不替代实机验收。

- 核对本板串口归属及 DMA 配置，确认无重复注册。常规链路使用 115200、8N1。
- 用串口记录检查 0x0201 身份、同队消息回环、UI 重绘顺序、不同命令的帧间隔和 CRC。
- 断开再恢复链路，检查旧半包和旧的待发消息不会混入新会话。实际 DMA 完成时序、任务栈余量、选手端显示和服务器反馈需上板确认。
