# bsp_usart

<p align='right'>neozng1@hnu.edu.cn</p>

[头文件](bsp_usart.h) 定义了注册参数、串口实例和发送接口。[实现文件](bsp_usart.c) 处理 DMA、空闲中断和 HAL 回调。

## 注册和接收

每个模块保存 `USARTRegister()` 返回的 `USARTInstance *`。用 `USART_Init_Config_s` 指定 UART 句柄、接收容量和回调。一个 UART 只能注册一次，当前 `DEVICE_USART_CNT` 为 3。

```c
static USARTInstance *port;

static void OnReceive(void)
{
    // ParseBytes 必须在回调结束前消费或复制这些数据。
    if (port != NULL)
        ParseBytes(port->recv_buff, port->recv_len);
}

void RegisterPort(UART_HandleTypeDef *uart)
{
    USART_Init_Config_s config = {
        .usart_handle = uart,
        .recv_buff_size = 128,
        .module_callback = OnReceive,
    };
    port = USARTRegister(&config);
}
```

- `recv_buff` 的物理容量是 256 字节。注册参数 `recv_buff_size` 是 `uint8_t`，最大可填 255。
- `USARTServiceInit()` 开启 DMA 接收并关闭半传输中断。空闲中断或 DMA 收满时，`HAL_UARTEx_RxEventCallback()` 在调用模块回调前将本次有效字节数写入 `recv_len`。
- 一次回调可能只收到部分帧，也可能含有多帧。回调返回后 BSP 清空本次数据并重新开启接收。模块自行保存残包，例如 [裁判系统的 JudgeReadData](../../Modules/referee/referee.c)。
- `HAL_UART_ErrorCallback()` 按 UART 句柄查找实例并重启接收。

## 发送

```c
HAL_StatusTypeDef USARTSend(USARTInstance *instance, uint8_t *buf, uint16_t size, USART_TRANSFER_MODE mode);
uint8_t USARTIsReady(USARTInstance *instance);
```

`size` 以字节为单位，不能超过有效数据长度。BSP 直接返回 HAL 的调用结果，不自行排队。

| 模式 | HAL_OK 的含义 |
| --- | --- |
| `USART_TRANSFER_BLOCKING` | 阻塞发送完成，超时参数为 100 ms |
| `USART_TRANSFER_IT` | 中断发送已启动 |
| `USART_TRANSFER_DMA` | DMA 发送已启动 |

`USARTIsReady()` 只查询当前发送状态。使用 IT 或 DMA 时，确认就绪后再写共享发送缓冲区，实际是否启动以 `USARTSend()` 的返回值为准。`HAL_BUSY` 时本次数据没有提交，模块自行决定保留或丢弃。异步发送完成前，不得修改、释放或复用发送缓冲区。
