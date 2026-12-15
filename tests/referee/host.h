#pragma once

#include <assert.h>
#include <stddef.h>
#include <stdint.h>

// 串口接收 DMA 交出一段数据，发送 DMA 在测试明确释放前一直持有原指针。
typedef enum
{
    HAL_OK,
    HAL_ERROR,
    HAL_BUSY,
    HAL_TIMEOUT
} HAL_StatusTypeDef;
enum
{
    HAL_UART_STATE_READY = 0x20,
    HAL_UART_STATE_BUSY_TX = 0x21
};
typedef struct
{
    uint32_t gState;
} UART_HandleTypeDef;
uint32_t HAL_GetTick(void);
void HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *uart, uint8_t *buf, uint16_t size);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t size);
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *uart, uint8_t *buf, uint16_t size);
#define HAL_UART_Transmit(...) HAL_ERROR
#define HAL_UART_Transmit_IT(...) HAL_ERROR
#define __HAL_DMA_DISABLE_IT(...) ((void)0)
#define LOGWARNING(...) ((void)0)
#define LOGERROR(...) assert(0)

// 仅运行 FreeRTOS 的静态消息缓冲区。烧录目标使用各自的 FreeRTOSConfig.h。
#define configASSERT(x) assert(x)
#define configMAX_PRIORITIES 4
#define configMINIMAL_STACK_SIZE 128
#define configUSE_PREEMPTION 1
#define configUSE_IDLE_HOOK 0
#define configUSE_TICK_HOOK 0
#define configUSE_16_BIT_TICKS 0
#define configSUPPORT_STATIC_ALLOCATION 1
#define configSUPPORT_DYNAMIC_ALLOCATION 0
#define configMESSAGE_BUFFER_LENGTH_TYPE uint32_t
#define portBYTE_ALIGNMENT 8
#define portSTACK_GROWTH (-1)
#define portMAX_DELAY UINT32_MAX
typedef uint32_t TickType_t;
typedef uint32_t UBaseType_t;
typedef int32_t BaseType_t;
typedef uint32_t StackType_t;
typedef void *TaskHandle_t;
typedef int TimeOut_t;
#define portSET_INTERRUPT_MASK_FROM_ISR() 0
#define portCLEAR_INTERRUPT_MASK_FROM_ISR(mask) ((void)(mask))
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
#define vTaskSuspendAll() ((void)0)
#define xTaskResumeAll() 0
#define xTaskNotify(...) 0
#define xTaskNotifyFromISR(...) 0
#define xTaskNotifyStateClear(...) 0
#define xTaskGetCurrentTaskHandle() NULL
#define xTaskCheckForTimeOut(...) 1
#define vTaskSetTimeOutState(t) ((void)(t), assert(0 && "blocking send"))
#define xTaskNotifyWait(...) assert(0 && "blocking receive")
