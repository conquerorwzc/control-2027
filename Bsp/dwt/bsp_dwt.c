/**
 ******************************************************************************
 * @file	bsp_dwt.c
 * @author  Wang Hongxi
 * @author modified by Neo with annotation
 * @version V1.1.0
 * @date    2022/3/8
 * @brief
 */

#include "bsp_dwt.h"
#include "cmsis_os.h"

static uint32_t CPU_FREQ_Hz, CPU_FREQ_Hz_ms, CPU_FREQ_Hz_us;
static uint32_t CYCCNT_RountCount;
static uint32_t CYCCNT_LAST;

/**
 * @brief 私有函数,用于检查DWT CYCCNT寄存器是否溢出,并更新CYCCNT_RountCount
 * @attention 此函数假设两次调用之间的时间间隔不超过一次溢出
 *            采样间隔须小于一个计数周期（168 MHz 约 25.57 s，480 MHz 约 8.95 s）。
 */
static uint64_t DWT_CNT_Update(void)
{
    // 任务和中断共用回绕计数，必须用同一次采样判断回绕并拼接时间戳。
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const uint32_t cnt_now = DWT->CYCCNT;
    if (cnt_now < CYCCNT_LAST)
        CYCCNT_RountCount++;

    CYCCNT_LAST = cnt_now;
    const uint32_t wraps = CYCCNT_RountCount;
    __set_PRIMASK(primask);

    return ((uint64_t)wraps << 32) | cnt_now;
}

void DWT_Init(uint32_t CPU_Freq_mHz)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    /* 使能DWT外设 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    /* DWT CYCCNT寄存器计数清0 */
    DWT->CYCCNT = (uint32_t)0u;

    /* 使能Cortex-M DWT CYCCNT寄存器 */
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    CPU_FREQ_Hz = CPU_Freq_mHz * 1000000;
    CPU_FREQ_Hz_ms = CPU_FREQ_Hz / 1000;
    CPU_FREQ_Hz_us = CPU_FREQ_Hz / 1000000;
    CYCCNT_RountCount = 0;
    CYCCNT_LAST = 0;

    __set_PRIMASK(primask);
}

float DWT_GetDeltaT(uint32_t *cnt_last)
{
    const uint32_t cnt_now = (uint32_t)DWT_CNT_Update();
    float dt = ((uint32_t)(cnt_now - *cnt_last)) / ((float)(CPU_FREQ_Hz));
    *cnt_last = cnt_now;

    return dt;
}

double DWT_GetDeltaT64(uint32_t *cnt_last)
{
    const uint32_t cnt_now = (uint32_t)DWT_CNT_Update();
    double dt = ((uint32_t)(cnt_now - *cnt_last)) / ((double)(CPU_FREQ_Hz));
    *cnt_last = cnt_now;

    return dt;
}

void DWT_SysTimeUpdate(void)
{
    DWT_CNT_Update();
}

// 换算使用本次调用的局部变量，避免被其他任务或中断覆盖。
static DWT_Time_t DWT_GetSysTime(void)
{
    DWT_Time_t SysTime;
    uint64_t CNT_TEMP1, CNT_TEMP2, CNT_TEMP3;

    const uint64_t CYCCNT64 = DWT_CNT_Update();
    CNT_TEMP1 = CYCCNT64 / CPU_FREQ_Hz;
    CNT_TEMP2 = CYCCNT64 - CNT_TEMP1 * CPU_FREQ_Hz;
    SysTime.s = CNT_TEMP1;
    SysTime.ms = CNT_TEMP2 / CPU_FREQ_Hz_ms;
    CNT_TEMP3 = CNT_TEMP2 - SysTime.ms * CPU_FREQ_Hz_ms;
    SysTime.us = CNT_TEMP3 / CPU_FREQ_Hz_us;
    return SysTime;
}

float DWT_GetTimeline_s(void)
{
    const DWT_Time_t SysTime = DWT_GetSysTime();

    float DWT_Timelinef32 = SysTime.s + SysTime.ms * 0.001f + SysTime.us * 0.000001f;

    return DWT_Timelinef32;
}

float DWT_GetTimeline_ms(void)
{
    const DWT_Time_t SysTime = DWT_GetSysTime();

    float DWT_Timelinef32 = SysTime.s * 1000ULL + SysTime.ms + SysTime.us * 0.001f;

    return DWT_Timelinef32;
}

uint64_t DWT_GetTimeline_us(void)
{
    const DWT_Time_t SysTime = DWT_GetSysTime();

    uint64_t DWT_Timelinef32 = SysTime.s * 1000000ULL + SysTime.ms * 1000 + SysTime.us;

    return DWT_Timelinef32;
}

void DWT_Delay(float Delay)
{
    uint32_t tickstart = DWT->CYCCNT;
    float wait = Delay;

    while ((DWT->CYCCNT - tickstart) < wait * (float)CPU_FREQ_Hz)
        ;
}
