// 这是一堆屎山代码啊 不用看 主要用于lissio平台调参 但是只要串口跑通了 现阶段改不改已经不重要了 以后也不用串口了嗯对
#include "dart_bench.h"

#ifdef DART_BENCH

#include <string.h>

#include "bsp_dwt.h"
#include "bsp_log.h"
#include "bsp_usart.h"
#include "usart.h" /* huart1 的声明, BENCH_UART 宏要用 */

#define DART_BENCH_LINE_MAX 48  // 单条命令最大长度, 超过即截断(顺带防注入)
#define DART_BENCH_ARG_MAX 8    // 单条命令最多几个参数

static USARTInstance *bench_usart = NULL;
/* DMA 发送期间这块内存必须一直有效, 因此不能是栈变量 */
static uint8_t bench_tx[kBenchChannelNum * 4 + 4];
static float bench_next_ms = 0.0f;

static const uint8_t kJustFloatTail[4] = {0x00, 0x00, 0x80, 0x7F};

/* ------------------------------------------------------------------ 下行解析 */

/** 轻量 atof: 只处理 [+-]数字[.数字], 不依赖 newlib 的 strtof(避免中断里跑重库) */
static float BenchAtof(const char *s)
{
    float sign = 1.0f;
    while (*s == ' ')
        s++;
    if (*s == '-')
    {
        sign = -1.0f;
        s++;
    }
    else if (*s == '+')
    {
        s++;
    }
    float val = 0.0f;
    while (*s >= '0' && *s <= '9')
    {
        val = val * 10.0f + (float)(*s - '0');
        s++;
    }
    if (*s == '.')
    {
        float scale = 0.1f;
        s++;
        while (*s >= '0' && *s <= '9')
        {
            val += (float)(*s - '0') * scale;
            scale *= 0.1f;
            s++;
        }
    }
    return sign * val;
}

/** 取下一个以空格分隔的 token, 返回 0 表示没有了 */
static uint8_t BenchNextToken(const char **cursor, char *out, uint8_t cap)
{
    const char *p = *cursor;
    while (*p == ' ' || *p == '\t')
        p++;
    if (*p == '\0' || *p == '\n' || *p == '\r')
    {
        *cursor = p;
        return 0;
    }
    uint8_t n = 0;
    while (*p != '\0' && *p != ' ' && *p != '\t' && *p != '\n' && *p != '\r')
    {
        if (n + 1 < cap)
        {
            out[n++] = *p;
        }
        p++;
    }
    out[n] = '\0';
    *cursor = p;
    return 1;
}

/** 把一条命令的全部参数取成浮点数, 返回取到的个数 */
static uint8_t BenchCollectArgs(const char *cursor, float *args)
{
    uint8_t n = 0;
    char token[DART_BENCH_ARG_MAX + 1];
    while (n < DART_BENCH_ARG_MAX && BenchNextToken(&cursor, token, sizeof(token)))
    {
        args[n++] = BenchAtof(token);
    }
    return n;
}

static void BenchExec(char *line)
{
    const char *cursor = line;
    char cmd[12];
    if (!BenchNextToken(&cursor, cmd, sizeof(cmd)))
        return;

    float a[DART_BENCH_ARG_MAX];
    uint8_t n = BenchCollectArgs(cursor, a);

    if (strcmp(cmd, "mode") == 0 && n >= 1)
    {
        int m = (int)a[0];
        if (m < 0)
            m = 0;
        if (m > 2)
            m = 2;
        test_mode = (uint8_t)m;
    }
    else if (strcmp(cmd, "alpha") == 0 && n >= 3)
    {
        test_alpha[0] = a[0];
        test_alpha[1] = a[1];
        test_alpha[2] = a[2];
    }
    else if (strcmp(cmd, "rate") == 0 && n >= 3)
    {
        test_rate[0] = a[0];
        test_rate[1] = a[1];
        test_rate[2] = a[2];
    }
    else if (strcmp(cmd, "los") == 0 && n >= 2)
    {
        test_los[0] = a[0];
        test_los[1] = a[1];
    }
    else if (strcmp(cmd, "shoot") == 0 && n >= 1)
    {
        test_force_shooting = (a[0] > 0.5f) ? 1 : 0;
    }
    else if (strcmp(cmd, "gain") == 0 && n >= 3)
    {
        RobotSetRateGains(a[0], a[1], a[2]);
    }
    else if (strcmp(cmd, "gainroll") == 0 && n >= 1)
    {
        /* gainroll <kp>   单独调滚转;   gainroll -1   恢复和俯仰同值 */
        RobotSetRollGain(a[0]);
    }
    else
    {
        /* 未知命令/参数不足: 不回报(回文本会污染上行二进制流), 只记一条日志走 RTT */
        LOGWARNING("[dart_bench] bad cmd: %s", line);
    }
}

/* 串口 IDLE 中断回调: 这一整段跑在 ISR 里, 因此只做解析和赋值, 不阻塞、不打印到串口 */
static void BenchOnRx(void)
{
    char *buf = (char *)bench_usart->recv_buff;
    uint16_t cap = bench_usart->recv_buff_size;
    char line[DART_BENCH_LINE_MAX];
    uint8_t n = 0;

    for (uint16_t i = 0; i < cap && buf[i] != '\0'; i++)
    {
        char c = buf[i];
        if (c == '\n' || c == '\r')
        {
            if (n > 0)
            {
                line[n] = '\0';
                BenchExec(line);
                n = 0;
            }
            continue;
        }
        if (n + 1 < sizeof(line))
        {
            line[n++] = c;
        }
    }
    if (n > 0) /* 手工用串口工具发、没带换行时也执行 */
    {
        line[n] = '\0';
        BenchExec(line);
    }

    /* 清掉本帧残字节, 避免下一条更短的命令读到上一次的尾巴 */
    memset(buf, 0, cap);
}

/* ------------------------------------------------------------------ 上行发送 */

void DartBenchInit(void)
{
    USART_Init_Config_s cfg = {
        .recv_buff_size = 64, /* 一条命令最长 47 字符, 64 够用 */
        .usart_handle = BENCH_UART,
        .module_callback = BenchOnRx,
    };
    bench_usart = USARTRegister(&cfg);
    bench_next_ms = 0.0f;
    if (bench_usart == NULL)
    {
        LOGERROR("[dart_bench] usart register failed");
    }
}

void DartBenchPublish(const float *ch, uint8_t count)
{
    if (bench_usart == NULL || ch == NULL)
        return;
    if (count > kBenchChannelNum)
        count = kBenchChannelNum;

    /* 按时间分频: RobotTask 是 1kHz, 这里降到 DART_BENCH_RATE_HZ */
    float now = DWT_GetTimeline_ms();
    if (now < bench_next_ms)
        return;
    bench_next_ms = now + 1000.0f / DART_BENCH_RATE_HZ;

    /* 上一帧还没发完就丢掉这一帧: 宁可丢帧, 也不要覆盖 DMA 正在读的缓冲区 */
    if (!USARTIsReady(bench_usart))
    {
        return;
    }

    memcpy(bench_tx, ch, (size_t)count * sizeof(float));
    memcpy(bench_tx + (size_t)count * sizeof(float), kJustFloatTail, sizeof(kJustFloatTail));
    USARTSend(bench_usart, bench_tx, (uint16_t)(count * sizeof(float) + sizeof(kJustFloatTail)),
              USART_TRANSFER_DMA);
}

#endif /* DART_BENCH */
