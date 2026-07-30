/**
 * timer.c - 硬件定时器计时实现
 *
 * SysConfig 配置要求：
 *   添加一个 Timer（建议 TIMG0 或 TIMA0），在 SysConfig 里把实例名设为 TIMER_0
 *   （这样会生成宏 TIMER_0_INST）。定时器周期设为 10ms，并使能中断。
 *   SysConfig 生成的中断处理函数名为 TIMER_0_INST_IRQHandler，本文件实现它。
 *
 *   若你把实例名改成别的（如 TIMER_TRACK），请把本文件里的
 *   TIMER_0_INST 和 TIMER_0_INST_IRQHandler 同步替换。
 */
#include "timer.h"
#include "ti_msp_dl_config.h"

/* 全局计时计数（volatile：中断和主循环都会访问） */
static volatile uint32_t g_tick    = 0;   // 每 10ms +1
static volatile uint8_t  g_running = 0;   // 1=正在计时, 0=停止

void Timer_Init(void)
{
    g_tick = 0;
    g_running = 0;
    /* 定时器外设本身由 SYSCFG_DL_init() 启动，这里只初始化软件状态 */
}

void Timer_Reset(void)
{
    g_tick = 0;
    g_running = 0;
}

void Timer_Start(void)
{
    g_tick = 0;
    g_running = 1;
}

void Timer_Stop(void)
{
    g_running = 0;
}

uint32_t Timer_GetTick(void)
{
    return g_tick;
}

uint32_t Timer_GetMs(void)
{
    return g_tick * TIMER_TICK_MS;
}

/* 把时间格式化为 "SS.CCs"，例如 3.25s -> "03.25s"
   缓冲区 buf 至少需要 7 字节 */
void Timer_GetTimeString(char *buf)
{
    uint32_t t   = g_tick;       // 单位 0.01s
    uint32_t sec = t / 100;      // 整秒
    uint32_t cs  = t % 100;      // 厘秒(0.01s)

    buf[0] = '0' + (char)((sec / 10) % 10);
    buf[1] = '0' + (char)(sec % 10);
    buf[2] = '.';
    buf[3] = '0' + (char)(cs / 10);
    buf[4] = '0' + (char)(cs % 10);
    buf[5] = 's';
    buf[6] = '\0';
}

/* -----------------------------------------------------------------------
 * 定时器中断服务函数（SysConfig 生成函数名，这里给出实现）
 * 每 10ms 触发一次，g_running 时累加 g_tick
 * --------------------------------------------------------------------- */
void TIMER_0_INST_IRQHandler(void)
{
    switch (DL_Timer_getPendingInterrupt(TIMER_0_INST)) {
        case DL_TIMER_IIDX_ZERO:
            if (g_running) {
                g_tick++;
            }
            break;
        default:
            break;
    }
}
