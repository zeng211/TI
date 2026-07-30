/**
 * menu.c - OLED 菜单显示实现
 *
 * 依赖说明：假设你已有的 OLED 驱动提供以下 4 个基础函数（函数签名如下）。
 *   void OLED_Init(void);
 *   void OLED_Clear(void);
 *   void OLED_ShowString(uint8_t x, uint8_t y, const char *str, uint8_t size);
 *        // x,y 为像素坐标；size 常用 16（16号字）
 * 若你的 OLED 函数名或参数不同，请把本文件里的调用改一下即可，
 * 显示逻辑本身不用动。
 */
#include "menu.h"

/* 对接你已有的 OLED 底层驱动（extern 声明，链接到你的 oled.c） */
extern void OLED_Init(void);
extern void OLED_Clear(void);
extern void OLED_ShowString(uint8_t x, uint8_t y, const char *str, uint8_t size);

/* 把 tick(0.01s) 转成 "SS.CCs" 写入 buf，buf 至少 7 字节 */
static void tick_to_str(uint32_t tick, char *buf)
{
    uint32_t sec = tick / 100;
    uint32_t cs  = tick % 100;
    buf[0] = '0' + (char)((sec / 10) % 10);
    buf[1] = '0' + (char)(sec % 10);
    buf[2] = '.';
    buf[3] = '0' + (char)(cs / 10);
    buf[4] = '0' + (char)(cs % 10);
    buf[5] = 's';
    buf[6] = '\0';
}

void Menu_Init(void)
{
    OLED_Init();
    OLED_Clear();
}

void Menu_ShowIdle(void)
{
    OLED_Clear();
    OLED_ShowString(0, 0, "H: Tracking",   16);
    OLED_ShowString(0, 2, "Press KEY",    16);
    OLED_ShowString(0, 4, "to Start",     16);
}

void Menu_ShowRunning(uint32_t tick)
{
    char buf[8];
    tick_to_str(tick, buf);

    OLED_ShowString(0, 0, "Running...", 16);
    OLED_ShowString(0, 2, "Time:",      16);
    OLED_ShowString(48, 2, buf,         16);
}

void Menu_ShowFinished(uint32_t tick)
{
    char buf[8];
    tick_to_str(tick, buf);

    OLED_Clear();
    OLED_ShowString(0, 0, "Finished!", 16);
    OLED_ShowString(0, 2, "Time:",     16);
    OLED_ShowString(48, 2, buf,        16);
}

void Menu_ShowState(SystemState_t state, uint32_t tick)
{
    switch (state) {
        case STATE_IDLE:
            Menu_ShowIdle();
            break;
        case STATE_RUNNING:
        case STATE_STOPPING:
            Menu_ShowRunning(tick);   // 停车过程也继续显示计时
            break;
        case STATE_FINISHED:
            Menu_ShowFinished(tick);
            break;
        default:
            break;
    }
}
