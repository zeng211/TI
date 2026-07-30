/**
 * oled.c
 * ----------------------------------------------------------------------
 * 作用: OLED 显示的"上层逻辑"实现。
 *       - OLED_ShowString 是占位函数, 你接入底层驱动后只需修改它。
 *       - 其余函数(ShowFloat/ShowInt/ShowMenu)都用它拼字符串,
 *         不依赖任何底层细节,接入驱动后自动可用。
 *
 * 接入方法(示例, I2C + SSD1306):
 *   1. 把你自己的 ssd1306.c/.h 加进工程;
 *   2. 在 OLED_ShowString 里调用:
 *        SSD1306_GotoXY(col * 8, row * 2 * 8);
 *        SSD1306_Puts(str, &Font_5x7, SSD1306_COLOR_WHITE);
 *      并在 OLED_Init / OLED_Clear 里调用对应初始化/清屏函数。
 * ----------------------------------------------------------------------
 */
#include "oled.h"
#include <stdio.h>

/* 把状态枚举转成 3~4 字母的短字符串(节省屏幕空间) */
static const char *StateToStr(SystemState_t s)
{
    switch (s) {
        case STATE_IDLE:      return "IDLE";
        case STATE_RUNNING:   return "RUN ";
        case STATE_BRAKE:     return "BRK ";
        case STATE_CREEP:     return "CRP ";
        case STATE_FINISHED:  return "END ";
        default:              return "??? ";
    }
}

void OLED_Init(void)
{
    /* TODO: 调用底层 OLED 初始化,例如:
       SSD1306_Init();   */
}

void OLED_Clear(void)
{
    /* TODO: 调用底层清屏,例如:
       SSD1306_Fill(SSD1306_COLOR_BLACK);   */
}

void OLED_ShowString(uint8_t row, uint8_t col, const char *str)
{
    /* TODO: 接入底层驱动,例如:
       SSD1306_GotoXY(col * 8, row * 8);
       SSD1306_Puts(str, &Font_5x7, SSD1306_COLOR_WHITE);
       SSD1306_UpdateScreen();  (或按需刷新) */
    (void)row;
    (void)col;
    (void)str;
}

void OLED_ShowFloat(uint8_t row, uint8_t col, float val, uint8_t decimals)
{
    char buf[16];
    snprintf(buf, sizeof(buf), "%.*f", decimals, val);
    OLED_ShowString(row, col, buf);
}

void OLED_ShowInt(uint8_t row, uint8_t col, int val)
{
    char buf[16];
    snprintf(buf, sizeof(buf), "%d", val);
    OLED_ShowString(row, col, buf);
}

void OLED_ShowMenu(SystemState_t state, float time_s, float offset,
                   int pwm_l, int pwm_r, const char *status)
{
    char line[24];

    /* 第1行: 模式 + 状态 */
    snprintf(line, sizeof(line), "M:%s %s", StateToStr(state),
             (status != 0) ? status : "");
    OLED_ShowString(0, 0, line);

    /* 第2行: 运行时间(秒, 精度 0.01s) */
    snprintf(line, sizeof(line), "T:%5.2fs", time_s);
    OLED_ShowString(1, 0, line);

    /* 第3行: 循迹偏差 */
    snprintf(line, sizeof(line), "E:%+.2f", (double)offset);
    OLED_ShowString(2, 0, line);

    /* 第4行: 左右轮 PWM */
    snprintf(line, sizeof(line), "L:%-4d R:%-4d", pwm_l, pwm_r);
    OLED_ShowString(3, 0, line);
}
