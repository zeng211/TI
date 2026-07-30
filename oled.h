/**
 * oled.h
 * ----------------------------------------------------------------------
 * 作用: OLED 显示接口。
 *       本工程中只提供"占位函数"和高层菜单刷新函数。
 *       底层 SSD1306/SH1106 驱动(I2C 或 SPI)由你自己后续接入,
 *       只要把 OLED_ShowString 的内部实现替换成真实驱动即可,
 *       其它函数都基于 OLED_ShowString 拼接,无需改动。
 *
 * 显示屏约定: 不超过 2 英寸, 128x64 像素, 4 行 x 16 列(5x7 字体)。
 * ----------------------------------------------------------------------
 */
#ifndef OLED_H
#define OLED_H

#include "config.h"

/* 初始化 OLED(占位,需接入底层驱动) */
void OLED_Init(void);

/* 清屏(占位) */
void OLED_Clear(void);

/**
 * 在指定行列显示字符串(占位函数,需接入底层驱动)
 * row: 0~3 (第几行)
 * col: 0~15(第几列,每列约 8 像素)
 * str: 要显示的字符串
 */
void OLED_ShowString(uint8_t row, uint8_t col, const char *str);

/* 显示浮点数,保留 decimals 位小数 */
void OLED_ShowFloat(uint8_t row, uint8_t col, float val, uint8_t decimals);

/* 显示整数 */
void OLED_ShowInt(uint8_t row, uint8_t col, int val);

/**
 * 一次性刷新整屏菜单,显示:
 *   第1行: 模式 + 系统状态
 *   第2行: 运行时间(秒)
 *   第3行: 循迹偏差(归一化)
 *   第4行: 左右轮 PWM
 */
void OLED_ShowMenu(SystemState_t state, float time_s, float offset,
                   int pwm_l, int pwm_r, const char *status);

#endif /* OLED_H */
