/**
 * @file    oled.h
 * @brief   OLED显示模块头文件 (SSD1306 0.96寸)
 * @note    使用GPIO模拟I2C协议，支持基本文本显示
 */

#ifndef OLED_H_
#define OLED_H_

#include "car_config.h"

/* ============================================================
 * OLED屏幕尺寸
 * ============================================================ */
#define OLED_WIDTH          128     /* 屏幕宽度 (列) */
#define OLED_HEIGHT         64      /* 屏幕高度 (行，每页8像素) */
#define OLED_PAGE_NUM       8       /* 总页数 (64/8) */

/* ============================================================
 * 显示区域枚举
 * ============================================================ */
typedef enum {
    OLED_ROW_0 = 0,
    OLED_ROW_1,
    OLED_ROW_2,
    OLED_ROW_3,
    OLED_ROW_4,
    OLED_ROW_5,
    OLED_ROW_6,
    OLED_ROW_7
} OLED_Row_t;

/* ============================================================
 * 函数声明
 * ============================================================ */

/**
 * @brief  OLED初始化
 * @note   配置I2C引脚，初始化SSD1306
 */
void OLED_Init(void);

/**
 * @brief  清屏
 */
void OLED_Clear(void);

/**
 * @brief  在指定位置显示字符串
 * @param  row:    行 (0-7)
 * @param  col:    列 (0-127)
 * @param  str:    要显示的字符串
 */
void OLED_ShowString(uint8_t row, uint8_t col, const char *str);

/**
 * @brief  在指定位置显示数字
 * @param  row:    行 (0-7)
 * @param  col:    列 (0-127)
 * @param  num:    要显示的数字 (整数)
 * @param  len:    数字位数 (如3表示最多显示3位)
 */
void OLED_ShowNum(uint8_t row, uint8_t col, uint32_t num, uint8_t len);

/**
 * @brief  显示系统状态行
 * @param  state: 系统状态枚举
 */
void OLED_ShowState(SystemState_t state);

/**
 * @brief  显示计时信息
 * @param  time_ms: 当前时间 (毫秒)
 */
void OLED_ShowTime(uint32_t time_ms);

/**
 * @brief  格式化显示: 状态 + 时间
 * @param  state:   系统状态
 * @param  time_ms: 时间(ms)
 */
void OLED_UpdateDisplay(SystemState_t state, uint32_t time_ms);

#endif /* OLED_H_ */
