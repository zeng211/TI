/**
 * @file    oled.c
 * @brief   OLED显示模块实现 (SSD1306 0.96寸)
 * @note    GPIO模拟I2C协议，简化版字符显示
 *
 * 硬件连接:
 *   SCL -> PC0
 *   SDA -> PC1
 */

#include "oled.h"
#include "ti_msp_dl_config.h"
#include <string.h>
#include <stdio.h>

/* ============================================================
 * I2C软件模拟 (OLED专用)
 * SSD1306 I2C时序:
 *   - SCL空闲时为高
 *   - 数据在SCL低电平时变化，SCL高电平时有效
 *   - 起始条件: SCL高时SDA从高变低
 *   - 停止条件: SCL高时SDA从低变高
 * ============================================================ */

/* I2C SCL控制 */
#define OLED_SCL_HIGH()  DL_GPIO_setPins(OLED_SCL_PORT, OLED_SCL_PIN)
#define OLED_SCL_LOW()   DL_GPIO_clearPins(OLED_SCL_PORT, OLED_SCL_PIN)

/* I2C SDA控制 */
#define OLED_SDA_HIGH()  DL_GPIO_setPins(OLED_SDA_PORT, OLED_SDA_PIN)
#define OLED_SDA_LOW()   DL_GPIO_clearPins(OLED_SDA_PORT, OLED_SDA_PIN)

/* I2C起始条件 */
static void OLED_I2C_Start(void)
{
    OLED_SDA_HIGH();
    OLED_SCL_HIGH();
    OLED_SDA_LOW();
    OLED_SCL_LOW();
}

/* I2C停止条件 */
static void OLED_I2C_Stop(void)
{
    OLED_SCL_LOW();
    OLED_SDA_LOW();
    OLED_SCL_HIGH();
    OLED_SDA_HIGH();
}

/* I2C发送一个字节 */
static void OLED_I2C_SendByte(uint8_t byte)
{
    for (uint8_t i = 0; i < 8; i++) {
        if (byte & 0x80) {
            OLED_SDA_HIGH();
        } else {
            OLED_SDA_LOW();
        }
        OLED_SCL_HIGH();
        OLED_SCL_LOW();
        byte <<= 1;
    }
    /* 应答 (不读取ACK，直接产生时钟) */
    OLED_SDA_HIGH();
    OLED_SCL_HIGH();
    OLED_SCL_LOW();
}

/* 写命令 */
static void OLED_WriteCmd(uint8_t cmd)
{
    OLED_I2C_Start();
    OLED_I2C_SendByte(OLED_SSD1306_ADDR << 1);  /* 写地址 */
    OLED_I2C_SendByte(0x00);                     /* 控制字节: 命令流 */
    OLED_I2C_SendByte(cmd);
    OLED_I2C_Stop();
}

/* 写数据 */
static void OLED_WriteData(uint8_t data)
{
    OLED_I2C_Start();
    OLED_I2C_SendByte(OLED_SSD1306_ADDR << 1);  /* 写地址 */
    OLED_I2C_SendByte(0x40);                     /* 控制字节: 数据流 */
    OLED_I2C_SendByte(data);
    OLED_I2C_Stop();
}

/* 设置显示位置 (页式) */
static void OLED_SetPos(uint8_t row, uint8_t col)
{
    /* 设置页地址 */
    OLED_WriteCmd(0xB0 + row);
    /* 设置列地址高位 */
    OLED_WriteCmd(0x10 + (col >> 4));
    /* 设置列地址低位 */
    OLED_WriteCmd(0x00 + (col & 0x0F));
}

/* ============================================================
 * 5x7点阵字库 (简化版)
 * 每个字符占5列x8行 (上半部分5像素高)
 * 这里只包含常用ASCII字符以节省空间
 * 如需完整字库，可增加更多字符
 * ============================================================ */

/* 字模数据: 每个字符8字节 (5x7 + 1行空) */
static const uint8_t font_5x7[][8] = {
    /* 'A' */ {0x00, 0x7E, 0x11, 0x11, 0x11, 0x7E, 0x00, 0x00},
    /* 'B' */ {0x00, 0x7F, 0x49, 0x49, 0x49, 0x36, 0x00, 0x00},
    /* 'C' */ {0x00, 0x3E, 0x41, 0x41, 0x41, 0x22, 0x00, 0x00},
    /* 'D' */ {0x00, 0x7F, 0x41, 0x41, 0x22, 0x1C, 0x00, 0x00},
    /* 'E' */ {0x00, 0x7F, 0x49, 0x49, 0x49, 0x41, 0x00, 0x00},
    /* 'F' */ {0x00, 0x7F, 0x09, 0x09, 0x09, 0x01, 0x00, 0x00},
    /* 'G' */ {0x00, 0x3E, 0x41, 0x49, 0x49, 0x7A, 0x00, 0x00},
    /* 'H' */ {0x00, 0x7F, 0x08, 0x08, 0x08, 0x7F, 0x00, 0x00},
    /* 'I' */ {0x00, 0x00, 0x41, 0x7F, 0x41, 0x00, 0x00, 0x00},
    /* 'J' */ {0x00, 0x20, 0x40, 0x41, 0x3F, 0x01, 0x00, 0x00},
    /* 'K' */ {0x00, 0x7F, 0x08, 0x14, 0x22, 0x41, 0x00, 0x00},
    /* 'L' */ {0x00, 0x7F, 0x40, 0x40, 0x40, 0x40, 0x00, 0x00},
    /* 'M' */ {0x00, 0x7F, 0x02, 0x0C, 0x02, 0x7F, 0x00, 0x00},
    /* 'N' */ {0x00, 0x7F, 0x04, 0x08, 0x10, 0x7F, 0x00, 0x00},
    /* 'O' */ {0x00, 0x3E, 0x41, 0x41, 0x41, 0x3E, 0x00, 0x00},
    /* 'P' */ {0x00, 0x7F, 0x09, 0x09, 0x09, 0x06, 0x00, 0x00},
    /* 'Q' */ {0x00, 0x3E, 0x41, 0x51, 0x21, 0x5E, 0x00, 0x00},
    /* 'R' */ {0x00, 0x7F, 0x09, 0x19, 0x29, 0x46, 0x00, 0x00},
    /* 'S' */ {0x00, 0x46, 0x49, 0x49, 0x49, 0x31, 0x00, 0x00},
    /* 'T' */ {0x00, 0x01, 0x01, 0x7F, 0x01, 0x01, 0x00, 0x00},
    /* 'U' */ {0x00, 0x3F, 0x40, 0x40, 0x40, 0x3F, 0x00, 0x00},
    /* 'V' */ {0x00, 0x1F, 0x20, 0x40, 0x20, 0x1F, 0x00, 0x00},
    /* 'W' */ {0x00, 0x3F, 0x40, 0x38, 0x40, 0x3F, 0x00, 0x00},
    /* 'X' */ {0x00, 0x63, 0x14, 0x08, 0x14, 0x63, 0x00, 0x00},
    /* 'Y' */ {0x00, 0x07, 0x08, 0x70, 0x08, 0x07, 0x00, 0x00},
    /* 'Z' */ {0x00, 0x61, 0x51, 0x49, 0x45, 0x43, 0x00, 0x00},
    /* '0' */ {0x00, 0x3E, 0x51, 0x49, 0x45, 0x3E, 0x00, 0x00},
    /* '1' */ {0x00, 0x00, 0x42, 0x7F, 0x40, 0x00, 0x00, 0x00},
    /* '2' */ {0x00, 0x62, 0x51, 0x49, 0x49, 0x46, 0x00, 0x00},
    /* '3' */ {0x00, 0x22, 0x49, 0x49, 0x49, 0x36, 0x00, 0x00},
    /* '4' */ {0x00, 0x18, 0x14, 0x12, 0x7F, 0x10, 0x00, 0x00},
    /* '5' */ {0x00, 0x2F, 0x49, 0x49, 0x49, 0x31, 0x00, 0x00},
    /* '6' */ {0x00, 0x3E, 0x49, 0x49, 0x49, 0x32, 0x00, 0x00},
    /* '7' */ {0x00, 0x01, 0x71, 0x09, 0x05, 0x03, 0x00, 0x00},
    /* '8' */ {0x00, 0x36, 0x49, 0x49, 0x49, 0x36, 0x00, 0x00},
    /* '9' */ {0x00, 0x26, 0x49, 0x49, 0x49, 0x3E, 0x00, 0x00},
    /* ':' */ {0x00, 0x00, 0x36, 0x36, 0x00, 0x00, 0x00, 0x00},
    /* '.' */ {0x00, 0x00, 0x00, 0x60, 0x60, 0x00, 0x00, 0x00},
    /* ' ' */ {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
    /* '-' */ {0x00, 0x00, 0x00, 0x7F, 0x00, 0x00, 0x00, 0x00},
    /* '>' */ {0x00, 0x08, 0x0C, 0x0A, 0x08, 0x00, 0x00, 0x00},
    /* '*' */ {0x00, 0x00, 0x22, 0x14, 0x7F, 0x14, 0x22, 0x00},
    /* '%' */ {0x63, 0x14, 0x08, 0x04, 0x14, 0x63, 0x00, 0x00},
    /* '>' (reuse as arrow right) */ {0x00, 0x08, 0x04, 0x02, 0x04, 0x08, 0x00, 0x00},
};

/* 字符查找表: 映射字符到字模索引 */
/* 返回字符在字库中的索引，找不到则返回空格索引 */
static int8_t OLED_FindCharIndex(char ch)
{
    if (ch >= 'A' && ch <= 'Z') {
        return (int8_t)(ch - 'A');              /* 0-25: A-Z */
    }
    if (ch >= '0' && ch <= '9') {
        return (int8_t)(ch - '0') + 26;         /* 26-35: 0-9 */
    }
    if (ch == ':') return 36;
    if (ch == '.') return 37;
    if (ch == ' ') return 38;
    if (ch == '-') return 39;
    if (ch == '*') return 41;
    if (ch == '%') return 42;
    return 38;  /* 默认返回空格 */
}

/* 在指定位置显示单个字符 */
static void OLED_ShowChar(uint8_t row, uint8_t col, char ch)
{
    int8_t idx = OLED_FindCharIndex(ch);
    if (idx < 0) return;

    OLED_SetPos(row, col);
    /* 写5列字模数据 (每列一个字节) */
    for (uint8_t i = 0; i < 7; i++) {
        OLED_WriteData(font_5x7[idx][i]);
    }
    /* 字间距: 加2列空白 */
    OLED_WriteData(0x00);
    OLED_WriteData(0x00);
}

/* ============================================================
 * 公共函数实现
 * ============================================================ */

/* OLED初始化 */
void OLED_Init(void)
{
    /* 配置I2C引脚为输出 */
    DL_GPIO_initDigitalOutput(OLED_SCL_PORT, OLED_SCL_PIN);
    DL_GPIO_initDigitalOutput(OLED_SDA_PORT, OLED_SDA_PIN);

    OLED_SCL_HIGH();
    OLED_SDA_HIGH();

    /* SSD1306初始化命令序列 */
    OLED_WriteCmd(0xAE);  /* 关闭显示 */
    OLED_WriteCmd(0xD5);  /* 设置显示时钟分频 */
    OLED_WriteCmd(0x80);  /* 设置时钟频率 */
    OLED_WriteCmd(0xA8);  /* 设置多路复用 */
    OLED_WriteCmd(0x3F);  /* 设置为64MUX */
    OLED_WriteCmd(0xD3);  /* 设置显示偏移 */
    OLED_WriteCmd(0x00);  /* 偏移0 */
    OLED_WriteCmd(0x40);  /* 设置显示开始行 */
    OLED_WriteCmd(0x8D);  /* 设置充电泵 */
    OLED_WriteCmd(0x14);  /* 开启充电泵 */
    OLED_WriteCmd(0x20);  /* 设置内存寻址模式 */
    OLED_WriteCmd(0x02);  /* 页寻址模式 */
    OLED_WriteCmd(0xA1);  /* 设置段映射 */
    OLED_WriteCmd(0xC8);  /* 设置COM扫描方向 */
    OLED_WriteCmd(0xDA);  /* 设置COM引脚配置 */
    OLED_WriteCmd(0x12);
    OLED_WriteCmd(0x81);  /* 设置对比度控制 */
    OLED_WriteCmd(0xCF);
    OLED_WriteCmd(0xD9);  /* 设置预充电周期 */
    OLED_WriteCmd(0xF1);
    OLED_WriteCmd(0xDB);  /* 设置VCOMH取消选择级别 */
    OLED_WriteCmd(0x40);
    OLED_WriteCmd(0xA4);  /* 全屏开启 */
    OLED_WriteCmd(0xA6);  /* 正常显示模式 */
    OLED_WriteCmd(0xAF);  /* 开启显示 */

    /* 清屏 */
    OLED_Clear();
}

/* 清屏 */
void OLED_Clear(void)
{
    uint8_t i, j;
    for (i = 0; i < OLED_PAGE_NUM; i++) {
        OLED_WriteCmd(0xB0 + i);
        OLED_WriteCmd(0x00);
        OLED_WriteCmd(0x10);
        for (j = 0; j < OLED_WIDTH; j++) {
            OLED_WriteData(0x00);
        }
    }
}

/* 显示字符串 */
void OLED_ShowString(uint8_t row, uint8_t col, const char *str)
{
    if (str == NULL) return;

    uint8_t cur_col = col;
    while (*str != '\0') {
        /* 检查列是否超出屏幕宽度 (每个字符占9列: 7字模+2间距) */
        if (cur_col > OLED_WIDTH - 9) {
            cur_col = 0;
            row++;
            if (row >= OLED_PAGE_NUM) break;
        }
        OLED_ShowChar(row, cur_col, *str);
        cur_col += 9;  /* 每字符占7列字模 + 2列间距 */
        str++;
    }
}

/* 显示数字 */
void OLED_ShowNum(uint8_t row, uint8_t col, uint32_t num, uint8_t len)
{
    char buf[10];  /* 最多显示10位数字 */
    uint8_t i;

    /* 转换为字符串 */
    for (i = 0; i < len && num > 0; i++) {
        buf[len - 1 - i] = (num % 10) + '0';
        num /= 10;
    }
    /* 如果位数不够补0 */
    while (i < len) {
        buf[len - 1 - i] = '0';
        i++;
    }
    buf[len] = '\0';

    OLED_ShowString(row, col, buf);
}

/* 显示系统状态 */
void OLED_ShowState(SystemState_t state)
{
    switch (state) {
        case STATE_IDLE:
            OLED_ShowString(0, 0, "IDLE  ");
            break;
        case STATE_STARTING:
            OLED_ShowString(0, 0, "START");
            break;
        case STATE_TRACKING:
            OLED_ShowString(0, 0, "TRACK");
            break;
        case STATE_DETECT_STOP:
            OLED_ShowString(0, 0, "STOPLN");
            break;
        case STATE_STOPPING:
            OLED_ShowString(0, 0, "STOP  ");
            break;
        case STATE_STOPPED:
            OLED_ShowString(0, 0, "DONE  ");
            break;
        case STATE_FINISH:
            OLED_ShowString(0, 0, "FINISH");
            break;
        default:
            OLED_ShowString(0, 0, "????  ");
            break;
    }
}

/* 显示计时信息 (格式: XXXX.XXs) */
void OLED_ShowTime(uint32_t time_ms)
{
    /* 计算秒和百分之一秒 */
    uint32_t seconds = time_ms / 1000;
    uint32_t centis  = (time_ms % 1000) / 10;  /* 百分之一秒 */

    /* 在第4行显示: "Time: XX.XXs" */
    char buf[20];
    snprintf(buf, sizeof(buf), "Time:%02lu.%02lus", (unsigned long)seconds, (unsigned long)centis);
    OLED_ShowString(4, 0, buf);
}

/* 更新整个显示 */
void OLED_UpdateDisplay(SystemState_t state, uint32_t time_ms)
{
    OLED_ShowState(state);
    OLED_ShowTime(time_ms);
}
