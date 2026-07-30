/**
 * timer.h - 计时系统接口
 *   使用硬件定时器中断，计时精度 0.01s（10ms）
 *   按键启动后开始计时，到达终点后停止计时
 */
#ifndef TIMER_H
#define TIMER_H

#include <stdint.h>

#define TIMER_TICK_MS       10          // 一个 tick = 10ms = 0.01s

void     Timer_Init(void);              // 初始化（复位计时，不启动）
void     Timer_Start(void);             // 开始计时
void     Timer_Stop(void);              // 停止计时
void     Timer_Reset(void);             // 计时清零并停止
uint32_t Timer_GetTick(void);           // 返回当前 tick 数（单位 0.01s）
uint32_t Timer_GetMs(void);             // 返回毫秒数（tick*10）
void     Timer_GetTimeString(char *buf);// 把时间格式化为 "SS.CCs" 写入 buf

#endif /* TIMER_H */
