/**
 * menu.h - OLED 菜单显示接口 + 系统状态枚举
 *
 * 说明：本文件只负责"显示什么"，底层 OLED 驱动（初始化/清屏/显示字符串）
 *       假设你已经有了，见 menu.c 顶部的依赖说明。
 */
#ifndef MENU_H
#define MENU_H

#include <stdint.h>

/* 系统状态机状态 */
typedef enum {
    STATE_IDLE     = 0,     // 待机：等待按键启动
    STATE_RUNNING  = 1,     // 循迹行驶中
    STATE_STOPPING = 2,     // 检测到终点，减速停车中
    STATE_FINISHED = 3      // 已停车，显示结果
} SystemState_t;

void Menu_Init(void);                                   // 初始化OLED
void Menu_ShowIdle(void);                               // 待机界面
void Menu_ShowRunning(uint32_t tick);                   // 行驶界面（实时计时）
void Menu_ShowFinished(uint32_t tick);                  // 结果界面
void Menu_ShowState(SystemState_t state, uint32_t tick);// 按状态显示

#endif /* MENU_H */
