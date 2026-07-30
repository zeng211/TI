/**
 * main.c - 系统状态机：待机 -> 按键启动 -> 循迹行驶 -> 检测终点 -> 停车 -> 显示结果
 *
 * 说明：这是参考整合版。如果你已有 main.c，请把下面的状态机逻辑合并进去，
 *       保留你原有的 SYSCFG_DL_init() / 外设初始化 / OLED 初始化等代码。
 *
 * 依赖：
 *   - tracking.c/h   循迹+PID+启停线检测
 *   - timer.c/h      硬件定时器计时
 *   - menu.c/h       OLED菜单显示
 *   - motor.c/h      你已有的电机驱动（Motor_Init / Motor_SetPWM / Motor_Stop）
 */
#include "ti_msp_dl_config.h"
#include "tracking.h"
#include "timer.h"
#include "menu.h"
#include "motor.h"

/* ====================== 按键宏定义 ====================== */
// 启动按键，接到 GPIOB 的某引脚，按下为低电平（接GND）
// 请根据实际接线修改 PORT / PIN
#define START_KEY_PORT      GPIOB
#define START_KEY_PIN       DL_GPIO_PIN_3

/* ====================== 显示刷新节流 ====================== */
// OLED 刷新较慢，每 100ms 刷一次，避免拖慢循迹
#define MENU_REFRESH_MS     100

/* ====================== 简单毫秒延时 ======================
   用粗略循环实现（约 1ms @ 48MHz）。如果你工程里有更精确的
   delay_ms / systick 延时，请替换掉这个函数。
   ===================================================================== */
static void delay_ms(uint32_t ms)
{
    uint32_t i;
    while (ms--) {
        for (i = 0; i < 4800; i++) {
            __NOP();            // 空操作，占一个周期
        }
    }
}

/* 按键是否按下（按下=低电平） */
static uint8_t key_pressed(void)
{
    uint32_t val = DL_GPIO_readPins(START_KEY_PORT, START_KEY_PIN);
    return (val == 0) ? 1 : 0;
}

/* ====================== 主程序 ====================== */
int main(void)
{
    SystemState_t state = STATE_IDLE;
    uint32_t stopStartMs = 0;        // 进入停车状态的时刻
    uint32_t lastDisplayMs = 0;      // 上次刷新OLED的时刻

    /* 1. SysConfig 生成的外设初始化（含GPIO/PWM/Timer/I2C等） */
    SYSCFG_DL_init();

    /* 2. 各模块初始化 */
    Motor_Init();
    Tracking_Init();
    Timer_Init();
    Menu_Init();

    /* 3. 上电默认停车 + 显示待机界面 */
    Motor_Stop();
    Menu_ShowIdle();

    /* 4. 主循环状态机 */
    while (1) {
        switch (state) {

        /* ---------- 待机：等待按键启动 ---------- */
        case STATE_IDLE:
        {
            if (key_pressed()) {
                delay_ms(20);                 // 按键消抖
                if (key_pressed()) {
                    Tracking_ResetPID();      // 复位PID
                    Motor_Stop();
                    Timer_Start();            // 开始计时
                    state = STATE_RUNNING;
                    lastDisplayMs = Timer_GetMs();
                    Menu_ShowState(state, 0);
                    /* 等按键松开，避免误触发 */
                    while (key_pressed()) { }
                    delay_ms(20);
                }
            }
            break;
        }

        /* ---------- 循迹行驶 ---------- */
        case STATE_RUNNING:
        {
            Tracking_Update();               // 读传感器+PID+驱动电机

            /* 显示节流刷新 */
            if (Timer_GetMs() - lastDisplayMs >= MENU_REFRESH_MS) {
                Menu_ShowState(state, Timer_GetTick());
                lastDisplayMs = Timer_GetMs();
            }

            /* 检测到终点启停线 -> 进入停车 */
            if (Tracking_CheckStartLine()) {
                state = STATE_STOPPING;
                stopStartMs = Timer_GetMs();
            }
            break;
        }

        /* ---------- 停车：减速 -> 低速前进 -> 停止 ---------- */
        case STATE_STOPPING:
        {
            /* 低速直行一段距离，把车停在启停线附近（偏差<=2cm 靠此时间调试） */
            Motor_SetPWM(STOP_SPEED, STOP_SPEED);

            if (Timer_GetMs() - lastDisplayMs >= MENU_REFRESH_MS) {
                Menu_ShowState(state, Timer_GetTick());
                lastDisplayMs = Timer_GetMs();
            }

            if (Timer_GetMs() - stopStartMs >= STOPPING_FORWARD_MS) {
                Motor_Stop();                // 停车
                Timer_Stop();                // 停止计时
                state = STATE_FINISHED;
                Menu_ShowFinished(Timer_GetTick());
            }
            break;
        }

        /* ---------- 显示结果 ---------- */
        case STATE_FINISHED:
        {
            /* 结果已显示，保持停车。
               如需复位再来一次，可在此检测长按按键复位状态机。 */
            break;
        }

        default:
            state = STATE_IDLE;
            break;
        }
    }
}
