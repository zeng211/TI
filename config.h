/**
 * config.h
 * ----------------------------------------------------------------------
 * 作用: 集中存放整个工程的所有可调参数与引脚宏定义。
 *       调试时主要修改本文件即可，无需改动其他源码。
 *
 * 说明: 本文件中所有 IR0_PORT/IR0_PIN、MOTOR_xxx、START_BTN_xxx、
 *       TIMER_TICK_INST 等宏，都假设由 SysConfig 生成。
 *       在 SysConfig 里给引脚/外设命名时，请保持名字一致
 *       (例如把某个 GPIO 输入命名为 IR0，SDK 就会生成
 *        IR0_PORT 和 IR0_PIN 两个宏)。
 * ----------------------------------------------------------------------
 */
#ifndef CONFIG_H
#define CONFIG_H

#include "ti_msp_dl_config.h"   /* SysConfig 自动生成，包含所有外设宏 */

/* ===================== 系统主频 ===================== */
#define SYS_CLOCK_HZ         (32000000UL)   /* MSPM0G3507 默认 32MHz */

/* ===================== 红外循迹传感器 ===================== */
/* 传感器数量，可选 5~8。修改后下面的引脚表也要相应增减 */
#define IR_SENSOR_NUM        7

/* 启停线判定阈值: 同时检测到黑线的传感器数量 >= 该值则认为是启停线 */
#define START_STOP_THRESHOLD 5

/* 启停线确认时间(ms): 持续全黑达到该时间才确认，防止路口/横线误判 */
#define START_STOP_CONFIRM_MS 50

/* 离开起点判定(ms): 所有传感器全部白底持续该时间后，才认为已经离开起点线。
   只有"已离开起点"之后，再次出现全黑才认为是终点线。 */
#define LEAVE_START_MS       200

/* ===================== 电机 PWM ===================== */
#define MOTOR_PWM_FREQ_HZ    10000      /* PWM 频率 10kHz */
#define MOTOR_PWM_MAX        1000       /* PWM 占空比计数上限(0~1000 对应 0~100%) */

/* 不同阶段的左右轮基础速度(单位: PWM 计数值 0~MOTOR_PWM_MAX) */
#define MOTOR_BASE_SPEED     500        /* 正常循迹速度 */
#define MOTOR_BRAKE_SPEED    200        /* 减速阶段速度 */
#define MOTOR_CREEP_SPEED    120        /* 低速爬行速度(用于精停) */

/* 停车阶段持续时间(ms): 减速 -> 低速爬行 -> 完全停止 */
#define MOTOR_BRAKE_TIME_MS  300
#define MOTOR_CREEP_TIME_MS  250

/* ===================== PID 参数(位置式) ===================== */
/* 输入是归一化偏移量(-1.0~+1.0)，输出是左右轮 PWM 差速值 */
#define PID_KP               0.8f
#define PID_KI               0.002f
#define PID_KD               0.35f
#define PID_OUT_LIMIT        450        /* PID 输出限幅，避免差速过大冲出 PWM 范围 */

/* ===================== 计时定时器 ===================== */
/* SysConfig 中配置一个 Timer(例如 TIMG0)，周期 10ms，
   生成的实例宏默认就是 TIMG0，下面宏只是注释用。
   实际中断号 TIMER_TICK_INST_INT_IRQN 也是 SysConfig 生成。 */
#define TIMER_TICK_INST      TIMG0
#define TIMER_TICK_MS        10         /* 计时精度 0.01s */

/* ===================== 显示刷新间隔 ===================== */
#define OLED_REFRESH_MS      100        /* OLED 每 100ms 刷新一次，避免闪烁 */

/* ===================== 系统状态机 ===================== */
typedef enum {
    STATE_IDLE = 0,    /* 待机: 等待按键启动 */
    STATE_RUNNING,     /* 循迹行驶 */
    STATE_BRAKE,       /* 减速阶段 */
    STATE_CREEP,       /* 低速爬行(精停) */
    STATE_FINISHED     /* 停车完成，显示结果 */
} SystemState_t;

#endif /* CONFIG_H */
