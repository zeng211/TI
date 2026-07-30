/**
 * tracking.h - 5路红外循迹模块（TCRT5000）+ 位置式PID + 启停线检测
 * 适用于 MSPM0G3507 + TB6612 + 直流电机
 *
 * 说明：
 *   - 传感器从车头左侧到右侧依次为 SENS0 ~ SENS4，共5路
 *   - 约定每个传感器读取值：0 = 黑线，1 = 白底
 *   - 偏移量归一化到 -1.0 ~ +1.0（负=黑线偏左，正=黑线偏右）
 */
#ifndef TRACKING_H
#define TRACKING_H

#include <stdint.h>
#include <stdbool.h>
#include "ti_msp_dl_config.h"

/* =======================================================================
 * 1. 传感器数量与引脚宏定义
 *   请根据你在 SysConfig 里实际接的引脚修改下面的 端口(PORT) 和 引脚(PIN)。
 *   SysConfig 中只需把这些 GPIO 配成 "Digital Input" 即可（无需命名）。
 * ===================================================================== */
#define TRACK_SENSOR_NUM        5       // 红外传感器路数

// 5路传感器对应的 GPIO 端口和引脚位（左侧 -> 右侧）
#define SENS0_PORT   GPIOA
#define SENS0_PIN    DL_GPIO_PIN_7

#define SENS1_PORT   GPIOA
#define SENS1_PIN    DL_GPIO_PIN_6

#define SENS2_PORT   GPIOA
#define SENS2_PIN    DL_GPIO_PIN_5

#define SENS3_PORT   GPIOA
#define SENS3_PIN    DL_GPIO_PIN_4

#define SENS4_PORT   GPIOA
#define SENS4_PIN    DL_GPIO_PIN_3

// 传感器极性开关：
//   1 = 模块直接输出（高电平=白底1，低电平=黑线0），默认
//   0 = 模块输出相反，需要取反
// 若实测发现黑白判定反了，把这里改成 0 即可。
#define TRACK_SENSOR_INVERT     1

/* =======================================================================
 * 2. PID 参数宏定义（调试时直接改这里）
 * ===================================================================== */
#define TRACK_KP        18.0f           // 比例：主力，偏多大就纠多大
#define TRACK_KI        0.0f            // 积分：一般循迹可设0，消除稳态偏差
#define TRACK_KD        8.0f            // 微分：抑制震荡，让转弯更平滑

#define TRACK_INT_MAX   1000.0f         // 积分限幅，防止积分饱和

/* =======================================================================
 * 3. 速度与停车相关宏定义
 *   PWM 范围约定 -1000 ~ +1000（正=前进，负=后退）
 * ===================================================================== */
#define BASE_SPEED          600         // 直线基础速度
#define STOP_SPEED          250         // 停车减速阶段的低速
#define PWM_MAX             1000        // PWM 上限
#define PWM_MIN             -1000       // PWM 下限

// 启停线判定：同时检测到黑线的传感器数量 >= 该阈值，认为是启停线
#define STARTLINE_THRESHOLD     4
// 启停线确认次数（连续检测到若干次才算有效，起防抖作用）
#define STARTLINE_DEBOUNCE      3
// 停车阶段低速前进时间(ms)：用于把车停在启停线附近，偏差<=2cm 需要调试此值
#define STOPPING_FORWARD_MS     300

/* =======================================================================
 * 4. 对外接口函数
 * ===================================================================== */
void     Tracking_Init(void);                                   // 初始化
void     Tracking_ReadSensors(uint8_t state[TRACK_SENSOR_NUM]); // 读5路状态
float    Tracking_GetOffset(void);                              // 求归一化偏移
int16_t  Tracking_PIDCalc(float offset);                        // 位置式PID
void     Tracking_ResetPID(void);                               // 复位PID内部状态
bool     Tracking_CheckStartLine(void);                         // 是否检测到启停线
uint8_t  Tracking_GetSensorCount(void);                         // 当前黑线传感器数
void     Tracking_Update(void);                                 // 综合调用：循迹+驱动

#endif /* TRACKING_H */
