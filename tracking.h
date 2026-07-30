/**
 * @file    tracking.h
 * @brief   红外循迹与PID控制模块头文件
 * @note    5路TCRT5000传感器读取、黑线位置计算、位置式PID控制
 */

#ifndef TRACKING_H_
#define TRACKING_H_

#include "car_config.h"

/* ============================================================
 * 循迹数据结构
 * ============================================================ */
typedef struct {
    uint8_t  sensor_raw[TRACK_SENSOR_COUNT];  /* 原始传感器值 (0=黑, 1=白) */
    float    offset;                           /* 归一化偏移量 (-1.0 ~ +1.0) */
    float    last_offset;                      /* 上一次偏移量 (用于微分项) */
    float    integral;                         /* 积分项累积值 */
    int16_t  left_pwm;                         /* PID输出: 左电机PWM修正值 */
    int16_t  right_pwm;                        /* PID输出: 右电机PWM修正值 */
    uint8_t  black_count;                      /* 当前检测到黑线的传感器数量 */
} TrackData_t;

/* ============================================================
 * 函数声明
 * ============================================================ */

/**
 * @brief  循迹模块初始化
 * @note   配置所有红外传感器GPIO为输入
 */
void TRACKING_Init(void);

/**
 * @brief  读取所有传感器原始值
 * @return sensor_raw数组: 0=检测到黑线, 1=白底
 */
void TRACKING_ReadSensors(void);

/**
 * @brief  计算黑线相对于中心的归一化偏移量
 * @return offset: -1.0(最左) ~ 0(居中) ~ +1.0(最右)
 *
 * 计算方法 (加权平均法):
 *   offset = (Σ sensor[i] * weight[i]) / (有效传感器数 * 最大权重)
 *   只有检测到黑线的传感器参与计算
 */
float TRACKING_CalcOffset(void);

/**
 * @brief  位置式PID计算
 * @param  offset: 归一化偏移量 (-1.0 ~ +1.0)
 * @return 目标PWM修正值 (用于差速)
 *
 * 位置式PID公式:
 *   output = Kp * e + Ki * Σe + Kd * (e - e_last)
 *
 * 注意: 误差e = offset (偏移越大，误差越大)
 */
int16_t TRACKING_PID_Calculate(float offset);

/**
 * @brief  主循迹控制函数
 * @note   读取传感器→计算偏移→PID计算→输出差速
 *         在主循环中周期性调用 (建议10ms一次)
 */
void TRACKING_Process(void);

/**
 * @brief  检测启停线
 * @return 1=检测到启停线, 0=未检测到
 *
 * 判定条件: 检测到黑线的传感器数量 >= STOP_LINE_THRESHOLD
 */
uint8_t TRACKING_DetectStopLine(void);

/**
 * @brief  停车控制函数
 * @param  stage: 停车阶段 (0=减速, 1=低速爬行, 2=停止)
 * @note   分三个阶段停车: 减速→低速前进→停止
 *         满足停车偏差≤2cm的要求
 */
void TRACKING_StopControl(uint8_t stage);

/**
 * @brief  重置PID积分项（每次停车后/启动前调用）
 */
void TRACKING_ResetPID(void);

/**
 * @brief  获取当前循迹数据
 * @return 指向TrackData_t结构的指针 (用于OLED显示)
 */
TrackData_t* TRACKING_GetData(void);

#endif /* TRACKING_H_ */
