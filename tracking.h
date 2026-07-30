/**
 * tracking.h
 * ----------------------------------------------------------------------
 * 作用: 红外循迹模块接口。
 *       - 读取多个红外传感器的黑白状态
 *       - 计算黑线相对车头中心的归一化偏移量(-1.0~+1.0)
 *       - 位置式 PID 计算左右轮差速
 *       - 启停线(全黑横线)检测
 * ----------------------------------------------------------------------
 */
#ifndef TRACKING_H
#define TRACKING_H

#include "config.h"

/* 初始化循迹模块(清零 PID 内部状态) */
void Tracking_Init(void);

/**
 * 读取所有传感器原始状态
 * state: 输出数组, 长度 >= IR_SENSOR_NUM
 *        每个元素: 0=黑线, 1=白底
 * 返回值: 检测到黑线的传感器数量
 */
int  Tracking_ReadSensors(uint8_t state[IR_SENSOR_NUM]);

/**
 * 计算归一化偏移量
 * 返回: -1.0 ~ +1.0
 *       负 = 黑线偏左(车偏右,需左转)
 *       正 = 黑线偏右(车偏左,需右转)
 *       全黑/全白时返回 0
 */
float Tracking_GetOffset(void);

/**
 * 位置式 PID 计算
 * offset: 偏移量(通常由 Tracking_GetOffset 得到)
 * 返回:   左右轮 PWM 差速值(整数,带符号)
 *         正 -> 左轮加速/右轮减速(车右转)
 *         负 -> 左轮减速/右轮加速(车左转)
 */
int  Tracking_PIDCalc(float offset);

/**
 * 启停线检测
 * 返回: 1 = 当前大部分传感器都为黑(疑似启停线)
 *       0 = 否
 */
int  Tracking_CheckStartStop(void);

#endif /* TRACKING_H */
