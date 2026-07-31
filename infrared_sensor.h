#ifndef INFRARED_SENSOR_H
#define INFRARED_SENSOR_H

#include "stm32f1xx_hal.h"

/*
 * ============================================================
 *  五路红外传感器驱动模块
 * 
 *  传感器从左到右编号: S1  S2  S3  S4  S5
 *  检测到黑线(循迹线)时输出低电平(0)
 *  未检测到黑线时输出高电平(1)
 * ============================================================
 */

/* 传感器数量 */
#define SENSOR_COUNT  5

/* 单个传感器状态: 1=检测到黑线, 0=未检测到 */
typedef uint8_t SensorState_t;

/* 传感器数据结构体 */
typedef struct {
    SensorState_t state[SENSOR_COUNT];  /* 每路传感器状态 */
    uint8_t       raw_value;           /* 5位二进制整体状态 (bit0=S1, bit4=S5) */
} SensorData_t;

/*
 *  函数声明
 */
void Infrared_Init(void);
void Infrared_ReadAll(SensorData_t *data);
uint8_t Infrared_GetWeightedPosition(SensorData_t *data);
uint8_t Infrared_IsLineDetected(SensorData_t *data);

#endif /* INFRARED_SENSOR_H */
