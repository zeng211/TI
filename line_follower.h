#ifndef LINE_FOLLOWER_H
#define LINE_FOLLOWER_H

#include "stm32f1xx_hal.h"
#include "infrared_sensor.h"

/*
 * ============================================================
 *  循迹逻辑模块
 * 
 *  根据五路传感器数据判断当前状态，给出控制指令
 * ============================================================
 */

/* 循迹状态枚举 */
typedef enum {
    TRACK_STOP       = 0,   /* 停车 - 全部检测到(十字/终点) */
    TRACK_FWD        = 1,   /* 直行 - 中间检测到 */
    TRACK_LEFT_SMALL = 2,   /* 小幅左转 - 偏左一点 */
    TRACK_LEFT_BIG   = 3,   /* 大幅左转 - 严重偏左 */
    TRACK_RIGHT_SMALL= 4,   /* 小幅右转 - 偏右一点 */
    TRACK_RIGHT_BIG  = 5,   /* 大幅右转 - 严重偏右 */
    TRACK_LOST       = 6    /* 丢线 - 全部未检测到 */
} TrackState_t;

/* 速度等级 */
typedef struct {
    uint16_t left_speed;    /* 左电机速度 (0~1000) */
    uint16_t right_speed;   /* 右电机速度 (0~1000) */
} MotorSpeed_t;

/*
 *  函数声明
 */
TrackState_t LineFollower_Decide(SensorData_t *data);
void LineFollower_GetSpeeds(TrackState_t state, MotorSpeed_t *speed);

#endif /* LINE_FOLLOWER_H */
