#ifndef MOTOR_DRIVER_H
#define MOTOR_DRIVER_H

#include "stm32f1xx_hal.h"
#include "line_follower.h"

/*
 * ============================================================
 *  电机驱动模块
 * 
 *  使用 PWM 控制电机速度
 *  使用 GPIO 控制电机方向
 *  支持 L298N / TB6612 等常见驱动板
 * ============================================================
 */

/* 电机方向 */
typedef enum {
    MOTOR_DIR_STOP = 0,    /* 停止 */
    MOTOR_DIR_FWD,         /* 前进 */
    MOTOR_DIR_REV          /* 后退 */
} MotorDir_t;

/*
 *  函数声明
 */
void Motor_Init(void);
void Motor_SetLeftSpeed(uint16_t speed);
void Motor_SetRightSpeed(uint16_t speed);
void Motor_SetLeftDirection(MotorDir_t dir);
void Motor_SetRightDirection(MotorDir_t dir);
void Motor_StopAll(void);
void Motor_Update(MotorSpeed_t *speed);

#endif /* MOTOR_DRIVER_H */
